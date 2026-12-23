import math

from rover_nav_manager.core import Inputs, Limits, NavCore

OK = dict(px4_autonav=True, px4_armed=True, px4_age_s=0.1, pose=(0.0, 0.0, 0.0), pose_age_s=0.1,
          eph=0.5, poll_age_s=0.2)
G = [{'x': 1.0, 'y': 2.0}]


def inp(**kw):
    return Inputs(**{**OK, **kw})


def running_goto(core=None, now=0.0):
    core = core or NavCore()
    r, a = core.start('goto', G, now, inp())
    assert r['ok'] and core.state == 'running'
    assert ('send_goal', 1.0, 2.0, None) in a and ('speed_limit', 0.30) in a
    return core


def test_start_refused_unless_px4_in_autonav_and_armed():
    for kw, reason in [({'px4_autonav': False}, 'px4_not_in_autonav'), ({'px4_armed': False}, 'not_armed'),
                       ({'px4_age_s': 5.0}, 'px4_status_stale'), ({'pose': None}, 'not_localised'),
                       ({'pose_age_s': 3.0}, 'not_localised'), ({'eph': 4.0}, 'eph_too_high')]:
        c = NavCore()
        r, a = c.start('goto', G, 0.0, inp(**kw))
        assert r == {'ok': False, 'error': 'refused', 'reason': reason} and a == [] and c.state == 'idle'


def test_bad_goals_rejected():
    c = NavCore()
    for steps in ([], [{'x': 1}], [{'x': 1, 'y': math.nan}], [{'x': 1, 'y': 1, 'wait_s': 601}],
                  [{'x': 1, 'y': 1, 'yaw': 'n'}], [{'x': True, 'y': 1}]):
        r, a = c.start('mission', steps, 0.0, inp())
        assert not r['ok'] and a == []
    r, _ = c.start('goto', G + G, 0.0, inp())
    assert not r['ok']


def test_leaving_autonav_cancels_and_never_resumes():
    c = running_goto()
    assert c.tick(1.0, inp(px4_autonav=False)) == [('cancel',)]
    assert (c.state, c.reason) == ('aborted', 'px4_left_autonav')
    assert c.tick(2.0, inp()) == [] and c.state == 'aborted'          # back in AutoNav: still stopped


def test_disarm_and_stale_px4_abort():
    c = running_goto()
    assert c.tick(1.0, inp(px4_armed=False)) == [('cancel',)] and c.reason == 'disarmed'
    c = running_goto()
    assert c.tick(1.0, inp(px4_age_s=2.0)) == [('cancel',)] and c.reason == 'px4_status_stale'


def test_keepalive_lapse_holds():
    c = running_goto()
    assert c.tick(1.0, inp(poll_age_s=4.9)) == []
    assert c.tick(2.0, inp(poll_age_s=5.1)) == [('cancel',)]
    assert (c.state, c.reason) == ('holding', 'link_lost')
    assert c.tick(3.0, inp()) == [] and c.state == 'holding'


def test_position_bad_waits_then_holds_or_aborts():
    c = running_goto()
    assert c.tick(1.0, inp(eph=3.5)) == [('cancel',)] and c.state == 'waiting_position'
    assert c.tick(2.0, inp(eph=3.5)) == []
    assert c.tick(3.0, inp()) == [] and (c.state, c.reason) == ('holding', 'position_recovered')
    c = running_goto()
    c.tick(1.0, inp(pose=None))
    assert c.tick(40.0, inp(pose=None)) == [('cancel',)] and c.reason == 'position_lost'


def test_mission_steps_waits_and_done():
    c = NavCore()
    steps = [{'x': 1, 'y': 0, 'wait_s': 5, 'place': 'p1'}, {'x': 2, 'y': 0, 'yaw': 1.0}]
    r, a = c.start('mission', steps, 0.0, inp(), name='Patrol')
    assert r['ok'] and ('send_goal', 1.0, 0.0, None) in a
    assert c.nav_result(True, 10.0) == [] and c.state == 'waiting'
    assert c.status(12.0)['job']['wait_left_s'] == 3.0
    assert c.tick(12.0, inp()) == []
    assert c.tick(15.0, inp()) == [('send_goal', 2.0, 0.0, 1.0)] and c.state == 'running'
    assert c.nav_result(True, 20.0) == [] and c.state == 'done'


def test_waiting_still_guarded():
    c = NavCore()
    c.start('mission', [{'x': 1, 'y': 0, 'wait_s': 60}, {'x': 2, 'y': 0}], 0.0, inp())
    c.nav_result(True, 1.0)
    assert c.tick(2.0, inp(px4_autonav=False)) == [('cancel',)] and c.reason == 'px4_left_autonav'


def test_nav2_failure_aborts():
    c = running_goto()
    c.nav_result(False, 1.0, code=104)
    assert (c.state, c.reason) == ('aborted', 'nav2_failed:104')


def test_retarget_goto_without_stop_but_not_over_mission():
    c = running_goto()
    r, a = c.start('goto', [{'x': 3, 'y': 3}], 5.0, inp())
    assert r == {'ok': True, 'retarget': True} and ('send_goal', 3.0, 3.0, None) in a
    assert c.job.started == 0.0                                         # mission clock not reset
    c = NavCore()
    c.start('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}], 0.0, inp())
    r, a = c.start('goto', G, 1.0, inp())
    assert not r['ok'] and a == []
    r, a = c.start('mission', G, 1.0, inp())
    assert not r['ok']


def test_retarget_still_checks_start_conditions():
    c = running_goto()
    r, a = c.start('goto', [{'x': 3, 'y': 3}], 5.0, inp(eph=4.0))
    assert r['reason'] == 'eph_too_high' and a == []


def test_mission_time_limit():
    c = NavCore(Limits(max_mission_s=10))
    c.start('goto', G, 0.0, inp())
    assert c.tick(11.0, inp()) == [('cancel',)] and c.reason == 'max_mission_time'


def test_cancel():
    c = running_goto()
    r, a = c.cancel()
    assert r == {'ok': True, 'was_active': True} and a == [('cancel',)] and c.state == 'aborted'
    assert c.cancel() == ({'ok': True, 'was_active': False}, [])


def test_status_shape():
    c = running_goto()
    c.tick(1.0, inp())
    s = c.status(1.0)
    assert s['state'] == 'running' and s['pos_source'] == 'map' and s['origin_id'] is None
    assert s['job']['goal'] == {'x': 1.0, 'y': 2.0, 'yaw': None, 'place': None}
    assert s['limits']['max_speed'] == 0.30
