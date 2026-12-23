import math

from rover_nav_manager.core import Inputs, Limits, NavCore

OK = dict(px4_autonav=True, px4_armed=True, px4_age_s=0.1, pose=(0.0, 0.0, 0.0), pose_age_s=0.1,
          eph=0.5, poll_age_s=0.2)
DISARMED_MANUAL = dict(OK, px4_autonav=False, px4_armed=False)
G = [{'x': 1.0, 'y': 2.0}]


def inp(**kw):
    return Inputs(**{**OK, **kw})


def running_goto(core=None, now=0.0):
    core = core or NavCore()
    assert core.load('goto', G, now)['ok']
    r, a = core.start(now, inp())
    assert r['ok'] and core.state == 'running'
    assert ('send_goal', 1.0, 2.0, None) in a and ('speed_limit', 0.30) in a
    return core


# ------------------------------------------------------------------ start-sequence rule
def test_load_never_drives_and_works_disarmed():
    c = NavCore()
    r = c.load('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}], 0.0, name='Patrol', plan_id='m1')
    assert r == {'ok': True, 'accepted': True, 'steps': 2} and c.state == 'loaded'
    assert c.tick(1.0, Inputs(**DISARMED_MANUAL)) == [] and not c.motion_permitted()
    assert c.status(1.0)['state'] == 'loaded' and c.status(1.0)['plan']['plan_id'] == 'm1'


def test_arming_and_entering_autonav_do_not_start():
    c = NavCore()
    c.load('goto', G, 0.0)
    assert c.tick(1.0, inp(px4_autonav=False)) == []                 # armed in Manual
    assert c.tick(2.0, inp()) == [] and c.state == 'loaded'          # armed in AutoNav: still nothing
    assert c.status(2.0)['state'] == 'waiting_start' and not c.motion_permitted()
    assert c.status(2.0)['plan']['start_refusal'] is None


def test_waiting_position_shown_when_not_localised():
    c = NavCore()
    c.load('goto', G, 0.0)
    c.tick(1.0, inp(eph=4.0))
    assert c.status(1.0)['state'] == 'waiting_position'


def test_start_refused_unless_plan_and_px4_ready():
    c = NavCore()
    assert c.start(0.0, inp())[0]['reason'] == 'no_plan_loaded'
    for kw, reason in [({'px4_autonav': False}, 'px4_not_in_autonav'), ({'px4_armed': False}, 'not_armed'),
                       ({'px4_age_s': 5.0}, 'px4_status_stale'), ({'pose': None}, 'not_localised'),
                       ({'pose_age_s': 3.0}, 'not_localised'), ({'eph': 4.0}, 'eph_too_high'),
                       ({'eph': None}, 'no_eph')]:
        c = NavCore()
        c.load('goto', G, 0.0)
        r, a = c.start(0.0, inp(**kw))
        assert r == {'ok': False, 'error': 'refused', 'reason': reason} and a == [] and c.state == 'loaded'


def test_plan_expires():
    c = NavCore(Limits(plan_ttl_s=10))
    c.load('goto', G, 0.0)
    c.tick(11.0, inp())
    assert (c.state, c.reason) == ('idle', 'plan_expired')
    assert c.start(11.0, inp())[0]['reason'] == 'no_plan_loaded'
    c.load('goto', G, 20.0)
    assert c.start(31.0, inp())[0]['reason'] == 'plan_expired'


def test_bad_plans_rejected():
    c = NavCore()
    for steps in ([], [{'x': 1}], [{'x': 1, 'y': math.nan}], [{'x': 1, 'y': 1, 'wait_s': 601}],
                  [{'x': 1, 'y': 1, 'yaw': 'n'}], [{'x': True, 'y': 1}]):
        r = c.load('mission', steps, 0.0)
        assert r['ok'] is False and r['error'] == 'rejected' and c.state == 'idle'
    assert c.load('goto', G + G, 0.0)['ok'] is False


def test_cancel_drops_loaded_plan():
    c = NavCore()
    c.load('goto', G, 0.0)
    r, a = c.cancel()
    assert r == {'ok': True, 'was_active': False} and a == [('cancel',)] and c.state == 'idle'
    assert c.start(1.0, inp())[0]['reason'] == 'no_plan_loaded'


# ------------------------------------------------------------------ while running
def test_leaving_autonav_cancels_and_never_resumes():
    c = running_goto()
    assert c.tick(1.0, inp(px4_autonav=False)) == [('cancel',)]
    assert (c.state, c.reason) == ('aborted', 'px4_left_autonav')
    assert c.tick(2.0, inp()) == [] and c.state == 'aborted'          # back in AutoNav: still stopped
    assert c.start(2.0, inp())[0]['reason'] == 'no_plan_loaded'      # needs a new load + Start


def test_exit_drops_a_pending_retarget_plan():
    c = running_goto()
    c.load('goto', [{'x': 3, 'y': 3}], 1.0)
    c.tick(2.0, inp(px4_autonav=False))
    assert c.plan is None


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
    c = running_goto()
    assert c.tick(1.0, inp(eph=None)) == [('cancel',)] and c.state == 'waiting_position'


def test_mission_steps_waits_and_done():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 5, 'place': 'p1'}, {'x': 2, 'y': 0, 'yaw': 1.0}], 0.0)
    r, a = c.start(0.0, inp())
    assert r['ok'] and ('send_goal', 1.0, 0.0, None) in a
    assert c.nav_result(True, 10.0) == [] and c.state == 'waiting'
    assert c.status(12.0)['job']['wait_left_s'] == 3.0
    assert c.tick(12.0, inp()) == []
    assert c.tick(15.0, inp()) == [('send_goal', 2.0, 0.0, 1.0)] and c.state == 'running'
    assert c.nav_result(True, 20.0) == [] and c.state == 'done'


def test_waiting_still_guarded():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 60}, {'x': 2, 'y': 0}], 0.0)
    c.start(0.0, inp())
    c.nav_result(True, 1.0)
    assert c.tick(2.0, inp(px4_autonav=False)) == [('cancel',)] and c.reason == 'px4_left_autonav'


def test_nav2_failure_aborts():
    c = running_goto()
    c.nav_result(False, 1.0, code=104)
    assert (c.state, c.reason) == ('aborted', 'nav2_failed:104')


def test_retarget_goto_needs_load_plus_start_and_keeps_clock():
    c = running_goto()
    assert c.load('goto', [{'x': 3, 'y': 3}], 5.0)['ok'] and c.state == 'running'   # load alone: no swap
    r, a = c.start(5.0, inp())
    assert r == {'ok': True, 'retarget': True} and ('send_goal', 3.0, 3.0, None) in a
    assert c.job.started == 0.0                                         # mission clock not reset


def test_no_retarget_over_mission():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}], 0.0)
    c.start(0.0, inp())
    assert c.load('goto', G, 1.0)['ok'] is False
    assert c.load('mission', G, 1.0)['ok'] is False


def test_retarget_still_checks_start_conditions():
    c = running_goto()
    c.load('goto', [{'x': 3, 'y': 3}], 5.0)
    r, a = c.start(5.0, inp(eph=4.0))
    assert r['reason'] == 'eph_too_high' and a == []


def test_mission_time_limit():
    c = NavCore(Limits(max_mission_s=10))
    c.load('goto', G, 0.0)
    c.start(0.0, inp())
    assert c.tick(11.0, inp()) == [('cancel',)] and c.reason == 'max_mission_time'


def test_cancel_running():
    c = running_goto()
    r, a = c.cancel()
    assert r == {'ok': True, 'was_active': True} and a == [('cancel',)] and c.state == 'aborted'
    assert c.cancel() == ({'ok': True, 'was_active': False}, [('cancel',)])   # still kills orphans


def test_motion_permit_only_while_driving():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 5}, {'x': 2, 'y': 0}], 0.0)
    assert not c.motion_permitted()
    c.start(0.0, inp())
    assert c.motion_permitted()
    c.nav_result(True, 1.0)
    assert c.state == 'waiting' and not c.motion_permitted()
    c.tick(7.0, inp())
    assert c.motion_permitted()
    c.tick(8.0, inp(px4_autonav=False))
    assert not c.motion_permitted()


def test_status_shape():
    c = running_goto()
    c.tick(1.0, inp())
    s = c.status(1.0)
    assert s['state'] == 'running' and s['pos_source'] == 'map' and s['origin_id'] is None
    assert s['job']['goal'] == {'x': 1.0, 'y': 2.0, 'yaw': None, 'place': None}
    assert s['limits']['max_speed'] == 0.30 and s['plan'] is None
