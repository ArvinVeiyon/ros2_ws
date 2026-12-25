import math

from rover_nav_manager import revision
from rover_nav_manager.core import Inputs, Limits
from rover_nav_manager.core import NavCore as Real


class NavCore(Real):
    """Start as G-Control sends it: with what the status shows now, unless a test says otherwise."""
    def start(self, now, inp, **kw):
        p = self.plan or (self.job if self.resumable() else None)
        return super().start(now, inp, **{'plan_id': p.plan_id if p else 'none', 'stop_seq': self.stop_seq, **kw})

OK = dict(px4_autonav=True, px4_armed=True, px4_age_s=0.1, pose=(0.0, 0.0, 0.0), pose_age_s=0.1, fix_age_s=0.5,
          loc_problem=None, setup_problem=None,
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
    assert ('send_goal', 1.0, 2.0, None) in a and ('speed_limit', 0.15) in a
    assert not core.motion_permitted()                                # not before Nav2 accepts the goal
    core.goal_accepted()
    return core


# ------------------------------------------------------------------ start-sequence rule
def test_load_never_drives_and_works_disarmed():
    c = NavCore()
    r = c.load('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}], 0.0, name='Patrol', plan_id='m1')
    assert {k: r[k] for k in ('ok', 'accepted', 'steps')} == {'ok': True, 'accepted': True, 'steps': 2} and c.state == 'loaded'
    assert r['plan_id'] == 'm1'                                        # a caller's id is kept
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
                       ({'pose_age_s': 3.0}, 'not_localised'),
                       ({'fix_age_s': math.inf}, 'not_localised'), ({'fix_age_s': 5.1}, 'not_localised'),
                       ({'fix_age_s': math.nan}, 'not_localised'), ({'loc_problem': 'confirming'}, 'not_localised'),
                       ({'setup_problem': 'wrong_map'}, 'wrong_map'), ({'eph': 4.0}, 'eph_too_high'),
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
def test_leaving_autonav_stops_keeps_plan_and_never_resumes_by_itself():
    c = running_goto()
    assert c.tick(1.0, inp(px4_autonav=False)) == [('cancel',)]
    assert (c.state, c.reason) == ('stopped', 'px4_left_autonav') and c.resumable()
    assert not c.motion_permitted()
    assert c.tick(2.0, inp()) == [] and c.state == 'stopped'          # back in AutoNav: still stopped
    s = c.status(2.0)
    assert s['state'] == 'waiting_start' and s['plan_loaded'] and s['resumable']
    assert s['job']['step'] == 0 and s['job']['resume'] == 'replan_to_goal'
    r, a = c.start(3.0, inp(pose=(0.5, 1.0, 0.0)))                    # continue = re-plan from here
    assert r == {'ok': True, 'resumed': True, 'step': 0} and c.state == 'running'
    assert a == [('speed_limit', 0.15), ('send_goal', 1.0, 2.0, None)]


def test_status_while_stopped_and_disarmed():
    c = running_goto()
    c.tick(1.0, inp(px4_autonav=False, px4_armed=False))
    s = c.status(1.0)
    assert s['state'] == 'stopped' and s['resumable'] and s['plan_loaded']


def test_resume_still_checks_start_conditions_and_keeps_job():
    c = running_goto()
    c.tick(1.0, inp(px4_armed=False))
    assert c.start(2.0, inp(px4_armed=False))[0]['reason'] == 'not_armed'
    assert c.start(2.0, inp(pose=None))[0]['reason'] == 'not_localised'
    assert c.start(2.0, inp(eph=4.0))[0]['reason'] == 'eph_too_high'
    assert c.resumable() and c.state == 'stopped'
    assert c.start(3.0, inp())[0]['ok']


def test_kept_job_never_expires():
    c = running_goto()
    c.tick(1.0, inp(px4_autonav=False))
    c.tick(5000.0, inp(px4_autonav=False))
    assert c.resumable() and c.start(5000.0, inp())[0]['ok']


def test_mission_resumes_at_current_step():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}, {'x': 3, 'y': 0}], 0.0)
    c.start(0.0, inp())
    assert c.nav_result(True, 5.0) == [('send_goal', 2.0, 0.0, None)]
    c.tick(6.0, inp(px4_armed=False))
    assert c.status(6.0)['job']['step'] == 1
    r, a = c.start(7.0, inp())
    assert r['step'] == 1 and ('send_goal', 2.0, 0.0, None) in a     # not back to the first point
    assert c.nav_result(True, 9.0) == [('send_goal', 3.0, 0.0, None)]


def test_resume_restarts_a_wait_in_full():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 60}, {'x': 2, 'y': 0}], 0.0)
    c.start(0.0, inp())
    c.nav_result(True, 1.0)
    c.tick(50.0, inp(px4_autonav=False))                              # 49 s into the 60 s wait
    assert c.status(50.0)['job']['resume'] == 'restart_wait'
    r, a = c.start(100.0, inp())
    assert r['ok'] and a == [('speed_limit', 0.15)] and c.state == 'waiting'   # no goal: already there
    assert not c.motion_permitted()
    assert c.tick(159.0, inp()) == []
    assert c.tick(160.0, inp()) == [('send_goal', 2.0, 0.0, None)]


def test_cancel_drops_a_kept_job():
    c = running_goto()
    c.tick(1.0, inp(px4_autonav=False))
    r, a = c.cancel()
    assert a == [('cancel',)] and c.state == 'aborted' and not c.resumable()
    assert c.start(2.0, inp())[0]['reason'] == 'no_plan_loaded'
    assert c.status(2.0)['plan_loaded'] is False


def test_new_load_replaces_a_kept_job():
    c = running_goto()
    c.tick(1.0, inp(px4_autonav=False))
    assert c.load('mission', [{'x': 5, 'y': 5}, {'x': 6, 'y': 6}], 2.0)['ok']
    assert c.state == 'loaded' and c.job is None and not c.resumable()
    r, a = c.start(3.0, inp())
    assert ('send_goal', 5.0, 5.0, None) in a and c.job.kind == 'mission'


def test_exit_keeps_a_pending_retarget_which_start_prefers():
    c = running_goto()
    c.load('goto', [{'x': 3, 'y': 3}], 1.0)
    c.tick(2.0, inp(px4_autonav=False))
    assert c.plan is not None and not c.resumable()
    c.tick(3.0, inp())                                                # back in AutoNav, armed
    assert c.status(3.0)['state'] == 'waiting_start'
    r, a = c.start(3.0, inp())
    assert ('send_goal', 3.0, 3.0, None) in a and 'resumed' not in r


def test_disarm_and_stale_px4_stop():
    c = running_goto()
    assert c.tick(1.0, inp(px4_armed=False)) == [('cancel',)] and c.reason == 'disarmed' and c.resumable()
    c = running_goto()
    assert c.tick(1.0, inp(px4_age_s=2.0)) == [('cancel',)] and c.reason == 'px4_status_stale' and c.resumable()


def test_keepalive_lapse_holds():
    c = running_goto()
    assert c.tick(1.0, inp(poll_age_s=4.9)) == []
    assert c.tick(2.0, inp(poll_age_s=5.1)) == [('cancel',)]
    assert (c.state, c.reason) == ('holding', 'link_lost')
    assert c.tick(3.0, inp()) == [] and c.state == 'holding' and c.resumable()
    assert c.status(3.0)['state'] == 'waiting_start'
    assert c.start(4.0, inp())[0]['resumed']


def test_position_bad_waits_then_holds_or_aborts():
    c = running_goto()
    assert c.tick(1.0, inp(eph=3.5)) == [('cancel',)] and c.state == 'waiting_position'
    assert c.tick(2.0, inp(eph=3.5)) == []
    assert c.tick(3.0, inp()) == [] and (c.state, c.reason) == ('holding', 'position_recovered')
    c = running_goto()
    c.tick(1.0, inp(pose=None))
    assert c.tick(40.0, inp(pose=None)) == [('cancel',)] and c.reason == 'position_lost'
    assert c.resumable() and c.start(41.0, inp(pose=None))[0]['reason'] == 'not_localised'
    assert c.status(41.0)['state'] == 'waiting_position' and c.status(41.0)['resumable']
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


def test_nav2_failure_stops_and_keeps_job():
    c = running_goto()
    c.nav_result(False, 1.0, code=104)
    assert (c.state, c.reason) == ('stopped', 'nav2_failed:104') and c.resumable()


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
    assert c.start(12.0, inp())[0]['ok'] and c.tick(21.0, inp()) == []   # each Start gets the full budget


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
    c.goal_accepted()
    assert c.motion_permitted()
    c.nav_result(True, 1.0)
    assert c.state == 'waiting' and not c.motion_permitted()
    c.tick(7.0, inp())
    c.goal_accepted()
    assert c.motion_permitted()
    c.tick(8.0, inp(px4_autonav=False))
    assert not c.motion_permitted()


def test_status_shape():
    c = running_goto()
    c.tick(1.0, inp())
    s = c.status(1.0)
    assert s['state'] == 'running' and s['pos_source'] == 'map' and s['origin_id'] is None
    assert s['job']['goal'] == {'x': 1.0, 'y': 2.0, 'yaw': None, 'place': None}
    assert s['limits']['max_speed'] == 0.15 and s['plan'] is None
    assert s['plan_loaded'] is False and s['resumable'] is False and s['job']['resume'] is None


# ------------------------------------------------------------------ nav-stop (operator stop, keeps the job)
def test_stop_keeps_job_and_reports_waiting_start():
    c = running_goto()
    r, a = c.stop()
    assert r == {'ok': True, 'stopped': True, 'step': 0} and a == [('cancel',)]
    assert (c.state, c.reason) == ('stopped', 'operator_stop') and not c.motion_permitted()
    c.tick(1.0, inp())                                                # still armed in AutoNav
    s = c.status(1.0)
    assert (s['state'], s['reason'], s['resumable']) == ('waiting_start', 'operator_stop', True)
    assert c.tick(2.0, inp()) == [] and c.state == 'stopped'          # never resumes by itself
    assert c.start(3.0, inp())[1] == [('speed_limit', 0.15), ('send_goal', 1.0, 2.0, None)]


def test_stop_during_wait_restarts_it():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 30}, {'x': 2, 'y': 0}], 0.0)
    c.start(0.0, inp())
    c.nav_result(True, 1.0)
    assert c.stop()[0]['stopped'] and c.status(5.0)['job']['resume'] == 'restart_wait'
    assert c.tick(100.0, inp()) == []                                 # the wait does not run on while stopped
    c.start(100.0, inp())
    assert c.state == 'waiting' and c.tick(129.0, inp()) == [] and c.tick(130.0, inp()) != []


def test_stop_during_waiting_position_keeps_job():
    c = running_goto()
    c.tick(1.0, inp(eph=4.0))
    assert c.stop()[0]['stopped'] and c.state == 'stopped' and c.resumable()
    assert c.tick(50.0, inp(eph=4.0)) == [] and c.state == 'stopped'  # no position_lost timer while stopped


def test_stop_is_idempotent():
    c = NavCore()
    assert c.stop() == ({'ok': True, 'stopped': False, 'reason': 'no_active_job'}, [('cancel',)])
    c.load('goto', G, 0.0)
    assert c.stop()[0]['reason'] == 'no_active_job' and c.state == 'loaded' and c.plan is not None
    c = running_goto()
    c.stop()
    before = (c.state, c.reason, c.job.step)
    assert c.stop()[0] == {'ok': True, 'stopped': False, 'reason': 'already_stopped'}
    assert (c.state, c.reason, c.job.step) == before
    c.tick(1.0, inp(px4_autonav=False))
    assert c.reason == 'operator_stop'                                # a later exit does not overwrite it


def test_cancel_after_stop_drops():
    c = running_goto()
    c.stop()
    c.cancel()
    assert c.state == 'aborted' and not c.resumable()


# ------------------------------------------------------------------ START GUARD (Codex R14-1)
def test_stop_overtaking_an_older_start_makes_it_stale():
    c = NavCore()
    c.load('goto', G, 0.0, plan_id='p1')
    seen = c.status(0.0)['stop_seq']                                  # what G-Control showed the operator
    assert c.stop()[0]['reason'] == 'no_active_job'                   # the Stop arrives FIRST: nothing to stop...
    r, a = c.start(0.5, inp(), plan_id='p1', stop_seq=seen)           # ...then the older Start
    assert (r['reason'], a) == ('stale_start', []) and c.state == 'loaded'
    assert r['stop_seq'] == seen + 1


def test_every_stop_and_cancel_bumps_stop_seq_even_noops():
    c = NavCore()
    s0 = c.stop_seq
    c.stop(); c.stop(); c.cancel(); c.cancel()
    assert c.stop_seq == s0 + 4


def test_safety_stops_bump_stop_seq():
    for kw in (dict(px4_autonav=False), dict(px4_armed=False), dict(poll_age_s=6.0), dict(eph=4.0)):
        c = running_goto()
        s0 = c.stop_seq
        c.tick(1.0, inp(**kw))
        assert c.stop_seq == s0 + 1, kw
    c = running_goto()
    s0 = c.stop_seq
    c.nav_result(False, 1.0)
    assert c.stop_seq == s0 + 1


def test_guarded_start_with_current_values_drives():
    c = NavCore()
    c.load('goto', G, 0.0, plan_id='p1')
    r, a = c.start(0.0, inp(), plan_id='p1', stop_seq=c.status(0.0)['stop_seq'])
    assert r['ok'] and ('send_goal', 1.0, 2.0, None) in a


def test_plan_changed_refused():
    c = NavCore()
    c.load('goto', G, 0.0, plan_id='p1')
    c.load('goto', [{'x': 3, 'y': 3}], 1.0, plan_id='p2')            # replaced after the operator looked
    r, a = c.start(2.0, inp(), plan_id='p1', stop_seq=c.stop_seq)
    assert (r['reason'], r['plan_id'], a) == ('plan_changed', 'p2', [])


def test_guard_checks_the_kept_job_when_resuming():
    c = NavCore()
    c.load('goto', G, 0.0, plan_id='p1')
    c.start(0.0, inp())
    c.stop()
    seq = c.stop_seq
    assert c.start(1.0, inp(), plan_id='zz', stop_seq=seq)[0]['reason'] == 'plan_changed'
    r, a = c.start(1.0, inp(), plan_id='p1', stop_seq=seq)
    assert r['resumed'] and a


def test_unguarded_start_unchanged():
    c = NavCore()
    c.load('goto', G, 0.0)
    c.stop()
    assert c.start(0.0, inp())[0]['ok']


def test_plan_id_always_a_string_and_unique():
    c = NavCore()
    r1 = c.load('goto', G, 0.0)
    assert isinstance(r1['plan_id'], str) and c.status(0.0)['plan']['plan_id'] == r1['plan_id']
    c.start(0.0, inp())
    assert c.status(0.0)['job']['plan_id'] == r1['plan_id']
    assert NavCore().load('goto', G, 0.0)['plan_id'] != r1['plan_id']
    assert c.load('goto', G, 1.0, plan_id=5)['reason'].startswith('plan_id must be')
    assert c.load('goto', G, 1.0, plan_id='')['ok'] is False


def test_stop_seq_differs_across_restarts():
    assert len({NavCore().stop_seq for _ in range(5)}) == 5


# ------------------------------------------------------------------ localised = an accepted map match (12-24)
def test_fresh_pose_without_a_match_is_not_localised():
    c = NavCore()
    c.load('goto', G, 0.0)
    c.tick(1.0, inp(fix_age_s=math.inf))
    s = c.status(1.0)
    assert (s['state'], s['pos_source'], s['localised'], s['last_fix_age_s']) == ('waiting_position', 'none', False, None)
    assert s['plan']['start_refusal'] == 'not_localised'
    c.tick(2.0, inp())
    assert c.status(2.0)['localised'] and c.status(2.0)['state'] == 'waiting_start'
    assert c.start(2.0, inp())[0]['ok']


def test_driving_stops_when_the_last_match_is_too_old():
    c = running_goto()
    assert c.tick(1.0, inp(fix_age_s=5.0)) == [] and c.motion_permitted()      # at the limit: still driving
    seq = c.stop_seq
    assert c.tick(2.0, inp(fix_age_s=5.1)) == [('cancel',)] and not c.motion_permitted()
    assert c.state == 'waiting_position' and c.stop_seq == seq + 1
    assert c.tick(3.0, inp(fix_age_s=0.2)) == [] and c.state == 'holding'      # match back: hold, never drive on
    assert c.tick(4.0, inp()) == [] and not c.motion_permitted()
    assert c.start(5.0, inp(fix_age_s=9.0))[0]['reason'] == 'not_localised' and c.resumable()
    assert c.start(6.0, inp())[0]['ok'] and not c.motion_permitted()
    c.goal_accepted()
    assert c.motion_permitted()


def test_no_match_for_long_ends_as_position_lost():
    c = running_goto()
    c.tick(1.0, inp(fix_age_s=6.0))
    assert c.tick(32.0, inp(fix_age_s=37.0)) == [('cancel',)] and c.reason == 'position_lost' and c.resumable()


def test_position_lost_during_a_wait_still_restarts_the_wait():       # Codex 12-24, finding 7
    for end in (inp(), inp(px4_armed=False)):                          # recovered, or stopped while waiting for it
        c = NavCore()
        c.load('mission', [{'x': 1, 'y': 0, 'wait_s': 60}, {'x': 2, 'y': 0}], 0.0)
        c.start(0.0, inp())
        c.nav_result(True, 1.0)
        c.tick(2.0, inp(fix_age_s=9.0))
        c.tick(3.0, end)
        assert c.resumable() and c.status(3.0)['job']['resume'] == 'restart_wait'
        r, a = c.start(4.0, inp())
        assert r['ok'] and a == [('speed_limit', 0.15)] and c.state == 'waiting' and not c.motion_permitted()
    c = running_goto()                                                 # lost while DRIVING: re-plan as before
    c.tick(2.0, inp(fix_age_s=9.0))
    c.tick(3.0, inp())
    assert c.status(3.0)['job']['resume'] == 'replan_to_goal'


def test_wrong_setup_while_driving_stops():
    c = running_goto()
    assert c.tick(1.0, inp(setup_problem='wrong_map')) == [('cancel',)] and c.reason == 'wrong_map' and c.resumable()


def test_each_leg_needs_its_own_goal_acceptance():
    c = NavCore()
    c.load('mission', [{'x': 1, 'y': 0}, {'x': 2, 'y': 0}], 0.0)
    c.start(0.0, inp())
    c.goal_accepted()
    c.nav_result(True, 1.0)
    assert c.state == 'running' and not c.motion_permitted()


# ------------------------------------------------------------------ Codex 2026-12-25: F1, F2, F3
def test_start_without_guards_is_refused_also_on_resume_and_retarget():
    c = NavCore()
    for prepare in (lambda: c.load('goto', G, 0.0), lambda: (c.start(0.0, inp()), c.stop()),
                    lambda: (c.start(0.0, inp()), c.load('goto', G, 0.0))):
        prepare()
        before = c.state
        for kw in ({'plan_id': None}, {'stop_seq': None}, {'plan_id': None, 'stop_seq': None}):
            r, a = c.start(0.0, inp(), **kw)
            assert r['reason'] == 'guard_missing' and a == [] and c.state == before


def test_start_needs_a_proven_link():
    c = NavCore()
    c.load('goto', G, 0.0)
    for age in (5.1, math.inf, math.nan):
        r, a = c.start(0.0, inp(poll_age_s=age))
        assert r['reason'] == 'no_link' and a == [] and c.state == 'loaded'
    assert Inputs().poll_age_s == math.inf                             # nothing known = no link
    c.start(0.0, inp())
    c.stop()
    assert c.start(1.0, inp(poll_age_s=6.0))[0]['reason'] == 'no_link'  # a resume too


def test_a_plan_belongs_to_the_accepted_map_version():
    c = NavCore()
    c.load('goto', G, 0.0, rev='v1')
    assert c.start(0.0, inp(rev='v2'))[0]['reason'] == 'map_changed' == c.start(0.0, inp())[0]['reason']
    assert c.start(0.0, inp(rev='v1'))[0]['ok'] and c.tick(1.0, inp(rev='v1')) == [] and c.state == 'running'
    assert ('cancel',) in c.tick(2.0, inp(rev='v2')) and (c.state, c.reason) == ('stopped', 'map_changed')
    assert c.start(3.0, inp(rev='v2'))[0]['reason'] == 'map_changed' and c.start(3.0, inp(rev='v1'))[0]['resumed']


def test_revision():
    a = {k: str(i) * 64 for i, k in enumerate(revision.KEYS)}
    assert revision.problem({**a, 'db_size': 3}, **a) is None and revision.ident(a) == revision.ident({**a, 'db_size': 3})
    for k in a:
        why = 'zones_changed_since_accept' if k == 'zones_sha256' else 'map_changed_since_accept'
        assert revision.problem(a, **{**a, k: 'f' * 64}) == why and revision.ident({**a, k: 'f' * 64}) != revision.ident(a)
        assert revision.problem(a, **{**a, k: None}) == 'map_not_verified'
        assert revision.problem({**a, k: None}, **{**a, k: None}) == 'map_not_accepted' and revision.ident({**a, k: ''}) is None
    assert revision.problem(None, **a) == revision.problem({}, **a) == revision.problem([], **a) == 'map_not_accepted'
    assert revision.problem(a) == 'map_not_verified' and revision.ident(None) is None and revision.sha('/nowhere') is None


def test_a_plan_id_is_used_once():
    c = NavCore()
    assert c.load('goto', G, 0.0, plan_id='p')['ok']
    r = c.load('goto', [{'x': 9, 'y': 9}], 1.0, plan_id='p')
    assert r['reason'] == 'plan_id_used' and c.plan.steps[0]['x'] == 1.0
    c.cancel()
    assert c.load('goto', G, 2.0, plan_id='p')['reason'] == 'plan_id_used' and c.load('goto', G, 2.0)['ok']
