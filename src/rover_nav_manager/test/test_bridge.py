import pytest
from rover_nav_manager.bridge import BridgeControl, Slip


class Sim:
    def __init__(self):
        self.b, self.t, self.current, self.armed, self.px4_age = BridgeControl(), 100.0, 'p1', False, 0.1
        self.placed, self.slipping, self.eph, self.vel, self.br, self.age = True, False, 0.1, True, {'id': '', 'sending': False, 'reason': 'not_asked'}, 0.1
        self.follow, self.gps = True, False

    def run(self, s=1.0):
        for _ in range(max(1, int(s * 2))):
            self.t += 0.5
            self.req, self.line = self.b.update(self.t, self.current, self.armed, self.px4_age, self.placed, self.slipping,
                                                self.br, self.age, self.vel and self.br['sending'], self.eph, self.current, self.gps)
            if self.follow:                             # what gate.hpp does
                what, i = self.req.split(':')
                i = self.br['id'] if self.armed and self.br['sending'] else i      # the bridge keeps its own
                on = self.armed and self.br['sending'] or what == 'on' and not self.armed
                self.br = {'id': i if on else '', 'sending': on, 'reason': '' if on else 'not_asked'}
        return self.line['state'], self.line['reason']

    def confirm(self, plan='p1'):
        return self.b.confirm(self.t, plan, self.current, self.armed, self.px4_age, self.placed, self.gps)


def ready():
    s = Sim()
    s.run()
    assert s.confirm() is None
    assert s.run(2) == ('ready_to_arm', None)
    return s


def test_nothing_without_the_floor():
    s = Sim()
    assert s.run(5) == ('off', 'confirm_floor') and s.line['needs_floor'] and s.req == 'off:'
    s.current = None
    assert s.run() == ('off', 'no_plan_loaded') and not s.line['needs_floor']


@pytest.mark.parametrize('kw,why', [({'armed': True}, 'disarm_first'), ({'current': None}, 'no_plan_loaded'), ({'current': 'p2'}, 'plan_changed'),
                                    ({'placed': False}, 'position_not_valid'), ({'px4_age': 3.0}, 'px4_status_stale'), ({'px4_age': float('nan')}, 'px4_status_stale'), ({'gps': True}, 'gps_active'), ({'gps': None}, 'gps_unknown')])
def test_confirm_refused(kw, why):
    s = Sim()
    vars(s).update(kw)
    assert s.confirm() == why
    s.run()
    assert s.req.startswith('off:')


def test_whole_drive_and_sixty_seconds():
    s = ready()
    s.armed = True
    assert s.run(300) == ('in_use', None)
    s.armed = False
    assert s.run(50)[0] == 'ready_to_arm'
    s.run(15)
    assert s.req == 'off:' and s.run() == ('off', 'disarmed') and s.line['needs_floor']


def test_cancel_and_new_goal_need_a_new_yes():
    for new in (None, 'p2'):
        s = ready()
        s.current = new
        s.run(2)
        assert s.req == 'off:' and not s.br['sending']
    assert s.line['reason'] == 'confirm_floor'
    assert s.confirm('p1') == 'plan_changed' and s.confirm('p2') is None


def test_unused_ends():
    s = ready()
    assert s.run(590)[0] == 'ready_to_arm'
    assert s.run(20) == ('off', 'not_used')


def test_retarget_drives_on_but_needs_its_own_word_after_the_disarm():
    s = ready()
    s.armed = True
    s.run()
    s.current = 'p2'
    assert s.run() == ('in_use', None)
    s.armed = False
    s.run(2)
    assert s.req == 'off:' and s.line['needs_floor'] and s.line['plan_id'] == 'p2'


def test_confirm_twice_is_one_word():
    s = ready()
    i = s.b.id
    assert s.confirm() is None and s.b.id == i
    s.armed = s.slipping = True
    s.run()
    assert s.req == f'fault:{i}'


def test_slip_faults_the_bridge_in_use_also_after_a_manager_restart():
    s = ready()
    s.armed, i = True, s.b.id
    s.run()
    s.b = BridgeControl()
    assert s.run() == ('in_use', None)
    s.slipping = True
    s.run()
    assert s.req == f'fault:{i}'


def test_not_ready_on_another_id():
    s = ready()
    s.follow = False
    s.b.id = 'new'
    assert s.run()[0] == 'getting_ready'


def test_cancel_after_the_goal_was_reached():
    s = ready()                                          # the finished job keeps its id
    s.b.cancelled = True
    s.run(2)
    assert s.req == 'off:'


def test_position_lost_later_does_not_end_it():
    s = ready()
    s.armed, s.placed = True, False
    assert s.run(30)[0] == 'in_use' and s.req.startswith('on:')


def test_position_lost_before_it_begins_waits():
    s = Sim()
    s.follow = False
    s.run()
    s.confirm()
    s.placed = False
    assert s.run() == ('getting_ready', 'position_not_valid') and s.req.startswith('off:')


def test_slip_faults_until_the_bridge_stops():
    s = ready()
    s.armed, i = True, s.b.id
    s.run()
    s.follow, s.slipping = False, True
    s.run()
    s.slipping = False
    s.run(2)
    assert s.req == f'fault:{i}'
    s.armed, s.br = False, {'id': '', 'sending': False, 'reason': 'wheels_slip'}
    assert s.run() == ('off', 'wheels_slip') and s.req == 'off:' and s.line['needs_floor']
    assert s.confirm() is None and s.b.id != i


def test_slip_disarmed_is_nothing():
    s = ready()
    s.slipping = True                                   # pushed by hand / the map jumped while it stands
    assert s.run(5)[0] == 'ready_to_arm'


def test_swing_seen_by_the_bridge():
    s = ready()
    s.armed, s.follow = True, False
    s.br = {'id': s.b.id, 'sending': True, 'reason': 'wheels_swing'}
    assert s.run() == ('off', 'wheels_swing') and s.b.id is None


def test_px4_silent_or_bridge_gone():
    s = ready()
    s.px4_age = 6.0
    s.run()
    assert s.req == 'off:'
    s = ready()
    s.age = 10.0
    assert s.run() == ('off', 'bridge_not_running')


def test_waits_for_px4_and_uncertainty():
    s = Sim()
    s.vel = False
    s.run()
    s.confirm()
    assert s.run(3) == ('getting_ready', 'waiting_for_px4')
    s.vel, s.eph = True, 3.5
    assert s.run() == ('getting_ready', 'uncertainty_too_high')


def slip(v_map, v_odom, s=6.0, noise=0.0):
    k, hit = Slip(), False
    for i in range(int(s * 2)):
        t = i * 0.5
        hit |= k.add(t, (v_map * t + noise * (i % 2), 0.0, 0.0), (v_odom * t, 0.0, 0.0))
    return hit


def test_slip_rule():
    assert slip(0.0, 0.3) and slip(0.0, 0.3, noise=0.05)
    assert not slip(0.3, 0.3) and not slip(0.2, 0.3)     # driving, also with bad wheel scale
    assert not slip(0.0, 0.0) and not slip(0.0, 0.05)
    assert not slip(0.0, 0.3, s=1.0)                     # too short to say


def test_an_old_fault_does_not_end_a_new_confirmation():
    s = Sim()
    s.follow, s.br = False, {'id': 'old', 'sending': False, 'reason': 'wheels_slip'}
    s.run()
    assert s.confirm() is None
    assert s.run() == ('getting_ready', 'waiting_for_bridge') and s.req == f'on:{s.b.id}'


def test_gps_comes_up_before_the_bridge_begins():
    for gps, why in ((True, 'gps_active'), (None, 'gps_unknown')):
        s = Sim()
        s.follow = False
        s.run()
        s.confirm()
        s.gps = gps
        assert s.run() == ('off', why) and s.req == 'off:'
    s = ready()
    s.armed, s.gps = True, True                          # later it does not take the speed away
    assert s.run(5)[0] == 'in_use'


def test_start_needs_the_word_and_a_speed_px4_uses():
    s = ready()
    s.armed = True
    s.run()
    start = lambda br=s.br, age=0.1, gps=False, fused=True, vel=True, indoor=True: s.b.start_problem(br, age, gps, fused, vel, indoor)       # noqa: E731
    assert start() is None
    assert start(None) == start(age=3.1) == start(age=float('nan')) == 'bridge_not_running'
    assert start(fused=False) == start(vel=False) == 'wheel_speed_not_used'
    assert start(gps=None) == 'gps_unknown'
    assert start({**s.br, 'reason': 'wheels_swing'}) == 'wheels_swing'
    assert start({'id': '', 'sending': False}) == 'floor_not_confirmed'
    assert start(None, gps=True, indoor=False) is None and start({'id': '', 'sending': False}, gps=True, indoor=False) is None      # outdoors
    assert start(gps=True) == start(None, gps=True) == start({'id': '', 'sending': False}, gps=True) == 'gps_active'      # GPS in the house vouches for nothing
    s.b.end(None)
    assert start() == start(gps=True) == start(age=99.0) == 'floor_not_confirmed'


def test_gps_ends_a_new_word_while_the_bridge_is_still_on_the_old_one():
    s = ready()
    s.follow = False                                     # still sending on p1
    s.current = 'p2'
    s.run()
    assert s.confirm('p2') is None
    s.gps = True
    assert s.run()[1] != 'ready_to_arm' and s.req.startswith('off:') and s.b.id is None


def test_a_safety_stop_uses_the_word_up_and_stays_visible():
    s = ready()
    s.armed = True
    s.run()
    stop = {'id': '7', 'reason': 'overspeed', 'speed': 0.31}
    s.b.stopped(stop)
    assert s.b.start_problem(s.br, 0.1, False, True, True) == 'floor_not_confirmed'      # still armed, the bridge still sends
    s.armed = False
    s.run(3)
    f = s.b.last_fault
    assert s.req.startswith('off:') and s.line['needs_floor'] and (f['reason'], f['speed']) == ('overspeed', 0.31) and f['stamp_utc'] > 1e9
    s.run(100)
    s.current = 'p2'
    s.run()
    assert s.b.last_fault == f                            # another goal does not hide it
    assert s.confirm('p2') is None and s.b.last_fault is None
    s.b.stopped(stop)                                     # a late repeat of the old one does not end the new word
    assert s.b.id and s.b.last_fault is None
    for bad in (None, 'x', {}, {'id': '8', 'reason': 3}):
        s.b.stopped(bad)
    assert s.b.id
    s.b.stopped({'id': '9', 'reason': 'not_stopping', 'speed': float('nan')})
    assert s.b.id is None and s.b.last_fault['speed'] is None


def test_faults_of_the_bridge_are_kept_too():
    s = ready()
    s.armed = True
    s.run()
    s.slipping = True
    s.run()
    assert s.b.last_fault['reason'] == 'wheels_slip' and s.b.last_fault['speed'] is None
    s.b.stopped({'id': '1', 'reason': 'wheels_slip', 'speed': 0.2})                     # the same one, now with its speed
    assert s.b.last_fault['speed'] == 0.2
