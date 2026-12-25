import math
import pytest
from stop_drive_logic import AUTONAV, CASES, WHEELS, Watch, by_revoke, judge, wall_ahead


class World:
    """An ideal rover, 100 Hz; hooks make single sources lie or go silent."""
    def __init__(self, case='revoke', stop_after=0.4, **lie):
        self.k, self.x, self.v, self.lie, self.w = 0, 0.0, 0.0, lie, Watch(case)
        self.armed, self.nav, self.stick, self.rc = True, AUTONAV, 0.0, True
        self.stop_after, self.trig = stop_after, None

    t = property(lambda s: s.k / 100)

    def step(self, on=True):
        self.k += 1
        t, w = self.t, self.w
        want = 0.15 if self.trig is None or t - self.trig < self.stop_after else 0.0
        self.v = want if on else 0.0
        self.x += self.v / 100
        f = self.lie if w.t0 is not None and t - w.t0 > 1.5 else {}
        dead = f.get('dead', '')
        if dead != 'status' and self.k % 50 == 0: w.status(t, self.armed, self.nav)
        if dead != 'yaw': w.attitude(t, 0.0 + f.get('turn', 0.0))
        if dead != 'vel': w.velocity(t, f.get('vel', self.v))
        if dead != 'rc' and self.k % 10 == 0: w.rc(t, self.rc and not f.get('rc_lost')); w.sticks(t, self.stick)
        if self.k % 4 == 0:
            for a in WHEELS:
                if dead == 'wheel' and a == 12: continue
                w.wheel(t, a, 5.0 if f.get('repeat') and a == 12 else t, self.v * f.get('slip', 1.0))
        if self.k % 10 == 0 and dead != 'wall': w.scan(t, None if f.get('no_wall') else 4.0 - self.x, f.get('near', 3.9 - self.x))

    def settle(self):
        for _ in range(200): self.step(on=False)
        assert self.w.stale(self.t) is None
        self.w.begin(self.t)

    def until(self, seconds, stop=True):
        for _ in range(int(seconds * 100)):
            self.step()
            r = self.w.check(self.t)
            if r: return r
            if stop and self.trig is None and self.w.rolling():
                self.trig = self.t; self.w.trigger(self.t)
        return None


def test_good_stop():
    s = World(); s.settle(); assert s.until(6.5) is None
    r = s.w.result(s.t); assert r['ok'], r
    assert 0.35 < r['stop_s'] < 0.55 and 0.04 < r['way_wheels_m'] < 0.08


def test_late_stop_is_caught_and_fails():
    s = World(stop_after=1.3); s.settle(); assert s.until(7.0) is None
    assert any('too late' in x for x in s.w.result(s.t)['why'])


def test_never_stops():
    s = World(stop_after=99); s.settle(); assert 'after the stop' in s.until(9)


@pytest.mark.parametrize('lie, reason', [
    (dict(dead='status'), 'status'), (dict(dead='yaw'), 'yaw'), (dict(dead='vel'), 'vel'), (dict(dead='rc'), 'rc'), (dict(dead='wheel'), 'wheel RR'),
    (dict(repeat=True), 'wheel RR'), (dict(dead='wall'), 'wall'), (dict(no_wall=True), 'wall'), (dict(turn=0.2), 'turned'), (dict(vel=0.5), 'too fast'),
    (dict(near=0.5), 'free ahead'), (dict(slip=0.0), 'wheels say'), (dict(slip=1.7), 'wheels say'), (dict(rc_lost=True), 'transmitter')])
def test_faults_while_driving(lie, reason):
    s = World(**lie); s.settle(); r = s.until(7.5, stop=False)
    assert r and reason in r, r


def test_no_trigger_ends_by_distance():
    s = World(); s.settle(); assert 'without the stop' in s.until(9, stop=False)


def test_stands_although_asked():
    s = World(); s.settle()
    for _ in range(450):
        s.step(on=False); r = s.w.check(s.t)
        if r: break
    assert r == 'does not move'


def test_a_moved_stick_ends_the_test():
    s = World('manual'); s.settle(); s.until(2.0)
    s.stick = 0.3; assert s.until(1.0) == 'a stick was moved'


def test_a_silent_wheel_is_never_rest():
    s = World(); s.settle(); assert s.until(4.0) is None
    s.lie = dict(dead='wheel'); assert 'wheel RR' in s.until(2.0)
    s = World(stop_after=1.0); s.settle()
    while s.trig is None: assert s.until(0.01) is None
    s.lie = dict(dead='wheel'); assert 'wheel RR' in s.until(2.0)


def test_disarmed_needs_nothing():
    s = World(); s.settle(); s.until(2.0); s.w.status(s.t, False, AUTONAV); s.w.wheel(s.t, 10, 1e6, 9.0)
    assert s.w.check(s.t) is None
    k = World('kill'); k.settle(); k.until(2.0); k.w.status(k.t, False, AUTONAV)
    k.w.rc(k.t, False); assert k.w.check(k.t) == 'transmitter lost'; k.w.rc(k.t, True)      # Codex 17:59
    assert k.w.check(k.t) is None and 'rc' in k.w.check(k.t + 0.8)       # disarmed or not: the kill must stay visible


def test_wall():
    n = 500; inc = 2 * math.pi / n; f = math.pi / 2
    def scan(d, hole=None):
        out = []
        for i in range(n):
            a = math.remainder(i * inc - f, 2 * math.pi)
            out.append(d / math.cos(a) if abs(a) < 1.2 else float('inf'))
        return out
    w, near = wall_ahead(0.0, inc, scan(3.0), f); assert abs(w - 3.0) < 0.01 and abs(near - 2.986) < 0.01
    r = scan(3.0); k = int(f / inc) + 10; r[k] = 1.0                     # one thin thing in the way
    w, near = wall_ahead(0.0, inc, r, f); assert abs(w - 3.0) < 0.02 and near < 1.0
    r = scan(3.0); r[int(f / inc) - 7:int(f / inc) + 1] = [1.0] * 8      # half wall, half door frame
    assert wall_ahead(0.0, inc, r, f)[0] is None
    assert wall_ahead(0.0, inc, [float('nan')] * n, f) == (None, None)
    r = [float('inf')] * n; r[int(f / inc) - 3:int(f / inc) + 4] = [0.4] * 7     # Codex 17:40: seven returns, no wall, but something is there
    assert wall_ahead(0.0, inc, r, f)[0] is None and wall_ahead(0.0, inc, r, f)[1] < 0.4


def test_a_stop_noticed_late_is_measured_from_when_it_happened():
    s = World(); s.settle()
    while not s.w.rolling(): s.step(); assert s.w.check(s.t) is None
    s.trig = s.t
    for _ in range(25): s.step()
    s.w.trigger(s.trig); assert s.until(5.0) is None
    r = s.w.result(s.t); assert 0.35 < r['stop_s'] < 0.55 and 0.05 < r['way_wheels_m'] < 0.075, r


def test_codex_late_zeros_and_a_still_lidar_are_no_pass():
    """Codex 17:31: moving right before the stop, lidar still, first wheel zeros only at +1.4 s; was a pass with 0.0 s."""
    w = Watch('kill'); w.status(0, True, AUTONAV)
    for a in WHEELS: w.wheel(0.0, a, 0.0, 0.0)
    w.scan(0.0, 4.0, 3.9); w.attitude(0, 0.0); w.begin(0.0)
    for i in range(1, 31):
        for a in WHEELS: w.wheel(i * .04, a, i * .04, 0.15)
        w.scan(i * .04, 4.0 - i * .006, 3.0)
    w.trigger(1.2); x = w.wall
    for i in range(1, 50): w.scan(1.2 + i * .1, x, 3.0)
    for i in range(80):
        for a in WHEELS: w.wheel(2.6 + i * .04, a, 2.6 + i * .04, 0.0)
    r = w.result(6.1); assert not r['ok'] and r['stop_wheels_s'] >= 1.39 and any('hole' in x for x in r['why']), r


def test_rolling_back_counts_as_way_and_clock_running_backwards_is_no_data():
    w = Watch('kill'); w.t0 = 0.0
    for i in range(101): w.wheel(i * .01, 10, i * .01, 0.2 if i < 50 else -0.2)
    assert w.path[10] > 0.19 and abs(w.way[10]) < 0.02
    w.wheel(1.02, 10, 0.5, 0.0); assert w.w[10][2] == 1.0


def test_something_in_the_way_counts_without_a_wall():
    w = Watch('kill'); w.scan(1.0, None, 0.4); assert w.near == 0.4 and 'wall' not in w.t


@pytest.mark.parametrize('case', CASES)
def test_only_the_right_event_first(case):
    c, ask = CASES[case], 5.0 if CASES[case].who == 'script' else None
    good = {'permit_lost': 5.0, 'cmd_lost': 5.05} if case == 'sender_frozen' else {c.trigger: 5.0}
    assert judge(case, good, ask) == (5.0, None) and judge(case, {}, ask) == (None, None)
    for other in ('kill', 'to_manual', 'left_autonav', 'disarmed', 'revoke', 'permit_lost', 'cmd_lost', 'beat_lost', 'kill_released', 'kill_lost', 'permit_back', 'cmd_back', 'beat_back', 'armed_again', 'mode_changed'):
        if other in good: continue
        assert judge(case, {**good, other: 4.5}, ask)[1], (case, other, 'before')
        assert bool(judge(case, {**good, other: 5.6}, ask)[1]) == (other not in c.then or case == 'sender_frozen' and other in good), (case, other, 'after')
    if ask: assert judge(case, good, 9.0)[1] and judge(case, good, None)[1]


def test_frozen_sender_needs_both_ends_together():
    assert judge('sender_frozen', {'permit_lost': 5.0, 'cmd_lost': 5.6}, 5.0)[1]


def test_codex_one_almost_zero_then_silence_is_no_pass():
    w = Watch('kill'); w.status(0, True, AUTONAV)
    for a in WHEELS: w.wheel(0.0, a, 0.0, 0.0)
    w.scan(0.0, 4.0, 3.9); w.attitude(0, 0.0); w.begin(0.0)
    for i in range(1, 36):
        for a in WHEELS: w.wheel(i * .04, a, i * .04, 0.15)
        w.scan(i * .04, 4.0 - i * .006, 3.0)
    w.trigger(1.4)
    for a in WHEELS: w.wheel(1.49, a, 1.49, 0.019)
    assert not w.resting(1.8)
    for i in range(1, 50): w.scan(1.4 + i * .1, w.wall, 3.0)
    assert any('hole' in x for x in w.result(6.3)['why'])


def test_resting_needs_all_wheels():
    s = World(stop_after=0.4); s.settle()
    while s.trig is None: s.until(0.01)
    assert not s.w.resting(s.t); s.until(0.5); assert not s.w.resting(s.t); s.until(0.5); assert s.w.resting(s.t)


def test_the_revoke_must_have_done_it():
    sp = lambda zero, again=99: [(i * .02, 0.15 if i * .02 < zero or i * .02 >= again else 0.0) for i in range(400)]
    assert by_revoke(sp(5.05), 5.0, 4.95) is None
    assert 'run out' in by_revoke(sp(5.24), 5.0, 4.95) and 'never' in by_revoke(sp(99), 5.0, 4.95)
    assert 'again' in by_revoke(sp(5.05, 6.0), 5.0, 4.95) and 'not driving' in by_revoke(sp(4.0), 5.0, 4.95)


@pytest.mark.parametrize('case', ['revoke', 'program_frozen'])
def test_radio_lost_after_the_disarm_counts_in_every_case(case):
    s = World(case); s.settle(); s.until(2.0); s.w.status(s.t, False, AUTONAV); assert s.w.check(s.t) is None
    s.w.rc(s.t, False); assert s.w.check(s.t) == 'transmitter lost'
