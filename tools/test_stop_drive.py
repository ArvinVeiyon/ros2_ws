import math
import pytest
from stop_drive_logic import AUTONAV, MANUAL, WHEELS, Limits, Watch, wall_ahead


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
        if dead != 'rc' and self.k % 10 == 0: w.rc(t, self.rc and not f.get('rc_lost'), self.stick)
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


def test_operator_driving_in_manual_is_left_alone_but_neutral_stick_is_watched():
    s = World('manual', stop_after=99); s.settle(); s.until(2.0)
    s.nav, s.stick = MANUAL, 0.3; s.w.status(s.t, True, MANUAL); s.w.rc(s.t, True, 0.3); assert s.until(1.0) is None
    s.stick = 0.0; assert s.until(9) is not None


def test_wheel_asleep_after_a_real_zero_is_fine_but_after_motion_not():
    s = World(); s.settle(); assert s.until(5.0) is None
    s.lie = dict(dead='wheel'); assert s.until(2.0) is None and s.w.result(s.t)['ok']
    s = World(stop_after=1.0); s.settle()
    while s.trig is None: assert s.until(0.01) is None
    s.lie = dict(dead='wheel'); assert 'wheel RR' in s.until(2.0)


def test_disarmed_needs_nothing():
    s = World(); s.settle(); s.until(2.0); s.w.status(s.t, False, AUTONAV); s.w.wheel(s.t, 10, 1e6, 9.0)
    assert s.w.check(s.t) is None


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


def test_a_stop_noticed_late_is_measured_from_when_it_happened():
    s = World(); s.settle()
    while not s.w.rolling(): s.step(); assert s.w.check(s.t) is None
    s.trig = s.t
    for _ in range(25): s.step()
    s.w.trigger(s.trig); assert s.until(5.0) is None
    r = s.w.result(s.t); assert 0.35 < r['stop_s'] < 0.55 and 0.05 < r['way_wheels_m'] < 0.075, r
