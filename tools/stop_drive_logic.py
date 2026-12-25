"""Rules of the AutoNav stop drive: when the watcher must disarm, and whether a stop counts. Pure logic, no ROS (test_stop_drive.py).
Two independent rulers: the wheels (each ESC by itself) and the lidar against the wall ahead. Either one over its limit is enough."""
import math
import statistics
from dataclasses import dataclass

AUTONAV, MANUAL = 23, 0
WHEELS = {10: 'FR', 11: 'FL', 12: 'RR', 13: 'RL'}
REST_MS = 0.02            # a wheel below this stands
REST_M = 0.03             # lidar: the distance no longer changes by more than this
REST_HOLD = 3.0           # s of uninterrupted rest


@dataclass
class Case:
    trigger: str          # the event that must start the stop and be the FIRST one
    who: str              # 'script' or 'operator'
    then: tuple = ()      # events that may follow by themselves; any other one = somebody or something else took part
    need: tuple = ()      # events that MUST follow
    goes_on: tuple = ()   # streams that must still flow until the authorization is withdrawn (else they would be the reason of the stop)
    stop_s: float = 1.0
    stop_m: float = 0.30
    drive_m: float = 0.60
    drive_s: float = 8.0


CASES = {
    'kill': Case('kill', 'operator', goes_on=('permit', 'cmd', 'beat'), drive_m=1.2, drive_s=14.0),
    'manual': Case('to_manual', 'operator', goes_on=('permit', 'cmd'), drive_m=1.2, drive_s=14.0),
    'disarm': Case('disarmed', 'operator', goes_on=('permit', 'cmd'), drive_m=1.2, drive_s=14.0),
    'revoke': Case('revoke', 'script', goes_on=('cmd', 'beat')),                                                 # Stop
    'permit_silent': Case('permit_lost', 'script', goes_on=('cmd', 'beat')),                                     # the permit ends, /cmd_vel goes on
    'sender_frozen': Case('sender_lost', 'script', then=('permit_lost', 'cmd_lost'), goes_on=('beat',)),         # both end
    'cmd_silent': Case('cmd_lost', 'script', goes_on=('permit', 'beat')),                                        # /cmd_vel ends, the permit goes on
    'program_frozen': Case('beat_lost', 'script', then=('left_autonav', 'disarmed'), need=('disarmed',), goes_on=('permit', 'cmd'),
                           stop_s=2.0, stop_m=0.45),                                                             # autonav_mode hangs: PX4 disarms after ~1.1 s
}
STREAMS = dict(permit='permit_lost', cmd='cmd_lost', beat='beat_lost')


def judge(case, events, asked=None):
    """events: name -> time it HAPPENED (first time). Returns (trigger time or None, why it does not count or None).
    asked: when the script caused the stop itself; an event before that is not its effect."""
    c, ev = CASES[case], dict(events)
    if case == 'sender_frozen' and {'permit_lost', 'cmd_lost'} <= set(ev):
        if abs(ev['permit_lost'] - ev['cmd_lost']) > 0.25:
            return None, 'the two streams did not end together'
        ev['sender_lost'] = min(ev['permit_lost'], ev['cmd_lost'])
    t = ev.get(c.trigger)
    for k, x in ev.items():
        if k == c.trigger or (case == 'sender_frozen' and k in c.then):
            continue
        if k not in c.then or t is None or x < t:
            return None, f'{k} came first or does not belong here: does not count'
    if t is not None and c.who == 'script' and (asked is None or t < asked - (0.0 if c.trigger == 'revoke' else 0.25)):
        return None, f'{c.trigger} came before the script asked for it'
    return t, None


def by_revoke(setpoints, asked, last_permit, timeout=0.3):
    """Did the revoke itself stop the driving, or only the permit running out? setpoints: (time, m/s) that autonav_mode sent to PX4.
    None = the revoke did it; else the reason."""
    after = [(t, abs(v)) for t, v in setpoints if t > asked]
    first = next((t for t, v in after if v < 0.005), None)
    if not any(abs(v) > 0.05 for t, v in setpoints if asked - 0.3 < t <= asked):
        return 'autonav_mode was not driving at the revoke'
    if first is None:
        return 'autonav_mode never went to zero'
    if any(v >= 0.005 for t, v in after if t > first):
        return 'autonav_mode drove again after the revoke'
    if first >= last_permit + timeout - 0.03:
        return 'the permit had run out by then: does not prove the revoke'
    return None


@dataclass
class Limits:
    speed: float = 0.27          # m/s, 0.15 asked for
    turn: float = math.radians(10)
    clear: float = 0.80          # m from the bumper to the nearest thing ahead
    disagree: float = 0.15       # m between wheels and lidar
    no_motion: float = 4.0       # s asked to drive and still standing
    wake: float = 1.0            # s: ESCs doze at rest and need a moment
    age: dict = None

    def __post_init__(self):
        self.age = self.age or dict(status=1.5, wheel=0.3, wall=0.35, yaw=0.3, vel=0.3, rc=0.5, stick=0.5)


def wall_ahead(angle_min, inc, ranges, forward, half=math.radians(5), corridor=0.28, bumper=0.014):
    """(distance to the wall or None if there is no flat one, nearest thing in the rover's way or None). Each stands for itself."""
    wall, near = [], []
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and 0.10 < r < 25.0):
            continue
        a = math.remainder(angle_min + i * inc - forward, 2 * math.pi)
        if abs(a) >= math.pi / 2:
            continue
        x, y = r * math.cos(a), r * math.sin(a)
        if abs(a) < half:
            wall.append(x)
        if abs(y) < corridor:
            near.append(x - bumper)
    q = statistics.quantiles(wall, n=4) if len(wall) >= 8 else (0, 0, 9)
    return (statistics.median(wall) if q[2] - q[0] < 0.10 else None), (min(near) if near else None)


class Watch:
    def __init__(self, case, lim=None):
        self.c, self.l = CASES[case], lim or Limits()
        self.armed = self.nav = None
        self.t = {}                                   # source -> receipt time of the last NEW sample
        self.w = {}                                   # wheel -> (stamp, m/s, receipt time)
        self.way = {a: 0.0 for a in WHEELS}
        self.path = {a: 0.0 for a in WHEELS}
        self.wall = self.near = self.yaw = self.vel = None
        self.rc_ok, self.stick = False, 0.0
        self.t0 = self.wall0 = self.yaw0 = None       # begin of the drive
        self.tt = self.wall_t = self.way_t = None     # trigger
        self.speed_t = 0.0
        self.fast_since = None
        self.hist_wall, self.hist_wheel = [], []

    # ---- inputs, t = receipt time
    def status(self, t, armed, nav):
        self.armed, self.nav, self.t['status'] = armed, nav, t

    def wheel(self, t, addr, stamp, mps):
        old = self.w.get(addr)
        if addr not in WHEELS or not math.isfinite(mps) or (old and stamp == old[0]):
            return                                    # a repeated sample is no news
        if old and stamp < old[0]:
            return                                    # a clock running backwards: the age rule ends it
        if old and self.t0 is not None:               # the faster end of each step, so braking is never understated
            dt = min(stamp - old[0], 0.5)
            self.way[addr] += max(old[1], mps, key=abs) * dt
            self.path[addr] += max(abs(old[1]), abs(mps)) * dt      # never shrinks: rolling back is a way too
        self.w[addr] = (stamp, mps, t)
        self.hist_wheel.append((t, addr, mps, self.path[addr]))

    def scan(self, t, wall, near):
        if near is not None:
            self.near = near                          # something in the way counts, also without a wall to measure from
        if wall is None:
            return                                    # no trustworthy wall: the age rule ends the drive
        self.wall, self.t['wall'] = wall, t
        self.hist_wall.append((t, wall))

    def attitude(self, t, yaw):
        if math.isfinite(yaw):
            self.yaw, self.t['yaw'] = yaw, t

    def velocity(self, t, v):
        if math.isfinite(v):
            self.vel, self.t['vel'] = v, t

    def rc(self, t, ok):
        self.rc_ok, self.t['rc'] = ok, t

    def sticks(self, t, stick):
        self.stick, self.t['stick'] = stick, t

    # ---- phases
    def begin(self, t):
        self.t0, self.wall0, self.yaw0 = t, statistics.median(w for _, w in self.hist_wall[-5:]), self.yaw
        self.way = {a: 0.0 for a in WHEELS}
        self.path = {a: 0.0 for a in WHEELS}

    def trigger(self, t):
        """t = when it HAPPENED; a silent stream is noticed later, so everything is looked up at t."""
        self.tt = t
        self.wall_t = next((x for a, x in reversed(self.hist_wall) if a <= t), self.wall)
        at = {k: next(((v, d) for a, addr, v, d in reversed(self.hist_wheel) if addr == k and a <= t), (0.0, 0.0)) for k in WHEELS}
        self.way_t, self.speed_t = {k: x[1] for k, x in at.items()}, max(abs(x[0]) for x in at.values())
        self.before = (max(self.way_t.values()), self.wall0 - self.wall_t)

    def wheel_speed(self):
        return max((abs(v) for _, v, _ in self.w.values()), default=0.0)

    def driven(self):
        """(wheels, lidar) since the begin, m."""
        return max(abs(x) for x in self.way.values()), self.wall0 - self.wall

    def resting(self, t):
        """Since the stop: every wheel seen at rest for 0.3 s, by at least 5 samples."""
        H = [(k, abs(v)) for a, k, v, _ in self.hist_wheel[-400:] if a >= max(self.tt, t - 0.3)]
        return t - self.tt >= 0.3 and all(len([1 for k, _ in H if k == w]) >= 5 for w in WHEELS) and all(v <= REST_MS for _, v in H)

    def rolling(self):
        a, b = self.driven()
        return a > 0.18 and b > 0.18 and self.wheel_speed() > 0.08

    def stale(self, t):
        for k, lim in self.l.age.items():
            if k != 'wheel' and t - self.t.get(k, -1e9) > lim:
                return f'no fresh data: {k}'
        for a, n in WHEELS.items():
            s = self.w.get(a)
            if s and t - s[2] <= self.l.age['wheel']:
                continue
            resting = s and abs(s[1]) <= REST_MS and (self.t0 is None or t - self.t0 < self.l.wake)
            if not resting:
                return f'no fresh data: wheel {n}'
        return None

    def check(self, t):
        """The reason to disarm now, or None. Valid from begin() to the end of the measurement."""
        l, c = self.l, self.c
        if t - self.t.get('status', -1e9) <= l.age['status'] and not self.armed:
            # disarmed or not: the kill switch and its radio link must be seen alive to the end
            return 'no fresh data: rc' if t - self.t.get('rc', -1e9) > l.age['rc'] else None if self.rc_ok else 'transmitter lost'
        s = self.stale(t)
        if s:
            return s
        if not self.rc_ok:
            return 'transmitter lost'
        if self.stick > 0.05:
            return 'a stick was moved'
        v = max(self.wheel_speed(), abs(self.vel))
        self.fast_since = (self.fast_since or t) if v > l.speed else None
        if v > 1.5 * l.speed or (self.fast_since and t - self.fast_since > 0.15):
            return f'too fast: {v:.2f} m/s'
        if abs(math.remainder(self.yaw - self.yaw0, 2 * math.pi)) > l.turn:
            return 'turned too far'
        if self.near is not None and self.near < l.clear:
            return f'only {self.near:.2f} m free ahead'
        a, b = self.driven()
        gone = max(max(self.path.values()), abs(b))
        if abs(a - abs(b)) > l.disagree:
            return f'wheels say {a:.2f} m, lidar says {b:.2f} m'
        if self.tt is None:
            if gone > c.drive_m:
                return f'drove {gone:.2f} m without the stop'
            if t - self.t0 > c.drive_s:
                return 'took too long without the stop'
            if t - self.t0 > l.no_motion and max(a, abs(b)) < 0.05:
                return 'does not move'
        else:
            d = max(max(self.path[k] - self.way_t[k] for k in WHEELS), abs(self.wall_t - self.wall))
            if d > c.stop_m + 0.05:
                return f'rolled {d:.2f} m after the stop'
            if t - self.tt > c.stop_s + 0.5 and self.wheel_speed() > REST_MS:
                return f'still turning {t - self.tt:.1f} s after the stop'
        return None

    def result(self, t):
        """After the measurement: numbers and what is wrong with them. No evidence = no pass. The stop time of each ruler is its first
        sample of the final rest, never earlier than a real sample; a hole in the data while it may still move = no pass."""
        bad = []
        W = [(a, x) for a, x in self.hist_wall if a >= self.tt]
        if len(W) < 20:
            return dict(ok=False, why=['too little lidar data'])
        T = [self.tt] + [a for a, _ in W] + [t]
        if max(b - a for a, b in zip(T, T[1:])) > self.l.age['wall']:
            bad.append('hole in the lidar data')
        end = statistics.median(x for _, x in W[-10:])
        moved = [a for a, x in W if abs(x - end) > REST_M]
        stop_l = (next((a for a, _ in W if a > moved[-1]), t) if moved else W[0][0]) - self.tt
        way_l = max(abs(self.wall_t - x) for _, x in W)
        stop_w = 0.0
        for k, n in WHEELS.items():
            H = [(a, v) for a, addr, v, _ in self.hist_wheel if addr == k and a >= self.tt]
            if not H:
                bad.append(f'no wheel data after the stop: {n}')
                continue
            if abs(H[-1][1]) > REST_MS:
                bad.append(f'wheel {n} not seen at rest')
            P = [(self.tt, 1.0)] + H                  # at the stop it was turning
            if max(b - a for a, b in zip([x[0] for x in P], [x[0] for x in H] + [t])) > self.l.age['wheel']:
                bad.append(f'hole in the data of wheel {n}')     # rest is seen, never assumed
            last = max(a for a, v in P if abs(v) > REST_MS)
            stop_w = max(stop_w, next((a for a, _ in H if a > last), t) - self.tt)
        stop = max(stop_l, stop_w)
        way_w = max(self.path[k] - self.way_t[k] for k in WHEELS)
        if self.speed_t <= 0.08:
            bad.append('was not driving at the stop')
        if min(self.before) <= 0.12:
            bad.append(f'had driven too little before the stop: {min(self.before):.2f} m')
        if stop > self.c.stop_s:
            bad.append(f'stopped too late: {stop:.2f} s')
        if max(way_w, way_l) > self.c.stop_m:
            bad.append('rolled too far')
        if t - self.tt - stop < REST_HOLD:
            bad.append('not 3 s at rest')
        return dict(ok=not bad, why=bad, speed_at_stop=round(self.speed_t, 2), stop_s=round(stop, 2), stop_wheels_s=round(stop_w, 2),
                    stop_lidar_s=round(stop_l, 2), way_wheels_m=round(way_w, 3), way_lidar_m=round(way_l, 3))
