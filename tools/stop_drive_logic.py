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
    trigger: str          # the event that must start the stop; any other one before it = the case does not count
    who: str              # 'script' or 'operator'
    stop_s: float = 1.0
    stop_m: float = 0.30
    drive_m: float = 0.60
    drive_s: float = 8.0


CASES = {
    'kill': Case('kill', 'operator', drive_m=1.2, drive_s=14.0),
    'manual': Case('left_autonav', 'operator', drive_m=1.2, drive_s=14.0),
    'disarm': Case('disarmed', 'operator', drive_m=1.2, drive_s=14.0),
    'revoke': Case('revoke', 'script'),                        # Stop
    'permit_silent': Case('permit_lost', 'script'),            # the permit ends, /cmd_vel goes on
    'sender_frozen': Case('permit_lost', 'script'),            # both end
    'cmd_silent': Case('cmd_lost', 'script'),                  # /cmd_vel ends, the permit goes on
    'program_frozen': Case('beat_lost', 'script', stop_s=2.0, stop_m=0.45),   # autonav_mode hangs: PX4 disarms after ~1.1 s
}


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
        self.age = self.age or dict(status=1.5, wheel=0.3, wall=0.35, yaw=0.3, vel=0.3, rc=0.5)


def wall_ahead(angle_min, inc, ranges, forward, half=math.radians(5), corridor=0.28, bumper=0.014):
    """(distance to the wall, nearest thing in the rover's way), both None if the lidar gives no trustworthy wall."""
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
    if len(wall) < 8:
        return None, None
    q = statistics.quantiles(wall, n=4)
    return (statistics.median(wall) if q[2] - q[0] < 0.10 else None), (min(near) if near else None)


class Watch:
    def __init__(self, case, lim=None):
        self.c, self.l = CASES[case], lim or Limits()
        self.armed = self.nav = None
        self.t = {}                                   # source -> receipt time of the last NEW sample
        self.w = {}                                   # wheel -> (stamp, m/s, receipt time)
        self.way = {a: 0.0 for a in WHEELS}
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
        if old and self.t0 is not None:
            self.way[addr] += mps * min(max(stamp - old[0], 0.0), 0.5)
        self.w[addr] = (stamp, mps, t)
        self.hist_wheel.append((t, addr, mps, self.way[addr]))

    def scan(self, t, wall, near):
        if wall is None:
            return                                    # no trustworthy wall: the age rule ends the drive
        self.wall, self.near, self.t['wall'] = wall, near, t
        self.hist_wall.append((t, wall))

    def attitude(self, t, yaw):
        if math.isfinite(yaw):
            self.yaw, self.t['yaw'] = yaw, t

    def velocity(self, t, v):
        if math.isfinite(v):
            self.vel, self.t['vel'] = v, t

    def rc(self, t, ok, stick):
        self.rc_ok, self.stick, self.t['rc'] = ok, stick, t

    # ---- phases
    def begin(self, t):
        self.t0, self.wall0, self.yaw0 = t, statistics.median(w for _, w in self.hist_wall[-5:]), self.yaw
        self.way = {a: 0.0 for a in WHEELS}

    def trigger(self, t):
        """t = when it HAPPENED; a silent stream is noticed later, so everything is looked up at t."""
        self.tt = t
        self.wall_t = next((x for a, x in reversed(self.hist_wall) if a <= t), self.wall)
        at = {k: next(((v, d) for a, addr, v, d in reversed(self.hist_wheel) if addr == k and a <= t), (0.0, 0.0)) for k in WHEELS}
        self.way_t, self.speed_t = {k: x[1] for k, x in at.items()}, max(abs(x[0]) for x in at.values())

    def wheel_speed(self):
        return max((abs(v) for _, v, _ in self.w.values()), default=0.0)

    def driven(self):
        """(wheels, lidar) since the begin, m."""
        return max(abs(x) for x in self.way.values()), self.wall0 - self.wall

    def rolling(self):
        a, b = self.driven()
        return a > 0.12 and b > 0.12 and self.wheel_speed() > 0.08

    def stale(self, t):
        for k, lim in self.l.age.items():
            if k != 'wheel' and t - self.t.get(k, -1e9) > lim:
                return f'no fresh data: {k}'
        for a, n in WHEELS.items():
            s = self.w.get(a)
            if s and t - s[2] <= self.l.age['wheel']:
                continue
            resting = s and abs(s[1]) <= REST_MS and (self.t0 is None or self.tt is not None or t - self.t0 < self.l.wake)
            if not resting:
                return f'no fresh data: wheel {n}'
        return None

    def check(self, t):
        """The reason to disarm now, or None. Valid from begin() to the end of the measurement."""
        l, c = self.l, self.c
        if t - self.t.get('status', -1e9) <= l.age['status'] and not self.armed:
            return None                               # nothing left to stop
        s = self.stale(t)
        if s:
            return s
        if not self.rc_ok:
            return 'transmitter lost'
        if self.nav == MANUAL and abs(self.stick) > 0.05:
            return None                               # the operator drives
        v = max(self.wheel_speed(), abs(self.vel))
        self.fast_since = (self.fast_since or t) if v > l.speed else None
        if v > 1.5 * l.speed or (self.fast_since and t - self.fast_since > 0.15):
            return f'too fast: {v:.2f} m/s'
        if abs(math.remainder(self.yaw - self.yaw0, 2 * math.pi)) > l.turn:
            return 'turned too far'
        if self.near is not None and self.near < l.clear:
            return f'only {self.near:.2f} m free ahead'
        a, b = self.driven()
        if abs(a - abs(b)) > l.disagree:
            return f'wheels say {a:.2f} m, lidar says {b:.2f} m'
        if self.tt is None:
            if max(a, abs(b)) > c.drive_m:
                return f'drove {max(a, abs(b)):.2f} m without the stop'
            if t - self.t0 > c.drive_s:
                return 'took too long without the stop'
            if t - self.t0 > l.no_motion and max(a, abs(b)) < 0.05:
                return 'does not move'
        else:
            d = max(max(abs(self.way[k] - self.way_t[k]) for k in WHEELS), abs(self.wall_t - self.wall))
            if d > c.stop_m + 0.05:
                return f'rolled {d:.2f} m after the stop'
            if t - self.tt > c.stop_s + 0.5 and self.wheel_speed() > REST_MS:
                return f'still turning {t - self.tt:.1f} s after the stop'
        return None

    def result(self, t):
        """After the measurement: numbers and what is wrong with them. No evidence = no pass."""
        bad = []
        W = [(a, x) for a, x in self.hist_wall if a >= self.tt]
        if len(W) < 20 or W[-1][0] < t - 0.5:
            return dict(ok=False, why=['too little lidar data'])
        end = statistics.median(x for _, x in W[-10:])
        moved = [a for a, x in W if abs(x - end) > REST_M]
        stop_l = (next((a for a, _ in W if a > moved[-1]), t) if moved else W[0][0]) - self.tt
        stop_w = 0.0
        for k, n in WHEELS.items():
            H = [(a, v) for a, addr, v, _ in self.hist_wheel if addr == k and a >= self.tt]
            if not H:
                bad.append(f'no wheel data after the stop: {n}')
                continue
            if abs(H[-1][1]) > REST_MS:
                bad.append(f'wheel {n} not seen at rest')
            turning = [a for a, v in H if abs(v) > REST_MS]
            if turning:
                stop_w = max(stop_w, next((a for a, _ in H if a > turning[-1]), t) - self.tt)
        stop = max(stop_l, stop_w)
        way_w = max(abs(self.way[k] - self.way_t[k]) for k in WHEELS)
        way_l = self.wall_t - end
        if self.speed_t < 0.08:
            bad.append('was not driving at the stop')
        if stop > self.c.stop_s:
            bad.append(f'stopped too late: {stop:.2f} s')
        if max(way_w, abs(way_l)) > self.c.stop_m:
            bad.append('rolled too far')
        if t - self.tt - stop < REST_HOLD:
            bad.append('not 3 s at rest')
        return dict(ok=not bad, why=bad, speed_at_stop=round(self.speed_t, 2), stop_s=round(stop, 2), stop_wheels_s=round(stop_w, 2),
                    stop_lidar_s=round(stop_l, 2), way_wheels_m=round(way_w, 3), way_lidar_m=round(way_l, 3))
