#!/usr/bin/env python3
"""ONE AutoNav stop while driving slowly on the floor, watched and measured.  autonav_stop_drive.py CASE   (cases: stop_drive_logic.CASES)

⛔ MOVES THE ROVER, up to ~1 m straight ahead at 0.15 m/s. Only after the operator's go for THIS case. It never arms and never selects a mode.
Two processes that watch each other: this one (watcher) sees every sensor and disarms; its child (sender) drives, and only while the watcher's
authorization for THIS run is younger than 0.25 s by its own stamp. Sender frozen: the permit runs out in autonav_mode (0.3 s) and the watcher
disarms. Watcher dead or frozen: the sender withdraws for good. Disarm command without effect for 0.4 s: autonav_mode is frozen, so PX4 disarms
by itself (disarm guard). The authorization ends for good as soon as all wheels were seen at rest for 0.3 s, at the latest with the stop's time
limit; in the case kill Terra is disarmed at that same moment. Until then the commands MUST go on, or the test would prove nothing.
A frozen program is NEVER woken, only ended (SIGKILL): a woken one could go on with old commands. systemd starts autonav_mode again.
Every case ends DISARMED. Raw data and result: ~/rover_data/stop_drive/<time>_<case>/ . Exit 0 = counted and passed.
On the rover only the cases in CLEARED run; the others wait for their own review.
"""
import argparse
import csv
import json
import math
import os
import queue
import secrets
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import EscStatus, FailsafeFlags, InputRc, ManualControlSetpoint, OffboardControlMode, RoverSpeedSetpoint, VehicleAttitude, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stop_drive_logic import AUTONAV, CASES, MANUAL, REST_HOLD, STREAMS, WHEELS, Watch, by_revoke, judge, wall_ahead  # noqa: E402

QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
SPEED, ERPM_TO_MS, KILL_CH, KILL_US = 0.15, 0.0039, 12, 1700
LIDAR_FORWARD = math.pi / 2                      # /scan_lidar_raw is mounted at yaw -90 deg
GAP = 0.25                                       # s without a message = the stream has ended
MIN_WALL, MAX_WALL = 2.5, 6.0
CLEARED = ()      # ⛔ NONE. Operator 12-25: Claude never drives the vehicle itself; it moves only from G-Control through AutoNav. Simulator only.
now = time.monotonic


class Bad(Exception):
    pass


LINES = queue.SimpleQueue()


def out(text):
    """Printing never holds up the watcher, whatever the terminal does."""
    LINES.put(text)


def printer():
    while True:
        print(LINES.get(), flush=True)


def born(pid):
    """Start time of a process: together with the pid its identity. None = gone."""
    try:
        return open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()[19]
    except (OSError, IndexError):
        return None


def freeze(pid, start):
    """SIGSTOP. The process is never woken. finish() ends it, only once the rover is confirmed disarmed; if this script dies before, it stays frozen
    (PX4 has disarmed then, AutoNav is missing in G-Control): sudo systemctl restart rover-autonav-mode, disarmed."""
    fd = os.pidfd_open(pid)                       # a handle on the process itself: it cannot end up at another one with the same number
    try:
        if born(pid) == start:
            signal.pidfd_send_signal(fd, signal.SIGSTOP)
    finally:
        os.close(fd)


def sender(token):
    """Stand-in for Nav2 + nav manager. Drives only on a fresh authorization of this run. One word per line on stdin."""
    rclpy.init()
    n = rclpy.create_node('stop_drive_sender')
    cmd, per = n.create_publisher(Twist, '/cmd_vel', 1), n.create_publisher(Header, '/nav_manager/motion_permit', 1)
    lock = threading.Lock()                       # no permit may slip out after the revoke
    st = dict(cmd=True, permit=True, ok=-1e9, started=False, end=False)

    def on_ok(m):
        age = n.get_clock().now().nanoseconds / 1e9 - (m.stamp.sec + m.stamp.nanosec / 1e9)
        if m.frame_id == 'end:' + token:
            st['end'] = True
        elif m.frame_id == 'ok:' + token and -0.05 < age < 0.25:
            st['ok'] = now() - max(age, 0.0)
    n.create_subscription(Header, '/stop_drive/watch', on_ok, QOS)
    permit = lambda what: per.publish(Header(stamp=n.get_clock().now().to_msg(), frame_id=what))

    def listen():
        for line in sys.stdin:
            w = line.strip()
            if w == 'revoke':
                with lock:
                    st['permit'] = False
                    permit('revoke')
            elif w in ('permit', 'cmd'):
                st[w] = False
        st['end'] = True
    threading.Thread(target=listen, daemon=True).start()
    k, me, born_t = 0, f'stopdrive-{os.getpid()}', None
    while not st['end']:
        end = now() + 0.05
        while now() < end:
            rclpy.spin_once(n, timeout_sec=max(0.0, end - now()))
            if st['end']:
                break
        if st['end']:                             # ended while listening: not one more command
            break
        fresh = now() - st['ok'] < 0.25
        if st['started'] and (not fresh or now() - born_t > 25.0):
            break
        if not fresh:
            continue
        born_t = born_t or now()
        st['started'] = True
        with lock:
            if st['permit'] and k % 2 == 0:
                permit(me)
        if st['cmd']:
            t = Twist()
            t.linear.x = SPEED
            cmd.publish(t)
        k += 1
    for _ in range(3):
        permit('revoke')
        cmd.publish(Twist())
        time.sleep(0.03)


class Drive:
    def __init__(self, a, out_dir):
        self.a, self.case, self.w, self.dir = a, CASES[a.case], Watch(a.case), out_dir
        self.token = secrets.token_hex(6)
        self.n = rclpy.create_node('stop_drive_watch')
        self.raw = []                             # written to disk only at the end
        self.kill = None                          # None = never heard
        self.last = {}                            # stream -> last receipt
        self.events = {}                          # event -> time it happened, first time only
        self.asked = None                         # when the script caused the stop
        self.withdrawn = None                     # when the authorization ended
        self.reason = None                        # PX4's reason of the last disarm
        self.foreign = None
        self.sender = None
        self.pid = self.start = None
        self.owned = False                        # True once READY was said for a DISARMED rover: only then this run may disarm or freeze
        self.froze = False
        self.over = set()                         # streams that have ended: their return is an event
        self.esc_off = {}
        self.pub_t, self.permit_pubs = 0.0, 0
        S = lambda t, k, f: self.n.create_subscription(t, k, f, QOS)
        S(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status)
        S(EscStatus, '/fmu/out/esc_status', self.on_esc)
        S(LaserScan, '/scan_lidar_raw', self.on_scan)
        S(VehicleAttitude, '/fmu/out/vehicle_attitude', self.on_att)
        S(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos)
        S(InputRc, '/fmu/out/input_rc', self.on_rc)
        S(ManualControlSetpoint, '/fmu/out/manual_control_setpoint', self.on_stick)
        S(Header, '/nav_manager/motion_permit', self.on_permit)
        S(Twist, '/cmd_vel', self.on_cmd)
        S(OffboardControlMode, '/fmu/in/offboard_control_mode', self.on_beat)
        S(RoverSpeedSetpoint, '/fmu/in/rover_speed_setpoint', self.on_setpoint)
        S(FailsafeFlags, '/fmu/out/failsafe_flags', self.on_flags)
        self.setpoints, self.permit_sent, self.signal_lost = [], 0.0, None
        self.ok_pub = self.n.create_publisher(Header, '/stop_drive/watch', QOS)
        self.vc = self.n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', QOS)
        self.pos_ok, self.sysid = False, 1

    # ---- inputs
    def row(self, *x):
        self.raw.append((round(now(), 3), *x))

    def event(self, k, t=None):
        if self.w.t0 is not None and k not in self.events:
            self.events[k] = t or now()
            self.row('event', k, round(self.events[k], 3))

    def young(self, us, limit=0.3):
        """A message counts by ITS stamp, not by its arrival: delayed data is old data."""
        slack = 2.0 if self.a.sim else 0.0        # the simulated flight controller's clock wanders; on the rover data is < 0.03 s old (12-25)
        self.age = time.time() - us / 1e6
        return -0.2 - slack < self.age < limit + slack

    def when(self):
        """The moment the message just checked by young() was MADE, on this script's clock."""
        return now() if self.a.sim else now() - max(self.age, 0.0)

    def on_status(self, m):
        if not self.young(m.timestamp, 1.0):
            return
        armed = bool(m.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        nav = int(m.nav_state)
        if self.w.armed and not armed:
            self.reason = int(m.latest_disarming_reason)
            self.event('disarmed')
        if self.w.armed is False and armed:
            self.event('armed_again')
        if self.w.nav is not None and nav != self.w.nav:
            self.event('to_manual' if nav == MANUAL and self.w.nav == AUTONAV else 'left_autonav' if self.w.nav == AUTONAV else 'mode_changed')
        if (armed, nav) != (self.w.armed, self.w.nav):
            out(f'  PX4: {"ARMED" if armed else "disarmed"}, mode {({23: "AutoNav", 0: "Manual"}).get(nav, nav)}')
        self.sysid = m.system_id
        self.w.status(now(), armed, nav)
        self.row('status', armed, nav, m.latest_disarming_reason)

    def on_esc(self, m):
        if not self.young(m.timestamp):
            return
        for i, e in enumerate(m.esc[:m.esc_count]):
            if not e.timestamp or not (m.esc_online_flags >> i) & 1:
                continue
            # the ESC's own stamp runs on another clock: the smallest offset seen is "fresh", anything 0.3 s behind that is old
            off = m.timestamp - e.timestamp
            self.esc_off[e.esc_address] = min(off, self.esc_off.get(e.esc_address, off))
            if off - self.esc_off[e.esc_address] < 300000:
                self.w.wheel(self.when(), e.esc_address, e.timestamp / 1e6, e.esc_rpm * ERPM_TO_MS)
        self.row('esc', *[round(self.w.w.get(a, (0, math.nan))[1], 3) for a in WHEELS])

    def on_scan(self, m):
        if not self.young((m.header.stamp.sec + m.header.stamp.nanosec / 1e9) * 1e6, 0.35):
            return
        wall, near = wall_ahead(m.angle_min, m.angle_increment, m.ranges, LIDAR_FORWARD)
        self.w.scan(self.when(), wall, near)
        self.row('scan', wall, near)

    def on_att(self, m):
        if not self.young(m.timestamp):
            return
        q = m.q
        self.w.attitude(now(), math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))

    def on_pos(self, m):
        if not self.young(m.timestamp):
            return
        self.pos_ok = bool(m.xy_valid and m.v_xy_valid and m.eph < 1.0)
        self.w.velocity(now(), math.hypot(m.vx, m.vy) if m.v_xy_valid else math.nan)
        self.row('pos', round(m.vx, 3), round(m.vy, 3), round(m.eph, 2))

    def on_rc(self, m):
        if not self.young(m.timestamp):
            return
        if m.channel_count < KILL_CH:
            if self.kill:
                self.event('kill_lost')
            self.kill = None                      # not heard is not "off"
            return
        kill = bool(m.values[KILL_CH - 1] > KILL_US)      # bool: a numpy bool is never "is False"
        if self.kill is False and kill:
            self.event('kill', self.when())
        if self.kill is True and not kill:
            self.event('kill_released')
        if kill != self.kill:
            self.row('kill', kill)
        self.kill = kill
        self.w.rc(now(), not bool(m.rc_lost or m.rc_failsafe))

    def on_stick(self, m):
        x = max(abs(m.throttle), abs(m.roll), abs(m.yaw))
        if m.valid and math.isfinite(x) and self.young(m.timestamp):      # anything else counts as "no sticks heard"
            self.w.sticks(now(), x)
            if self.w.t0 is None or x > 0.05:
                self.row('stick', round(x, 3))

    def on_beat(self, m):
        self.last['beat'] = now()
        if 'beat' in self.over:
            self.event('beat_back')

    def on_setpoint(self, m):
        self.setpoints.append((now(), float(m.speed_body_x)))
        self.row('setpoint', round(float(m.speed_body_x), 3))

    def on_flags(self, m):
        if self.w.t0 is not None and m.offboard_control_signal_lost and self.signal_lost is None:
            self.signal_lost = now()
            self.row('signal_lost')

    def on_permit(self, m):
        if self.withdrawn is None:
            if m.frame_id == 'revoke':
                self.event('revoke')
                self.over.add('permit')
            elif 'permit' in self.over:
                self.event('permit_back')
            elif not self.sender or m.frame_id != f'stopdrive-{self.sender.pid}':
                self.foreign = f'permit of someone else: {m.frame_id}'
        if m.frame_id != 'revoke':
            self.last['permit'] = now()
            if self.withdrawn is None and 'permit' not in self.over:
                self.permit_sent = now() - max(0.0, time.time() - m.stamp.sec - m.stamp.nanosec / 1e9)      # it runs out from its stamp
        self.row('permit', m.frame_id)

    def on_cmd(self, m):
        self.last['cmd'] = now()
        if not self.sender or self.w.t0 is None:
            self.foreign = 'a /cmd_vel of someone else'
        if self.withdrawn is None and 'cmd' in self.over:
            self.event('cmd_back')
        self.row('cmd', m.linear.x, m.angular.z)

    # ---- helpers
    def spin(self, s):
        end = now() + s
        while now() < end:
            rclpy.spin_once(self.n, timeout_sec=max(0.0, min(0.01, end - now())))

    def streams(self):
        for k, name in STREAMS.items():
            if k in self.over or (self.withdrawn is not None and k != 'beat'):
                continue                          # we ended these ourselves
            if now() - self.last.get(k, self.w.t0 + 0.5) > GAP:
                self.event(name, self.last.get(k, self.w.t0))
                self.over.add(k)

    def owners(self):
        """Exactly one source each, all the time. (G-Control's own Offboard signal comes over MAVLink and is not visible here.)"""
        if now() - self.pub_t < 0.1:
            return
        self.pub_t = now()
        c = self.n.count_publishers
        mine = (1,) if self.withdrawn is None else (0, 1)         # the sender ends itself after the withdrawal
        if c('/cmd_vel') not in mine or c('/nav_manager/motion_permit') - self.permit_pubs not in mine:
            raise Bad('another program can send /cmd_vel or a permit')
        if c('/fmu/in/offboard_control_mode') != 1:
            raise Bad('not exactly one source of the "still alive" signal')
        if born(self.pid) != self.start:
            raise Bad('autonav_mode was restarted')

    def say(self, word):
        self.asked = now()
        self.sender.stdin.write(word + '\n')
        self.sender.stdin.flush()

    def authorize(self, ok):
        self.ok_pub.publish(Header(stamp=self.n.get_clock().now().to_msg(), frame_id=('ok:' if ok else 'end:') + self.token))

    def is_disarmed(self):
        return self.w.armed is False and now() - self.w.t.get('status', -1e9) < 1.5

    def disarm(self):
        """Commands first; without effect for 0.4 s freeze autonav_mode, so that PX4's own signal check disarms. No step can stop the next."""
        t0 = now()
        while not self.is_disarmed() and now() - t0 < 10.0:
            try:
                if not self.a.sim_no_disarm:
                    v = VehicleCommand(command=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0, param2=21196.0, target_system=self.sysid,
                                       target_component=1, source_system=1, source_component=1, from_external=True)
                    v.timestamp = self.n.get_clock().now().nanoseconds // 1000
                    self.vc.publish(v)
            except Exception as e:
                out(f'disarm command failed: {e!r}')
            if not self.froze and now() - t0 > 0.4:
                self.froze = True
                out('⚠️  NOT DISARMED YET: KILL SWITCH')
                try:
                    freeze(self.pid, self.start)
                except OSError as e:
                    out(f'freeze failed: {e!r}')
            try:
                self.spin(0.05)
            except Exception as e:                # a broken message must not end the disarming
                out(f'{e!r}')
                time.sleep(0.01)
        return 'command; autonav_mode frozen as well' if self.froze else 'command'

    # ---- the run
    def preflight(self):
        pids = [int(p) for p in subprocess.run(['pgrep', '-x', 'autonav_mode'], capture_output=True, text=True).stdout.split()]
        if self.a.mode_pid:
            pids = [self.a.mode_pid]
        if len(pids) != 1:
            raise Bad(f'expected one autonav_mode, found {pids}')
        self.pid = pids[0]
        self.start = born(self.pid)
        if not self.a.sim:
            self.live_checks()
        self.spin(3.0)
        if not self.is_disarmed():
            raise Bad('Terra is armed, or no status: disarm first')
        if self.n.count_publishers('/cmd_vel'):
            raise Bad('something else publishes /cmd_vel')
        if self.n.count_publishers('/fmu/in/offboard_control_mode') != 1:
            raise Bad('not exactly one source of the "still alive" signal')
        others = sorted(i.node_name for i in self.n.get_publishers_info_by_topic('/nav_manager/motion_permit'))
        if others not in ([], ['rover_nav_manager']):              # it sends permits only during a mission; ours would then see a foreign one
            raise Bad(f'unknown sender of permits: {others}')
        self.permit_pubs = len(others)
        self.still_ready()

    def live_checks(self):
        exe = os.path.realpath(f'/proc/{self.pid}/exe')
        if exe != os.path.realpath(os.path.expanduser('~/ros2_ws/install/autonav_mode/lib/autonav_mode/autonav_mode')) or '(deleted)' in os.readlink(f'/proc/{self.pid}/exe'):
            raise Bad(f'autonav_mode is not the installed one: {exe}')
        since = time.time() - float(open('/proc/uptime').read().split()[0]) + int(self.start) / os.sysconf('SC_CLK_TCK') - 1
        log = subprocess.run(['journalctl', f'_PID={self.pid}', '--since', f'@{int(since)}', '--no-pager', '-o', 'cat'], capture_output=True, text=True).stdout
        for need in ('motion permit REQUIRED', 'disarm guard ON: position lost 3.0 s', 'position wait ON', 'collision-stop ON', 'collision-stop LIDAR ON'):
            if need not in log:
                raise Bad(f'autonav_mode did not report "{need}"')
        import struct
        from pymavlink import mavutil
        m = mavutil.mavlink_connection('tcp:127.0.0.1:5760', source_system=254)
        for name, want in (('COM_OBL_RC_ACT', 7), ('COM_OF_LOSS_T', 1.0), ('RC_MAP_KILL_SW', KILL_CH)):
            got = None
            for _ in range(4):
                m.mav.param_request_read_send(1, 1, name.encode(), -1)
                end = now() + 1.5
                while now() < end and got is None:
                    x = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=0.3)
                    if x and x.param_id == name and (x.get_srcSystem(), x.get_srcComponent()) == (1, 1):
                        got = struct.unpack('<i', struct.pack('<f', x.param_value))[0] if x.param_type == 6 else x.param_value
                if got is not None:
                    break
            if got != want:
                raise Bad(f'{name} is {got}, needs {want}')
        m.close()

    def still_ready(self):
        w = self.w
        s = w.stale(now())
        for bad, why in ((s, s), (self.foreign, self.foreign), (not self.pos_ok, 'position not good'), (self.kill is not False, 'the kill switch is on or not heard'),
                         (not w.rc_ok, 'no transmitter'), (w.stick > 0.05, 'a stick is not centred'),
                         (w.wheel_speed() > 0.02, 'a wheel turns'), (now() - self.last.get('beat', -1e9) > 0.5, 'no "still alive" signal of autonav_mode'),
                         (born(self.pid) != self.start, 'autonav_mode was restarted'),
                         (w.wall is None or not MIN_WALL < w.wall < MAX_WALL, f'the wall ahead must be {MIN_WALL}-{MAX_WALL} m away, is {w.wall}'),
                         (w.near is None or w.near < MIN_WALL - 0.1, f'only {w.near} m free ahead')):
            if bad:
                raise Bad(why)

    def run(self):
        self.preflight()
        if self.a.check:
            return dict(ok=True, why=[], checked_only=True, wall=round(self.w.wall, 2), free=round(self.w.near, 2))
        # started now, not at the drive: a program start takes processor time from the sensors
        self.sender = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--sender', self.token], stdin=subprocess.PIPE, text=True, start_new_session=True)
        end = now() + 6.0
        while self.n.count_publishers('/cmd_vel') == 0 or self.n.count_subscribers('/stop_drive/watch') == 0:
            self.spin(0.05)
            if now() > end:
                raise Bad('the sender did not start')
        self.spin(2.0)
        self.still_ready()
        self.owners()
        if not self.is_disarmed():
            raise Bad('armed too early: disarm, then start again')
        self.owned = True
        out(f'READY for "{self.a.case}": select AutoNav and arm. 5 s later Terra drives ahead.')
        end, good = now() + self.a.wait, None
        while good is None or now() - good < 5.0:
            self.spin(0.05)
            if self.w.armed and self.w.nav == AUTONAV:
                self.still_ready()
                self.owners()
                good = good or now()
            elif good or now() > end:
                raise Bad('disarmed again or nobody armed: nothing done')
        self.last.pop('permit', None)
        self.last.pop('cmd', None)
        self.w.begin(now())
        out('DRIVING')
        return self.drive()

    def drive(self):
        c = self.case
        while True:
            t = now()
            if self.withdrawn is None and self.w.tt is not None and (t - self.w.tt >= c.stop_s or (self.w.resting(t) and not c.need)):
                for k in c.goes_on:               # still flowing? else its end would be the reason of the stop
                    if STREAMS[k] in self.events or t - self.last.get(k, -1e9) > GAP:
                        raise Bad(f'{k} did not go on: does not prove this stop')
                for k in c.need:
                    if k not in self.events:
                        raise Bad(f'{k} did not happen within {c.stop_s:.0f} s')
                self.withdrawn = t
                if self.a.case == 'kill':         # at rest by the kill alone: now make sure that letting go of it changes nothing
                    self.authorize(False)
                    self.killed_for = round(t - self.w.tt, 2)
                    self.disarm()
            self.authorize(self.withdrawn is None)
            self.spin(0.02)
            self.streams()
            self.owners()
            t = now()
            why = self.w.check(t) or self.foreign
            if why:
                raise Bad(why)
            ev = {k: v for k, v in self.events.items() if not (self.a.case == 'kill' and k == 'disarmed' and self.withdrawn and v >= self.withdrawn)}
            tt, why = judge(self.a.case, ev, self.asked)
            if why:
                raise Bad(why)
            if tt is not None and self.w.tt is None:
                self.w.trigger(min(tt, self.asked or tt))      # from the request, not from when it was heard
                out(f'STOP seen: {c.trigger}')
            if self.w.tt is not None and t - self.w.tt > c.stop_s + REST_HOLD + 0.5:
                break
            if c.who == 'script' and self.asked is None and self.w.rolling():
                if self.a.case == 'sender_frozen':
                    self.asked = now()
                    freeze(self.sender.pid, born(self.sender.pid))
                elif self.a.case == 'program_frozen':
                    self.asked, self.froze = now(), True
                    freeze(self.pid, self.start)
                else:
                    self.say({'revoke': 'revoke', 'permit_silent': 'permit', 'cmd_silent': 'cmd'}[self.a.case])
        res = self.w.result(now())
        extra = [f'{k} did not happen' for k in c.need if k not in self.events]
        if self.a.case == 'kill' and self.reason not in (4, 9):
            extra.append(f'disarmed by something else (reason {self.reason})')
        if self.a.case == 'disarm' and self.reason not in ((3, 4) if self.a.sim else (4,)):
            extra.append(f'not disarmed by a command (reason {self.reason})')
        if self.a.case == 'program_frozen' and self.reason != 14:
            extra.append(f'not disarmed by the failsafe (reason {self.reason})')
        if self.a.case == 'program_frozen' and (self.signal_lost is None or self.signal_lost > self.events.get('disarmed', 0) + 1.0):
            extra.append('PX4 did not report the lost signal')
        if self.a.case == 'revoke':
            why = by_revoke(self.setpoints, self.asked, self.permit_sent)
            extra += [why] if why else []
            res['zero_after_s'] = next((round(t - self.asked, 3) for t, v in self.setpoints if t > self.asked and abs(v) < 0.005), None)
        res['why'] += extra
        res['ok'] = not res['why']
        res['stop_at'] = round(self.w.tt, 3)
        return res

    def finish(self, res):
        """Every step for itself: none may keep the next from running."""
        def step(f):
            try:
                return f()
            except Exception as e:
                res.setdefault('cleanup', []).append(repr(e))
        for x in (signal.SIGTERM, signal.SIGINT, signal.SIGHUP):  # from here on nothing interrupts
            signal.signal(x, signal.SIG_IGN)
        res['armed_after_stop'] = bool(self.w.armed)
        if self.withdrawn is None:
            self.withdrawn = now()
        for _ in range(2):
            step(lambda: self.authorize(False))
        if self.owned and not self.is_disarmed():
            res['disarmed_by'] = step(self.disarm)
        if self.sender:                           # ended, not woken, armed or not
            step(self.sender.kill)
            step(lambda: self.sender.wait(2))
        if self.froze and self.is_disarmed() and born(self.pid) == self.start:
            step(lambda: os.kill(self.pid, signal.SIGKILL))
        res['disarmed'] = self.is_disarmed()
        if self.a.case == 'kill' and res['ok']:   # held without a gap until here: disarmed and the sender gone
            step(lambda: self.spin(0.3))
            gone = self.sender.poll() is not None
            if self.kill is not True or not self.w.rc_ok or {'kill_released', 'kill_lost'} & set(self.events) or now() - self.w.t.get('rc', -1e9) > 0.5 or not gone:
                res.update(ok=False, why=res['why'] + ['the kill switch was not held to the end'])
        if self.owned and self.a.case == 'kill':  # said after every run, also after an error
            safe = res['disarmed'] and self.sender.poll() is not None
            out('Disarmed and the sender has ended: the kill switch may be released.' if safe else '⛔ KEEP THE KILL SWITCH ON')
        res['events'] = {k: round(v - (self.w.tt or self.w.t0 or v), 2) for k, v in self.events.items()}
        if self.owned and not res['disarmed']:
            res.update(ok=False, why=res.get('why', []) + ['NOT CONFIRMED DISARMED'])
            out('⛔ NOT CONFIRMED DISARMED: KILL SWITCH')

    def save(self, res):
        with open(f'{self.dir}/raw.csv', 'w', newline='') as f:
            csv.writer(f).writerows([('t', 'source', 'a', 'b', 'c', 'd'), *self.raw])
        json.dump(res, open(f'{self.dir}/result.json', 'w'), indent=1)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('case', nargs='?', choices=list(CASES))
    p.add_argument('--sender', default=None)
    p.add_argument('--wait', type=float, default=90.0)
    p.add_argument('--out', default=None)
    p.add_argument('--check', action='store_true', help='only the checks before a drive; nothing is sent')
    p.add_argument('--sim', action='store_true')
    p.add_argument('--mode-pid', type=int, default=0)
    p.add_argument('--sim-no-disarm', action='store_true')
    a = p.parse_args()
    if a.sender:
        return sender(a.sender)
    if not a.case:
        p.error('CASE missing')
    if a.sim != (os.environ.get('ROS_DOMAIN_ID', '0') != '0') or ((a.mode_pid or a.sim_no_disarm) and not a.sim):
        p.error('--sim belongs to a ROS domain of its own, and the --sim options only to --sim')
    if not a.sim and a.case not in CLEARED:
        p.error(f'"{a.case}" is not cleared for the rover yet, only: {CLEARED}')
    out_dir = a.out or os.path.expanduser(f'~/rover_data/stop_drive/{time.strftime("%Y%m%d_%H%M%S")}_{a.case}')
    os.makedirs(out_dir, exist_ok=True)
    threading.Thread(target=printer, daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    d, res = Drive(a, out_dir), dict(ok=False, why=['interrupted'])
    try:
        res = d.run()
    except Bad as e:
        res = dict(ok=False, why=[str(e)])
    except KeyboardInterrupt:
        pass
    except Exception as e:                        # whatever it is: disarm first, then report
        res = dict(ok=False, why=[repr(e)])
    finally:
        d.finish(res)
    res = dict(case=a.case, **res)
    d.save(res)
    out(('PASS ' if res['ok'] else 'DOES NOT COUNT ') + json.dumps(res))
    time.sleep(0.2)                               # let the printer finish
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
