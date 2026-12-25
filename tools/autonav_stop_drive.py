#!/usr/bin/env python3
"""ONE AutoNav stop while driving slowly on the floor, watched and measured.  autonav_stop_drive.py CASE   (cases: stop_drive_logic.CASES)

⛔ MOVES THE ROVER, up to ~1 m straight ahead at 0.15 m/s. Only after the operator's go for THIS case. It never arms and never selects a mode.
Two processes that watch each other: this one (watcher) sees every sensor and disarms; its child (sender) drives, and only while the watcher's
"ok" is younger than 0.25 s. Sender frozen: the permit runs out in autonav_mode (0.3 s) and the watcher disarms. Watcher dead or frozen: the
sender withdraws. Disarm command without effect for 0.4 s: autonav_mode is frozen, so PX4 disarms by itself (disarm guard).
Every case ends DISARMED, and only then is a frozen program woken or ended: a woken sender could open the permit again.
Raw data and result: ~/rover_data/stop_drive/<time>_<case>/ . Exit 0 = counted and passed.
"""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import EscStatus, InputRc, ManualControlSetpoint, OffboardControlMode, VehicleAttitude, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Header

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stop_drive_logic import AUTONAV, CASES, MANUAL, REST_HOLD, WHEELS, Watch, wall_ahead  # noqa: E402

QOS = QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT)
SPEED, ERPM_TO_MS, KILL_CH, KILL_US = 0.15, 0.0039, 12, 1700
LIDAR_FORWARD = math.pi / 2                      # /scan_lidar_raw is mounted at yaw -90 deg
GAP = 0.25                                       # s without a message = the stream has ended
MIN_WALL, MAX_WALL = 2.5, 6.0
now = time.monotonic


class Bad(Exception):
    pass


def sender():
    """Stand-in for Nav2 + nav manager. Drives only while the watcher says ok. One word per line on stdin."""
    rclpy.init()
    n = rclpy.create_node('stop_drive_sender')
    cmd, per = n.create_publisher(Twist, '/cmd_vel', 1), n.create_publisher(Header, '/nav_manager/motion_permit', 1)
    st = dict(cmd=True, permit=True, ok=-1e9, started=False, end=False)
    n.create_subscription(Header, '/stop_drive/watch', lambda m: st.__setitem__('ok', now()) if m.frame_id == 'ok' else st.__setitem__('end', True), QOS)
    permit = lambda what: per.publish(Header(stamp=n.get_clock().now().to_msg(), frame_id=what))

    def listen():
        for line in sys.stdin:
            w = line.strip()
            if w == 'revoke':
                st['permit'] = False
                permit('revoke')
            elif w in ('permit', 'cmd'):
                st[w] = False
        st['end'] = True
    threading.Thread(target=listen, daemon=True).start()
    k, me = 0, f'stopdrive-{os.getpid()}'
    while not st['end']:
        end = now() + 0.05
        while now() < end:
            rclpy.spin_once(n, timeout_sec=max(0.0, end - now()))
        fresh = now() - st['ok'] < 0.25
        if st['started'] and not fresh:
            break
        if not fresh:
            continue
        st['started'] = True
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
    def __init__(self, a, out):
        self.a, self.case, self.w, self.out = a, CASES[a.case], Watch(a.case), out
        self.n = rclpy.create_node('stop_drive_watch')
        self.raw = csv.writer(open(f'{out}/raw.csv', 'w', newline=''))
        self.raw.writerow(['t', 'source', 'a', 'b', 'c', 'd'])
        self.kill = None
        self.last = {}                            # stream -> last receipt
        self.events = {}                          # event -> time
        self.foreign = None
        self.sender = None
        self.pid = None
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
        S(OffboardControlMode, '/fmu/in/offboard_control_mode', lambda m: self.last.__setitem__('beat', now()))
        self.ok_pub = self.n.create_publisher(Header, '/stop_drive/watch', QOS)
        self.vc = self.n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', QOS)
        self.pos_ok, self.stick, self.sysid = False, 0.0, 1

    # ---- inputs
    def row(self, *x):
        self.raw.writerow([f'{now():.3f}', *x])

    def event(self, k, t=None):
        if self.w.t0 is not None and k not in self.events:
            self.events[k] = t or now()
            self.row('event', k, f'{self.events[k]:.3f}')

    def on_status(self, m):
        armed = bool(m.arming_state == VehicleStatus.ARMING_STATE_ARMED)
        if self.w.armed and not armed:
            self.event('disarmed')
        if self.w.nav == AUTONAV and m.nav_state != AUTONAV:
            self.event('left_autonav')
        if (armed, m.nav_state) != (self.w.armed, self.w.nav):
            print(f'  PX4: {"ARMED" if armed else "disarmed"}, mode {({23: "AutoNav", 0: "Manual"}).get(m.nav_state, m.nav_state)}', flush=True)
        self.sysid = m.system_id
        self.w.status(now(), armed, m.nav_state)
        self.row('status', armed, m.nav_state, m.latest_disarming_reason)

    def on_esc(self, m):
        for i, e in enumerate(m.esc[:m.esc_count]):
            if e.timestamp and (m.esc_online_flags >> i) & 1:
                self.w.wheel(now(), e.esc_address, e.timestamp / 1e6, e.esc_rpm * ERPM_TO_MS)
        self.row('esc', *[round(self.w.w.get(a, (0, math.nan))[1], 3) for a in WHEELS])

    def on_scan(self, m):
        wall, near = wall_ahead(m.angle_min, m.angle_increment, m.ranges, LIDAR_FORWARD)
        self.w.scan(now(), wall, near)
        self.row('scan', wall, near)

    def on_att(self, m):
        q = m.q
        self.w.attitude(now(), math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))

    def on_pos(self, m):
        self.pos_ok = m.xy_valid and m.v_xy_valid and m.eph < 1.0
        self.w.velocity(now(), math.hypot(m.vx, m.vy) if m.v_xy_valid else math.nan)
        self.row('pos', round(m.vx, 3), round(m.vy, 3), round(m.eph, 2))

    def on_rc(self, m):
        kill = bool(m.channel_count >= KILL_CH and m.values[KILL_CH - 1] > KILL_US)      # numpy bool: "is False" would never be true
        if kill and self.kill is False:
            self.event('kill')
        if kill != self.kill:
            self.row('kill', kill)
        self.kill = kill
        self.w.rc(now(), not bool(m.rc_lost or m.rc_failsafe), self.stick)

    def on_stick(self, m):
        self.stick = max(abs(m.throttle), abs(m.roll), abs(m.yaw)) if m.valid else 0.0

    def on_permit(self, m):
        mine = self.sender and m.frame_id == f'stopdrive-{self.sender.pid}'
        if m.frame_id == 'revoke':
            self.event('revoke')
        elif not mine:
            self.foreign = f'permit of someone else: {m.frame_id}'
        self.last['permit'] = now()
        self.row('permit', m.frame_id)

    def on_cmd(self, m):
        self.last['cmd'] = now()
        if not self.sender or self.w.t0 is None:
            self.foreign = 'a /cmd_vel of someone else'
        self.row('cmd', m.linear.x, m.angular.z)

    # ---- helpers
    def spin(self, s):
        end = now() + s
        while now() < end:
            rclpy.spin_once(self.n, timeout_sec=max(0.0, min(0.01, end - now())))

    def streams(self):
        for k, name in (('permit', 'permit_lost'), ('cmd', 'cmd_lost'), ('beat', 'beat_lost')):
            if k in self.last and now() - self.last[k] > GAP:
                self.event(name, self.last[k])

    def say(self, word):
        try:
            self.sender.stdin.write(word + '\n')
            self.sender.stdin.flush()
        except (OSError, ValueError):
            pass

    def publish_ok(self, ok):
        self.ok_pub.publish(Header(stamp=self.n.get_clock().now().to_msg(), frame_id='ok' if ok else 'end'))

    def disarm(self):
        """Commands first; without effect for 0.4 s freeze autonav_mode, so that PX4's own signal check disarms."""
        t0, frozen = now(), False
        self.publish_ok(False)
        while self.w.armed and now() - t0 < 5.0:
            if not self.a.sim_no_disarm:
                v = VehicleCommand(command=VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0, param2=21196.0, target_system=self.sysid,
                                   target_component=1, source_system=1, source_component=1, from_external=True)
                v.timestamp = self.n.get_clock().now().nanoseconds // 1000
                self.vc.publish(v)
            if not frozen and now() - t0 > 0.4:
                print('⚠️  NOT DISARMED YET: KILL SWITCH', flush=True)
                os.kill(self.pid, signal.SIGSTOP)
                frozen = True
            self.spin(0.05)
        return "command; autonav_mode frozen as well" if frozen else "command"

    # ---- the run
    def preflight(self):
        pids = [int(p) for p in subprocess.run(['pgrep', '-x', 'autonav_mode'], capture_output=True, text=True).stdout.split()]
        if self.a.mode_pid:
            pids = [self.a.mode_pid]
        if len(pids) != 1:
            raise Bad(f'expected one autonav_mode, found {pids}')
        self.pid = pids[0]
        if not self.a.sim:
            self.live_checks()
        self.spin(3.0)
        if self.w.armed is not False:
            raise Bad('Terra is armed, or no status: disarm first')
        if self.n.count_publishers('/cmd_vel'):
            raise Bad('something else publishes /cmd_vel')
        self.still_ready()

    def live_checks(self):
        exe = os.path.realpath(f'/proc/{self.pid}/exe')
        if exe != os.path.realpath(os.path.expanduser('~/ros2_ws/install/autonav_mode/lib/autonav_mode/autonav_mode')) or '(deleted)' in os.readlink(f'/proc/{self.pid}/exe'):
            raise Bad(f'autonav_mode is not the installed one: {exe}')
        log = subprocess.run(['journalctl', f'_PID={self.pid}', '--no-pager', '-o', 'cat'], capture_output=True, text=True).stdout
        for need in ('motion permit REQUIRED', 'disarm guard ON', 'position wait ON', 'collision-stop ON', 'collision-stop LIDAR ON'):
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
                    if x and x.param_id == name:
                        got = struct.unpack('<i', struct.pack('<f', x.param_value))[0] if x.param_type == 6 else x.param_value
                if got is not None:
                    break
            if got != want:
                raise Bad(f'{name} is {got}, needs {want}')
        m.close()

    def still_ready(self):
        w = self.w
        s = w.stale(now())
        for bad, why in ((s, s), (self.foreign, self.foreign), (not self.pos_ok, 'position not good'), (self.kill, 'the kill switch is on'),
                         (not w.rc_ok, 'no transmitter'), (abs(self.stick) > 0.05, 'a stick is not centred'),
                         (w.wheel_speed() > 0.02, 'a wheel turns'), (now() - self.last.get('beat', -1e9) > 0.5, 'no "still alive" signal of autonav_mode'),
                         (w.wall is None or not MIN_WALL < w.wall < MAX_WALL, f'the wall ahead must be {MIN_WALL}-{MAX_WALL} m away, is {w.wall}'),
                         (w.near is None or w.near < MIN_WALL - 0.1, f'only {w.near} m free ahead')):
            if bad:
                raise Bad(why)

    def run(self):
        self.preflight()
        if self.a.check:
            return dict(ok=True, why=[], checked_only=True, wall=round(self.w.wall, 2), free=round(self.w.near, 2))
        # started now, not at the drive: a program start takes processor time from the sensors
        self.sender = subprocess.Popen([sys.executable, os.path.abspath(__file__), '--sender'], stdin=subprocess.PIPE, text=True, start_new_session=True)
        end = now() + 6.0
        while self.n.count_publishers('/cmd_vel') == 0 or self.n.count_subscribers('/stop_drive/watch') == 0:
            self.spin(0.05)
            if now() > end:
                raise Bad('the sender did not start')
        self.spin(2.0)
        self.still_ready()
        print(f'READY for "{self.a.case}": select AutoNav and arm. 5 s later Terra drives ahead.', flush=True)
        end, good = now() + self.a.wait, None
        while good is None or now() - good < 5.0:
            self.spin(0.05)
            if self.w.armed and self.w.nav == AUTONAV:
                self.still_ready()
                good = good or now()
            elif good or now() > end:
                raise Bad('disarmed again or nobody armed: nothing done')
        self.last.pop('permit', None)
        self.last.pop('cmd', None)
        self.w.begin(now())
        print('DRIVING', flush=True)
        done = False
        while True:
            self.publish_ok(True)
            self.spin(0.02)
            self.streams()
            t = now()
            why = self.w.check(t) or (self.foreign if self.w.tt is None else None)
            if why:
                raise Bad(why)
            first = min(self.events, key=self.events.get) if self.events else None
            if self.w.tt is None and first:
                # both streams of a frozen sender end together, whichever is noticed first
                if self.case.trigger not in self.events and not (first in ('permit_lost', 'cmd_lost') and t - self.events[first] < 0.5):
                    raise Bad(f'{first} came first: does not count')
                if self.case.trigger in self.events:
                    self.w.trigger(self.events[self.case.trigger])
                    print(f'STOP seen: {self.case.trigger}', flush=True)
            if self.w.tt is not None:
                if self.case.who == 'script' and ({'kill', 'left_autonav'} & set(self.events)) and self.a.case != 'program_frozen':
                    raise Bad('the operator stepped in: does not count')
                if t - self.w.tt > self.case.stop_s + REST_HOLD + 0.5:
                    break
            if self.case.who == 'script' and not done and self.w.rolling():
                done = True
                if self.a.case == 'sender_frozen':
                    os.kill(self.sender.pid, signal.SIGSTOP)
                elif self.a.case == 'program_frozen':
                    os.kill(self.pid, signal.SIGSTOP)
                    subprocess.Popen(['bash', '-c', f'sleep 12; kill -CONT {self.pid}'], start_new_session=True, stdin=subprocess.DEVNULL,
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)      # if this script dies
                else:
                    self.say({'revoke': 'revoke', 'permit_silent': 'permit', 'cmd_silent': 'cmd'}[self.a.case])
        return self.w.result(now())

    def finish(self, res):
        res['armed_after_stop'] = bool(self.w.armed)
        if self.w.armed:
            res['disarmed_by'] = self.disarm()
        res['disarmed'] = not self.w.armed
        self.publish_ok(False)
        if self.sender and self.w.armed is False:
            self.sender.kill()                    # a frozen sender is never woken
            self.sender.wait()
        if self.pid and self.w.armed is False:
            try:
                os.kill(self.pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
        res['events'] = {k: round(v - (self.w.tt or self.w.t0 or v), 2) for k, v in self.events.items()}
        if self.w.armed:
            res.update(ok=False, why=res.get('why', []) + ['STILL ARMED'])
            print('⛔ STILL ARMED: KILL SWITCH', flush=True)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('case', nargs='?', choices=list(CASES))
    p.add_argument('--sender', action='store_true')
    p.add_argument('--wait', type=float, default=90.0)
    p.add_argument('--out', default=None)
    p.add_argument('--check', action='store_true', help='only the checks before a drive; nothing is sent')
    p.add_argument('--sim', action='store_true')
    p.add_argument('--mode-pid', type=int, default=0)
    p.add_argument('--sim-no-disarm', action='store_true')
    a = p.parse_args()
    if a.sender:
        return sender()
    if not a.case:
        p.error('CASE missing')
    if a.sim != (os.environ.get('ROS_DOMAIN_ID', '0') != '0') or ((a.mode_pid or a.sim_no_disarm) and not a.sim):
        p.error('--sim belongs to a ROS domain of its own, and the --sim options only to --sim')
    out = a.out or os.path.expanduser(f'~/rover_data/stop_drive/{time.strftime("%Y%m%d_%H%M%S")}_{a.case}')
    os.makedirs(out, exist_ok=True)
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    d, res = Drive(a, out), dict(ok=False, why=['interrupted'])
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
    json.dump(res, open(f'{out}/result.json', 'w'), indent=1)
    print(('PASS ' if res['ok'] else 'DOES NOT COUNT ') + json.dumps(res), flush=True)
    return 0 if res['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())
