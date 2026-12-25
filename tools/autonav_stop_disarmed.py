#!/usr/bin/env python3
"""AutoNav stop test, part A: does the SOFTWARE stop? DISARMED from start to end, on the stand.

    tools/autonav_stop_disarmed.py [--rounds 3]        ~2 min; operator's go first

It switches to AutoNav while disarmed, asks for 0.10 m/s forward with a real motion permit, and measures how long the real
autonav_mode still puts out a speed (/fmu/in/rover_speed_setpoint) after:
  permit    the permit stops, /cmd_vel goes on            (nav manager dead, or an orphaned Nav2 goal)
  revoke    the permit is withdrawn                       (Stop)
  frozen    the program that sends both is frozen         (SIGSTOP)
  cmd_vel   /cmd_vel stops, the permit goes on            (Nav2 dead)
  position  the wheel speed bridge ends                   (position lost)
Each round counts only if the speed really came through before. Without rover_ekf_bridge PX4 has no position and autonav_mode
holds zero anyway, so this script runs its own bridge, only while disarmed: armed on the stand it is the limit cycle of
setup_manual C10. It says nothing about the wheels themselves.
Armed, a wheel turning, or no vehicle status: everything is withdrawn at once and it ends. It never arms.
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import EscStatus, RoverSpeedSetpoint, VehicleCommand, VehicleLocalPosition, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header

QOS = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
AUTONAV, ARMED, SPEED = 23, 2, 0.10
LIMIT = {'permit': 0.5, 'revoke': 0.3, 'frozen': 0.7, 'cmd_vel': 0.8}      # s: the timeouts in mode.hpp + 0.2
BRIDGE = os.environ.get('STOP_TEST_BRIDGE', 'exec ros2 run rover_ekf_bridge rover_ekf_bridge')


class Abort(Exception):
    pass


def sender():
    """The stand-in for Nav2 + nav manager, a process of its own so that it can be frozen. One word per line on stdin."""
    rclpy.init()
    n = Node('stop_test_sender')
    cmd, per = n.create_publisher(Twist, '/cmd_vel', 1), n.create_publisher(Header, '/nav_manager/motion_permit', 1)
    st = {'cmd': False, 'permit': False, 'id': 'none', 'end': False}

    def permit(what):
        per.publish(Header(stamp=n.get_clock().now().to_msg(), frame_id=what))

    def listen():
        for k, line in enumerate(sys.stdin):
            w = line.strip()
            if w == 'go':
                st.update(cmd=True, permit=True, id=f'stoptest-{os.getpid()}-{k}')
            if w in ('permit', 'revoke', 'stop'):
                st['permit'] = False
            if w in ('cmd_vel', 'stop'):
                st['cmd'] = False
            if w in ('revoke', 'stop'):
                permit('revoke')
            if w == 'stop':
                cmd.publish(Twist())
        st['end'] = True
    threading.Thread(target=listen, daemon=True).start()
    k = 0
    while not st['end']:
        if st['permit'] and k % 2 == 0:
            permit(st['id'])
        if st['cmd']:
            t = Twist()
            t.linear.x = SPEED
            cmd.publish(t)
        k += 1
        time.sleep(0.05)
    permit('revoke')
    cmd.publish(Twist())
    time.sleep(0.2)


class Test(Node):
    def __init__(self):
        super().__init__('autonav_stop_disarmed')
        self.arm = self.nav = self.pos = self.sp = None
        self.status_t, self.sp_t, self.rpm, self.last_move = -1e9, -1e9, 0, -1e9
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, QOS)
        self.create_subscription(EscStatus, '/fmu/out/esc_status', self.on_esc, QOS)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_pos, QOS)
        self.create_subscription(RoverSpeedSetpoint, '/fmu/in/rover_speed_setpoint', self.on_sp, QOS)
        self.vc = self.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', QOS)

    def on_status(self, m):
        self.arm, self.nav, self.status_t = m.arming_state, m.nav_state, time.monotonic()

    def on_esc(self, m):
        self.rpm = max(abs(e.esc_rpm) for e in m.esc[:max(1, m.esc_count)])

    def on_pos(self, m):
        self.pos = m.xy_valid and math.isfinite(m.eph) and m.eph <= 3.0

    def on_sp(self, m):
        self.sp, self.sp_t = m.speed_body_x, time.monotonic()
        if abs(self.sp) > 0.005:
            self.last_move = self.sp_t

    def mode(self, main, sub):
        v = VehicleCommand(command=VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=float(main), param3=float(sub),
                           target_system=1, source_system=1, target_component=1, source_component=1, from_external=True)
        v.timestamp = self.get_clock().now().nanoseconds // 1000
        self.vc.publish(v)

    def spin(self, seconds, until=None, guard=True):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if guard:
                if self.arm == ARMED:
                    raise Abort('Terra was ARMED')
                if self.rpm > 30:
                    raise Abort(f'a wheel turns ({self.rpm} rpm)')
                if time.monotonic() - self.status_t > 3.0:
                    raise Abort('no vehicle status for 3 s')
            if until and until():
                return True
        return until is None


def group(cmd):
    return subprocess.Popen(['bash', '-c', cmd], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)


def end_group(p):
    if p and p.poll() is None:
        for s, w in ((signal.SIGINT, 4), (signal.SIGKILL, 2)):
            try:
                os.killpg(p.pid, s)
                p.wait(w)
                return
            except subprocess.TimeoutExpired:
                pass
            except ProcessLookupError:
                return


def main():
    rounds = argparse.ArgumentParser()
    rounds.add_argument('--rounds', type=int, default=3)
    rounds = rounds.parse_args().rounds
    rclpy.init()
    n, bridge, send, res, why = Test(), None, None, {}, None

    def say(w):
        send.stdin.write(w + '\n')
        send.stdin.flush()

    def moving():
        return n.sp is not None and time.monotonic() - n.sp_t < 0.2 and abs(n.sp - SPEED) < 0.01
    try:
        if not n.spin(12, lambda: n.arm is not None, guard=False):
            raise Abort('no vehicle status')
        n.spin(1.0)
        if subprocess.run(['pgrep', '-f', 'lib/rover_ekf_bridge/'], stdout=subprocess.DEVNULL).returncode == 0:
            raise Abort('a rover_ekf_bridge runs already')
        if n.count_publishers('/cmd_vel'):
            raise Abort('something else publishes /cmd_vel')
        print('disarmed, wheels still; starting the bridge', flush=True)
        bridge = group(BRIDGE)
        if not n.spin(30, lambda: n.pos):
            raise Abort('no valid position within 30 s of the bridge start')
        send = subprocess.Popen([sys.executable, os.path.abspath(__file__), 'sender'], stdin=subprocess.PIPE, text=True,
                                start_new_session=True)
        for _ in range(5):
            n.mode(4, 11)
            if n.spin(1.0, lambda: n.nav == AUTONAV):
                break
        if n.nav != AUTONAV:
            raise Abort(f'AutoNav not taken (nav_state {n.nav})')
        print('AutoNav on, still disarmed', flush=True)
        n.spin(4.0)                                    # position wait releases after 3 s of good position
        for what in ['permit', 'revoke', 'frozen', 'cmd_vel'] * rounds + ['position']:
            say('go')
            if not n.spin(6.0, moving):
                raise Abort(f'{what}: 0.10 m/s did not come through (setpoint {n.sp}); see journalctl -u rover-autonav-mode')
            n.spin(0.7)
            t = time.monotonic()
            if what == 'position':
                end_group(bridge)
            elif what == 'frozen':
                os.kill(send.pid, signal.SIGSTOP)
            else:
                say(what)
            n.spin(12.0 if what == 'position' else 2.0, lambda: time.monotonic() - n.last_move > 0.6)
            took, held = n.last_move - t, time.monotonic() - n.last_move < 0.6
            n.spin(0.5)
            if what == 'frozen':
                os.kill(send.pid, signal.SIGCONT)
            say('stop')
            n.spin(0.4)
            good = not held and took <= LIMIT.get(what, 99)
            res.setdefault(what, []).append((round(max(0.0, took), 2), good))
            print(f'  {what:9} {"STOPPED after %.2f s" % max(0.0, took) if not held else "STILL PUTTING OUT A SPEED"}'
                  f'  {"ok" if good else "FAIL"}', flush=True)
    except Abort as e:
        why = str(e)
    except KeyboardInterrupt:
        why = 'interrupted'
    finally:
        if send:
            try:
                os.kill(send.pid, signal.SIGCONT)
                say('stop')
                send.stdin.close()
                send.wait(3)
            except (OSError, ValueError, subprocess.TimeoutExpired):
                send.kill()
        for _ in range(6):                             # back to Manual, whatever happened
            n.mode(1, 0)
            n.spin(0.5, lambda: n.nav == 0, guard=False)
            if n.nav == 0:
                break
        end_group(bridge)
    ok = why is None and all(g for r in res.values() for _, g in r)
    print('ABORTED: ' + why if why else 'PASSED' if ok else 'FAILED', '| mode now', n.nav, '(0 = Manual) | armed', n.arm == ARMED)
    return 0 if ok else 1


if __name__ == '__main__':
    if sys.argv[1:] == ['sender']:
        sender()
    else:
        sys.exit(main())
