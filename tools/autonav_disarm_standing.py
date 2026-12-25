#!/usr/bin/env python3
"""Disarm guard on the real rover, STANDING STILL ON THE FLOOR. The operator arms in AutoNav; this script never arms and never drives.
Waits for armed + AutoNav, wheels at rest for 5 s, then freezes the autonav_mode process: PX4 must disarm in ~1.1 s.
Any wheel motion or /cmd_vel while armed: disarm command at once. The process is ALWAYS woken up again, also if this script dies."""
import json, os, signal, subprocess, sys, time
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from px4_msgs.msg import EscStatus, OffboardControlMode, VehicleCommand, VehicleStatus
WAIT_S, REST_S, FREEZE_S, RPM = 60.0, 5.0, 4.0, 3
rclpy.init(); n = rclpy.create_node('disarm_standing_test'); Q = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
g = dict(st=None, st_t=0.0, rpm=None, rpm_t=0.0, cmd=0.0, beat=0.0, max_rpm=0, nav=[])
now = time.monotonic
def on_status(m):
    g['st'], g['st_t'] = m, now()
    k = (m.arming_state == 2, m.nav_state, m.latest_disarming_reason)
    if not g['nav'] or g['nav'][-1][1:] != k: g['nav'].append((now(), *k))
def on_esc(m):
    g['rpm'], g['rpm_t'] = [abs(e.esc_rpm) for e in m.esc[:4]], now()
def on_cmd(m):
    if m.linear.x or m.angular.z: g['cmd'] = now()
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', on_status, Q)
n.create_subscription(EscStatus, '/fmu/out/esc_status', on_esc, Q)
n.create_subscription(Twist, '/cmd_vel', on_cmd, Q)
n.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode', lambda m: g.__setitem__('beat', now()), Q)
pub = n.create_publisher(VehicleCommand, '/fmu/in/vehicle_command', Q)
spin = lambda s: rclpy.spin_once(n, timeout_sec=s)
armed = lambda: g['st'] is not None and g['st'].arming_state == 2
fresh = lambda: now() - g['st_t'] < 1.5 and now() - g['rpm_t'] < 0.5
moving = lambda: g['rpm'] and max(g['rpm']) > RPM
def disarm(why):
    print('SAFETY DISARM:', why, flush=True); end = now() + 3
    while armed() and now() < end:
        c = VehicleCommand(); c.command = VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM; c.source_system = c.source_component = 1; c.from_external = True
        pub.publish(c); spin(0.1)
    print('disarmed' if not armed() else 'STILL ARMED: KILL SWITCH', flush=True); sys.exit(2)
pid = [int(p) for p in subprocess.run(['pgrep', '-x', 'autonav_mode'], capture_output=True, text=True).stdout.split()]
if len(pid) != 1: sys.exit(f'expected one autonav_mode process, found {pid}')
pid = pid[0]; end = now() + 4
while now() < end: spin(0.05)
if not fresh(): sys.exit('no fresh status or wheel data')
print('READY: waiting for the operator to arm in AutoNav', flush=True)
end = now() + WAIT_S; rest = None
while True:
    spin(0.05)
    if armed():
        if g['st'].nav_state == 23:
            if moving(): disarm(f'wheels turn {g["rpm"]}')
            if g['cmd'] and now() - g['cmd'] < 1: disarm('a drive command appeared')
        ok = g['st'].nav_state == 23 and fresh()
        rest = (rest or now()) if ok else None
        if rest and now() - rest >= REST_S: break
    else:
        rest = None
        if now() > end: sys.exit('nobody armed within the time; nothing done')
wake = subprocess.Popen(['bash', '-c', f'sleep {FREEZE_S + 3}; kill -CONT {pid}'], start_new_session=True)
t0 = now(); os.kill(pid, signal.SIGSTOP); print('FROZEN', flush=True); mx = 0; td = None; last_beat = None
try:
    while now() - t0 < FREEZE_S:
        spin(0.01); mx = max([mx] + (g['rpm'] or []))
        last_beat = g['beat']
        if td is None and not armed(): td = now()
        if td is None and moving(): disarm(f'wheels turn {g["rpm"]}')
finally:
    os.kill(pid, signal.SIGCONT)
ok = td is not None
if not ok: disarm('NOT disarmed by PX4 within 4 s = TEST FAILED')
end = now() + 6
while now() < end: spin(0.05); mx = max([mx] + (g['rpm'] or []))
print(json.dumps(dict(result='PASS' if td - t0 < 1.6 and mx <= RPM and not armed() else 'FAIL', freeze_to_disarm_s=round(td - t0, 2), last_beat_to_disarm_s=round(td - last_beat, 2),
    max_rpm=mx, stays_disarmed=not armed(), timeline=[(round(t - t0, 2), a, s, r) for t, a, s, r in g['nav']])), flush=True)
