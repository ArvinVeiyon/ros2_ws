#!/usr/bin/env python3
"""What the simulator lacks of Terra: wheel sensors, lidar with a wall ahead, transmitter channels, wheel odometry; all from the true motion.
Argument: a folder; a file in it named like a fault switches that fault on: kill | kill_off | stick | second_beat (at the start) | wheel_dead | old_wheels | scan_dead | slip | person | rc_lost"""
import math, os, sys, time, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from px4_msgs.msg import ActionRequest, EscStatus, InputRc, ManualControlSetpoint, OffboardControlMode, VehicleLocalPosition, VehicleOdometry
from sensor_msgs.msg import LaserScan
WALL = 4.5
rclpy.init(); n = rclpy.create_node('stop_world'); g = dict(x=0., y=0., vx=0., vy=0., h=0.); s0 = {}; F = set()
P = lambda t, k: n.create_publisher(t, k, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
esc, rc, man, odo, scan = P(EscStatus, '/fmu/out/esc_status'), P(InputRc, '/fmu/out/input_rc'), P(ManualControlSetpoint, '/fmu/in/manual_control_input'), P(VehicleOdometry, '/fmu/in/vehicle_visual_odometry'), P(LaserScan, '/scan_lidar_raw')
us = lambda: time.time_ns() // 1000; act = P(ActionRequest, '/fmu/in/action_request'); T = open(sys.argv[1] + '/../truth.csv', 'w', buffering=1); seen = [0.0]; was = [False]; hist = []
if 'second_beat' in os.listdir(sys.argv[1]): beat2 = P(OffboardControlMode, '/fmu/in/offboard_control_mode')
def truth(m):
    seen[0] = time.monotonic(); g.update(x=m.x, y=m.y, vx=m.vx, vy=m.vy, h=m.heading); s0.setdefault('s', dict(g)); a0 = s0['s']
    T.write(f"{seen[0]:.3f},{(g['x'] - a0['x']) * math.cos(a0['h']) + (g['y'] - a0['y']) * math.sin(a0['h']):.4f},{fwd():.4f}\n")
n.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_groundtruth_v1', truth, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))   # only in the ~/sim copy's topic list
fwd = lambda: g['vx'] * math.cos(g['h']) + g['vy'] * math.sin(g['h'])
alive = lambda: bool(s0) and time.monotonic() - seen[0] < 0.2       # no truth, no sensors: never repeat an old value
def fast():
    if not alive(): return
    m = EscStatus(); m.timestamp = us() - (5000000 if 'old_wheels' in F else 0); m.esc_count = 4; m.esc_online_flags = 15
    v = fwd(); v = 0.0 if abs(v) < 0.012 else v
    for i in range(4):
        e = m.esc[i]; e.esc_address = 10 + i; e.timestamp = 5000000 if ('wheel_dead' in F and i == 2) else us(); e.esc_rpm = int(v * (0 if 'slip' in F else 1) / 0.0039)
    esc.publish(m)
    nan = float('nan'); o = VehicleOdometry(); o.position = [nan] * 3; o.q = [nan] * 4; o.angular_velocity = [nan] * 3
    o.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD; o.velocity = [fwd(), 0.0, 0.0]; o.velocity_variance = [0.01] * 3; odo.publish(o)
def slow():
    F.update(os.listdir(sys.argv[1]))
    ch = 'kill' in F and 'kill_off' not in F
    r = InputRc(); r.timestamp = us(); r.channel_count = 16; r.values = [1500] * 18; r.values[11] = 2000 if ch else 1000; r.rc_lost = 'rc_lost' in F; rc.publish(r)
    hist.append(ch); ch = hist[-3] if len(hist) > 2 else False      # PX4's own kill, 0.1 s after the channel: this rover stands 0.04 s after a kill,
    if ch != was[0]:                                                 # Terra does not, and Python reports the channel late
        was[0] = ch; k = ActionRequest(); k.timestamp = us(); k.action = ActionRequest.ACTION_KILL if ch else ActionRequest.ACTION_UNKILL; k.source = ActionRequest.SOURCE_RC_SWITCH; act.publish(k)
    if 'rc_lost' not in F:
        s = ManualControlSetpoint(); s.valid = True; s.roll = 0.3 if 'stick' in F else 0.0; s.data_source = ManualControlSetpoint.SOURCE_MAVLINK_0; man.publish(s)
def lidar():
    if not alive() or 'scan_dead' in F: return
    a0 = s0['s']; driven = (g['x'] - a0['x']) * math.cos(a0['h']) + (g['y'] - a0['y']) * math.sin(a0['h'])
    m = LaserScan(); m.header.stamp = n.get_clock().now().to_msg(); m.angle_max = 2 * math.pi; m.angle_increment = 2 * math.pi / 500; m.range_min, m.range_max = 0.02, 25.0; out = []
    for i in range(500):
        a = math.remainder(i * m.angle_increment - math.pi / 2, 2 * math.pi); r = (WALL - driven) / math.cos(a) if abs(a) < 1.2 else float('inf')
        if 'person' in F and 0.08 < a < 0.14: r = 0.6
        out.append(r)
    m.ranges = out; scan.publish(m)
n.create_timer(0.025, fast); n.create_timer(0.05, slow); n.create_timer(0.1, lidar); rclpy.spin(n)
