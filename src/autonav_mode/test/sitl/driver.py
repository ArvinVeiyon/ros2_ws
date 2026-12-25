#!/usr/bin/env python3
"""The world around the simulated rover: /cmd_vel 0.30 m/s at 20 Hz. Arguments: rc=<throttle> = a transmitter, steering centred;
ev=<px4 bin dir>:<instance> = wheel odometry, the true speed (with it and no GPS position the rover is like Terra in the house).
SIGUSR1: transmitter off. SIGHUP: wheel odometry off. SIGUSR2: makes PX4 drop the AutoNav mode while its program lives on."""
import signal, subprocess, sys, threading, rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from px4_msgs.msg import ManualControlSetpoint, UnregisterExtComponent, VehicleOdometry
rclpy.init(); n = rclpy.create_node('sim_driver'); tx = next((float(a[3:]) for a in sys.argv if a.startswith('rc=')), None); rc = [tx is not None]; drop = [False]; vel = [None]
ev = next((a[3:] for a in sys.argv if a.startswith('ev=')), None)
off = [False]; signal.signal(signal.SIGHUP, lambda *_: off.__setitem__(0, True))
signal.signal(signal.SIGUSR1, lambda *_: rc.__setitem__(0, False)); signal.signal(signal.SIGUSR2, lambda *_: drop.__setitem__(0, True))
P = lambda t, k: n.create_publisher(t, k, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
c = n.create_publisher(Twist, '/cmd_vel', 1); m = P(ManualControlSetpoint, '/fmu/in/manual_control_input')
u = P(UnregisterExtComponent, '/fmu/in/unregister_ext_component'); o = P(VehicleOdometry, '/fmu/in/vehicle_visual_odometry')
def truth():
    b, i = ev.split(':')
    while True:
        s = subprocess.run([b + '/px4-listener', '--instance', i, 'vehicle_local_position_groundtruth', '-n', '1'], capture_output=True, text=True).stdout
        try: vel[0] = [float(next(l for l in s.splitlines() if l.strip().startswith(k + ':')).split(':')[1]) for k in ('vx', 'vy', 'vz')]
        except (StopIteration, ValueError): pass
        threading.Event().wait(0.03)
def tick():
    t = Twist(); t.linear.x = 0.30; c.publish(t)
    if rc[0]:
        s = ManualControlSetpoint(); s.valid = True; s.throttle = tx; s.data_source = ManualControlSetpoint.SOURCE_MAVLINK_0; m.publish(s)
    if vel[0] and not off[0]:
        nan = float('nan'); v = VehicleOdometry(); v.position = [nan] * 3; v.q = [nan] * 4; v.angular_velocity = [nan] * 3
        v.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED; v.velocity = vel[0]; v.velocity_variance = [0.01] * 3; o.publish(v)
    if drop[0]:
        drop[0] = False; x = UnregisterExtComponent(); x.name = [ord(ch) for ch in 'AutoNav'.ljust(25, '\0')]
        x.arming_check_id = 0; x.mode_id = 23; x.mode_executor_id = -1; u.publish(x)
if ev: threading.Thread(target=truth, daemon=True).start()
n.create_timer(0.05, tick); rclpy.spin(n)
