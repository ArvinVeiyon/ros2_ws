#!/usr/bin/env python3
"""OFFLINE ONLY (domain 42): publish a fake /fmu/out/vehicle_status_v1 at 10 Hz. State from a file:
'<nav_state> <arming_state>' e.g. '23 2' = AutoNav armed, '4 2' = Hold armed, '23 1' = disarmed.
Also a fake RTAB-Map /info at 2 Hz with an accepted match; <file>.fix overrides: 'none' = frames without a
match, 'off' = no /info, 'restart' = no match and ref_id back to 1."""
import os, sys, rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleStatus, VehicleLocalPosition
from rtabmap_msgs.msg import Info
assert os.environ.get('ROS_DOMAIN_ID') == '42' and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'
f = sys.argv[1]
rclpy.init(); n = rclpy.create_node('fake_px4')
pv = n.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', qos_profile_sensor_data)
pl = n.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', qos_profile_sensor_data)
def tick():
    try: ns, ar, *rest = open(f).read().split()
    except (OSError, ValueError): return
    if ns == 'off': return
    pv.publish(VehicleStatus(nav_state=int(ns), arming_state=int(ar)))
    pl.publish(VehicleLocalPosition(eph=float(rest[0]) if rest else 0.8))
pi = n.create_publisher(Info, '/info', 10); ref = [1000]
def info():
    try: mode = open(f + '.fix').read().strip()
    except OSError: mode = ''
    if mode == 'off': return
    ref[0] = 1 if mode == 'restart' else ref[0] + 1
    m = Info(ref_id=ref[0], loop_closure_id=0 if mode in ('none', 'restart') else 7)
    m.header.stamp = n.get_clock().now().to_msg(); pi.publish(m)
n.create_timer(0.5, info); n.create_timer(0.1, tick); rclpy.spin(n)
