#!/usr/bin/env python3
"""OFFLINE ONLY (domain 42): publish a fake /fmu/out/vehicle_status_v1 at 10 Hz. State from a file:
'<nav_state> <arming_state>' e.g. '23 2' = AutoNav armed, '4 2' = Hold armed, '23 1' = disarmed."""
import os, sys, rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import VehicleStatus, VehicleLocalPosition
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
n.create_timer(0.1, tick); rclpy.spin(n)
