#!/usr/bin/env python3
"""OFFLINE ONLY (domain 42): fake PX4 + RTAB-Map + autonav_mode around rover_nav_manager.

State comes from files, read every tick:
  <file>      '<nav_state> <arming_state> [eph]' e.g. '23 2' = AutoNav armed, '4 2' = Hold armed, '23 1' =
              disarmed, 'off' = PX4 silent
  <file>.fix  absent = every frame has an accepted match · 'none' = frames without a match · 'off' = RTAB-Map
              silent · 'restart' = no match and ref_id back to 1
safety_test.py drives the same FakeRover directly. TF is DYNAMIC (map->odom, odom->base_link), as on the rover."""
import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from px4_msgs.msg import EstimatorStatusFlags, VehicleLocalPosition, VehicleStatus
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import Info
from std_msgs.msg import Header, String
from tf2_ros import TransformBroadcaster

assert os.environ.get('ROS_DOMAIN_ID') in ('42', '43') and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'


class FakeRover:
    def __init__(self, map_name='house_map_v4', start=(-0.34, -0.56)):
        self.nav, self.arm, self.eph, self.vel = 4, 1, 0.8, True
        self.px4_on = self.info_on = self.pose_on = self.match = True
        self.odom = [start[0], start[1], 0.0]       # odom->base_link
        self.corr = [0.0, 0.0]                      # map->odom as TF publishes it
        self.pose_corr = None                       # map->odom behind /localization_pose (None = same as TF)
        self.ref = 1000
        self.n = rclpy.create_node('fake_px4')
        self.map_name = map_name
        self.new_autonav()
        self.new_rtabmap(map_name)
        self.vs = self.n.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', qos_profile_sensor_data)
        self.lp = self.n.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                          qos_profile_sensor_data)
        self.ef, self.gps = self.n.create_publisher(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', qos_profile_sensor_data), True
        self.fused = False               # gps: as outdoors, so that the older tests need no position bridge. fused: EKF2 uses the wheels
        self.tf = TransformBroadcaster(self.n)
        self.n.create_timer(0.1, self.px4)
        self.n.create_timer(0.05, self.frames)
        self.n.create_timer(0.5, self.rtab)

    def new_autonav(self, required=True):
        self.autonav = rclpy.create_node('autonav_mode')
        self.autonav.declare_parameter('motion_permit.required', required)
        self.autonav.declare_parameter('motion_permit.max_speed', 0.15)
        self.autonav.declare_parameter('position_wait.enabled', True)
        self.autonav.declare_parameter('disarm_guard.enabled', True)
        if required:                                 # like the real one
            self.autonav.create_subscription(Header, '/nav_manager/motion_permit', lambda _: None, 10)

    def new_rtabmap(self, map_name):
        self.rt = rclpy.create_node('rtabmap')
        self.rt.declare_parameter('database_path', f'/maps/{map_name}.db')
        self.pi = self.rt.create_publisher(Info, '/info', 10)
        self.pp = self.rt.create_publisher(PoseWithCovarianceStamped, '/localization_pose', 10)

    def indoors(self):
        """No GPS: rover_ekf_bridge as gate.hpp does it. PX4 uses the wheels only while it sends."""
        self.gps, self.req, self.word = False, 'off:', ''
        self.n.create_subscription(Header, '/nav_manager/bridge_request', lambda m: setattr(self, 'req', m.frame_id), 10)
        bp = self.n.create_publisher(String, '/rover_ekf_bridge/state', 1)

        def step():
            what, i = self.req.split(':')
            if self.arm != 2:
                self.word = i if what == 'on' else ''
            self.fused = bool(self.word)
            bp.publish(String(data=json.dumps({'id': self.word, 'sending': self.fused, 'reason': '' if self.fused else 'not_asked'})))
        self.n.create_timer(0.2, step)

    odom_on = True                       # False = the wheels' TF stops

    def nodes(self):
        return [self.n, self.autonav, self.rt]

    def px4(self):
        if self.px4_on:
            self.vs.publish(VehicleStatus(nav_state=self.nav, arming_state=self.arm))
            self.lp.publish(VehicleLocalPosition(eph=float(self.eph), xy_valid=self.vel, v_xy_valid=self.vel))
            self.ef.publish(EstimatorStatusFlags(cs_gnss_pos=self.gps, cs_gnss_vel=self.gps, cs_ev_vel=self.fused))

    def frames(self):
        now, out = self.n.get_clock().now().to_msg(), []
        for parent, child, x, y in (('map', 'odom', *self.corr), ('odom', 'base_link', *self.odom[:2])):
            if child == 'base_link' and not self.odom_on:
                continue
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
            t.transform.translation.x, t.transform.translation.y, t.transform.rotation.w = x, y, 1.0
            out.append(t)
        self.tf.sendTransform(out)

    def rtab(self):
        self.ref += 1
        now = self.n.get_clock().now().to_msg()
        if self.info_on:
            m = Info(ref_id=self.ref, loop_closure_id=7 if self.match else 0)
            m.header.stamp = now
            self.pi.publish(m)
        if self.pose_on:
            c = self.pose_corr or self.corr
            p = PoseWithCovarianceStamped()
            p.header.stamp, p.header.frame_id = now, 'map'
            p.pose.pose.position.x, p.pose.pose.position.y = self.odom[0] + c[0], self.odom[1] + c[1]
            p.pose.pose.orientation.w = 1.0
            self.pp.publish(p)


def main():
    f = sys.argv[1]
    rclpy.init()
    r = FakeRover(os.environ.get('FAKE_MAP', 'house_map_v4'), tuple(float(v) for v in os.environ.get('FAKE_START', '-0.34,-0.56').split(',')))

    def read():
        try:
            ns, *rest = open(f).read().split()
            r.px4_on = ns != 'off'
            if r.px4_on:
                r.nav, r.arm, r.eph = int(ns), int(rest[0]), float(rest[1]) if len(rest) > 1 else 0.8
        except (OSError, ValueError):
            pass
        try:
            mode = open(f + '.fix').read().strip()
        except OSError:
            mode = ''
        r.info_on = r.pose_on = mode != 'off'
        r.match = mode == ''
        if mode == 'restart':
            r.ref = 0
    r.n.create_timer(0.1, read)
    if os.environ.get('FAKE_INDOOR') == '1':
        r.indoors()
    ex = SingleThreadedExecutor()
    for n in r.nodes():
        ex.add_node(n)
    ex.spin()


if __name__ == '__main__':
    main()
