#!/usr/bin/env python3
"""Count what RTAB-Map ACCEPTED, from its own /info (rtabmap_msgs/Info), not from the log or
from map->odom moving (indoor_mapping_slam §16-18: a moving map->odom with 0 accepted fixes
looks like success). One CSV row per processed frame; summary on exit.
Offline only (ROS_DOMAIN_ID=42 + LOCALHOST)."""
import csv
import json
import math
import os
import signal
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rtabmap_msgs.msg import Info
from tf2_msgs.msg import TFMessage


class Count(Node):
    def __init__(self, path):
        super().__init__('rtabmap_info_count')
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['stamp', 'ref_id', 'loop_closure_id', 'proximity_detection_id', 'stats'])
        self.n = self.loops = self.prox = 0
        self.create_subscription(Info, '/info', self.on_info, 50)
        # RTAB-Map's own localized pose: compared OFFLINE against ground truth (12-23: /info ids
        # alone were ambiguous -- loop and proximity ids were always identical).
        self.pf = open(path.replace('.csv', '_pose.csv'), 'w', newline='')
        self.pw = csv.writer(self.pf)
        self.pw.writerow(['stamp', 'x', 'y', 'yaw'])
        self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_pose, 50)
        # Wheel odometry (odom->base_link from the bag's /tf): lets tools/map_eval.py check every fix
        # against odometry -- the only ruler a relocalization bag (no ground truth) has.
        self.of = open(path.replace('.csv', '_odom.csv'), 'w', newline='')
        self.ow = csv.writer(self.of)
        self.ow.writerow(['stamp', 'x', 'y', 'yaw'])
        self.create_subscription(TFMessage, '/tf', self.on_tf, 200)

    def on_info(self, m):
        self.n += 1
        self.loops += m.loop_closure_id > 0
        self.prox += m.proximity_detection_id > 0
        st = {k: v for k, v in zip(m.stats_keys, m.stats_values)
              if k.startswith(('Loop/', 'Proximity/')) and v != 0}
        self.w.writerow([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.ref_id,
                         m.loop_closure_id, m.proximity_detection_id, json.dumps(st)])

    def on_pose(self, m):
        q = m.pose.pose.orientation
        self.pw.writerow([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x,
                          m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])

    def on_tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'odom' and t.child_frame_id == 'base_link':
                q, p = t.transform.rotation, t.transform.translation
                self.ow.writerow([t.header.stamp.sec + t.header.stamp.nanosec * 1e-9, p.x, p.y,
                                  math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))])

    def summary(self):
        self.f.close()
        self.pf.close()
        self.of.close()
        return (f'frames {self.n} | ACCEPTED loop closures {self.loops} | '
                f'accepted proximity closures {self.prox}')


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '42' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        sys.exit('REFUSED: offline only (ROS_DOMAIN_ID=42, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)')
    rclpy.init()
    n = Count(sys.argv[1])
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt))
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(n.summary(), flush=True)
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
