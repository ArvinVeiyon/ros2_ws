#!/usr/bin/env python3
"""Lidar self-filter -- drop the returns that land on the rover itself.  (2026-12-20, ROZ-NAV2)

The D500 sits on top of the Gemini at the front edge and sees the rover's TWO MAST PILLARS and the
GPS ANTENNA behind it (0.43-0.58 m, 3-4 cm wide, ~3 % of returns; permanent). Left in, they would
be a permanent obstacle right behind the rover in every costmap.

Not an angle crop: only points that fall INSIDE the rover footprint (+ margin) are blanked, so the
lidar still sees past the masts through the gaps. The footprint is the SAME polygon Nav2 uses
(nav2_forward_flat.yaml: x -0.385..+0.345, y +/-0.225) -- one definition of the rover's outline.

  in : /scan_lidar_raw  (ldlidar driver)       out: /scan_lidar  (same frame, blanked ranges = inf)
The lidar's mount pose in base_link comes in as parameters from d500_lidar.launch.py (same values
as the static TF it publishes), so the filter needs no TF lookup and starts instantly.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanSelfFilter(Node):
    def __init__(self):
        super().__init__('scan_self_filter')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.inp = p('input', '/scan_lidar_raw')
        self.out = p('output', '/scan_lidar')
        self.lx, self.ly, self.lyaw = p('lidar_x', 0.331), p('lidar_y', 0.0475), p('lidar_yaw', -1.5708)
        self.xmin, self.xmax = p('footprint_x_min', -0.385), p('footprint_x_max', 0.345)
        self.ymin, self.ymax = p('footprint_y_min', -0.225), p('footprint_y_max', 0.225)
        self.margin = p('margin', 0.03)
        # NO margin on the FRONT edge (2026-12-21, review finding 4): +3 cm there blanked the first
        # 30 mm past the bumper, so an obstacle the rover coasted up to read as EMPTY and released the
        # reflex's lidar block. Every measured self-return (masts, GPS) is BEHIND the lidar.
        self.margin_front = p('margin_front', 0.0)
        self.cache = None                      # per-beam mask, rebuilt if the scan geometry changes
        self.pub = self.create_publisher(LaserScan, self.out, qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.inp, self.cb, qos_profile_sensor_data)
        self.n = self.blanked = 0
        self.create_timer(60.0, self.report)
        # The driver only prints "time out" for ever when the USB drops (2026-12-26). This program ends instead: the launch
        # ends with it, systemd starts everything again and the port is opened anew. 0 = never.
        self.no_scan_s, self.last = p('exit_without_scan_s', 8.0), time.monotonic()
        self.create_timer(1.0, self.watch)
        self.get_logger().info(
            f'self-filter {self.inp} -> {self.out}: blank points inside footprint '
            f'x[{self.xmin:+.3f},{self.xmax:+.3f}] y[{self.ymin:+.3f},{self.ymax:+.3f}] + {self.margin:.2f} m '
            f'(front edge + {self.margin_front:.2f} m); '
            f'lidar at ({self.lx:.3f}, {self.ly:.4f}) yaw {math.degrees(self.lyaw):+.1f} deg')

    def watch(self):
        gone = time.monotonic() - self.last
        if self.no_scan_s > 0 and gone > self.no_scan_s:
            self.get_logger().error(f'no lidar data for {gone:.0f} s: ending, so that the lidar service starts again')
            raise SystemExit(1)

    def cb(self, m: LaserScan):
        self.last = time.monotonic()
        r = np.asarray(m.ranges, dtype=np.float32)
        key = (len(r), m.angle_min, m.angle_increment)
        if self.cache is None or self.cache[0] != key:
            a = m.angle_min + np.arange(len(r)) * m.angle_increment + self.lyaw
            self.cache = (key, np.cos(a), np.sin(a))
        _, c, s = self.cache
        x = self.lx + r * c
        y = self.ly + r * s
        g = self.margin
        inside = np.isfinite(r) & (x >= self.xmin - g) & (x <= self.xmax + self.margin_front) & (y >= self.ymin - g) & (y <= self.ymax + g)
        if inside.any():
            r = r.copy(); r[inside] = np.inf
        self.n += 1; self.blanked += int(inside.sum())
        m.ranges = r.tolist()
        if len(m.intensities) == len(r) and inside.any():
            it = np.asarray(m.intensities, dtype=np.float32); it[inside] = 0.0; m.intensities = it.tolist()
        self.pub.publish(m)

    def report(self):
        if self.n:
            self.get_logger().info(f'{self.n} scans in the last 60 s, {self.blanked / self.n:.1f} self-returns blanked per scan')
        else:
            self.get_logger().warn(f'NO scans on {self.inp} in the last 60 s')
        self.n = self.blanked = 0


def main():
    rclpy.init()
    node = ScanSelfFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
