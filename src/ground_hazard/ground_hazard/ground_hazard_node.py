#!/usr/bin/env python3
"""ROS side of core.py: the Gemini's depth points in, hazards of the ground out (what counts as a hazard: core.py).

  /ground_hazard_grid          OccupancyGrid in odom: 100 hazard, 60 rough, 0 seen and fine, -1 never seen. For people and G-Control.
  /ground_hazard_mask          the same place, only 100 or -1: for the planner's KeepoutFilter. It writes every other value over the costmap, also a
                               "free" over never-mapped space, so nothing but hazards may be in here.
  /ground_hazard_filter_info   tells the KeepoutFilter about the mask
The memory is only as good as /odom: fine over a few metres. A jump of odom (restart) empties it."""
import json
import math
from dataclasses import fields

import numpy as np
import rclpy
import tf2_ros
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import String

from .core import LETHAL, UNKNOWN, Config, HazardMap


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class GroundHazard(Node):
    JUMP_M, JUMP_RAD = 0.5, 0.8                  # between two pictures, far more than the rover can do

    def __init__(self):
        super().__init__('ground_hazard')
        p = lambda n, v: self.declare_parameter(n, v).value      # noqa: E731
        self.base, self.odom = p('base_frame', 'base_link'), p('odom_frame', 'odom')
        d = Config()
        self.cfg = Config(**{f.name: (tuple(p(f.name, list(getattr(d, f.name)))) if isinstance(getattr(d, f.name), tuple) else p(f.name, getattr(d, f.name)))
                             for f in fields(Config) if f.name != 'cam'})
        self.map, self.cam, self.latest, self.pose = None, None, None, None
        self.count = dict(pictures=0, no_floor=0, no_position=0, jumps=0, worst_ms=0.0)
        self.buf = tf2_ros.Buffer()
        self.tf = tf2_ros.TransformListener(self.buf, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub, self.mask_pub = self.create_publisher(OccupancyGrid, '/ground_hazard_grid', latched), self.create_publisher(OccupancyGrid, '/ground_hazard_mask', latched)
        self.info_pub, self.state_pub = self.create_publisher(CostmapFilterInfo, '/ground_hazard_filter_info', latched), self.create_publisher(String, '/ground_hazard_state', 1)
        i = CostmapFilterInfo(type=0, filter_mask_topic='/ground_hazard_mask', base=0.0, multiplier=1.0)
        i.header.frame_id = 'map'
        self.info_pub.publish(i)
        self.create_subscription(PointCloud2, p('cloud_topic', '/camera/depth/points'), lambda m: setattr(self, 'latest', m), qos_profile_sensor_data)
        self.create_timer(1.0 / p('rate_hz', 5.0), self.tick)
        self.every, self.n = max(1, round(p('rate_hz_out_every', 2.0))), 0
        self.create_timer(1.0, self.state)
        c = self.cfg
        self.get_logger().info(f'step > {c.step_height} m, hole > {c.hole_depth} m, slope > {c.slope_deg} deg, anything lower than {c.overhead_height} m')

    def look(self, target, source, stamp):
        """At that moment, not the newest: 0.2 s of turning would put a hazard in the wrong place."""
        try:
            return self.buf.lookup_transform(target, source, stamp, timeout=Duration(seconds=0.05)).transform
        except tf2_ros.TransformException:
            return None

    def tick(self):
        m, self.latest = self.latest, None
        if m is None:
            return
        t0 = self.get_clock().now()
        if self.cam is None:
            t = self.look(self.base, m.header.frame_id, Time())
            if t is None:
                return
            self.cam = rot(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])
            self.cfg.cam = tuple(self.cam[1])
            self.map = HazardMap(self.cfg)
        t = self.look(self.odom, self.base, Time.from_msg(m.header.stamp))
        if t is None:
            self.count['no_position'] += 1
            return
        q = t.rotation
        pose = t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.pose and (math.dist(pose[:2], self.pose[:2]) > self.JUMP_M or abs(math.remainder(pose[2] - self.pose[2], math.tau)) > self.JUMP_RAD):
            self.map = HazardMap(self.cfg)
            self.count['jumps'] += 1
        self.pose = pose
        p = pc2.read_points_numpy(m, field_names=('x', 'y', 'z'))
        p = p[np.isfinite(p).all(1)].astype(np.float64)
        self.map.update(p @ self.cam[0].T + self.cam[1], pose)
        self.count['pictures'] += 1
        self.count['no_floor'] += not self.map.floor_ok
        self.n += 1
        if self.n % self.every == 0:
            self.publish(m.header.stamp)
        self.count['worst_ms'] = max(self.count['worst_ms'], (self.get_clock().now() - t0).nanoseconds * 1e-6)

    def publish(self, stamp):
        d = self.map.grid()
        for pub, a in ((self.grid_pub, d), (self.mask_pub, np.where(d == LETHAL, d, UNKNOWN).astype(np.int8))):
            g = OccupancyGrid()
            g.header.stamp, g.header.frame_id = stamp, self.odom
            g.info.resolution, g.info.width, g.info.height = float(self.cfg.cell), self.map.n, self.map.n
            g.info.origin.position.x, g.info.origin.position.y, g.info.origin.orientation.w = float(self.map.origin[0]), float(self.map.origin[1]), 1.0
            g.data.frombytes(a.tobytes())
            pub.publish(g)

    def state(self):
        """Once a second: does it work, and what did it find. Counters since the last line."""
        s = {'ok': self.count['pictures'] >= 3 and self.count['no_floor'] < self.count['pictures'], **self.count}
        if self.map:
            s.update(hazard_cells=int(self.map.lethal.sum()), rough_cells=int(self.map.rough.sum()), missing_cells=int(self.map.missing.sum()))
        self.state_pub.publish(String(data=json.dumps({k: round(v, 1) if isinstance(v, float) else v for k, v in s.items()})))
        self.count = {k: type(v)(0) for k, v in self.count.items()}


def main():
    rclpy.init()
    n = GroundHazard()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
