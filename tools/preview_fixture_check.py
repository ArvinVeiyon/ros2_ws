#!/usr/bin/env python3
"""Offline fixture check for the MOTION-FREE preview planner (nav2_preview.yaml).

Safety class: read-only / host. Moves nothing. Run it ISOLATED:

    export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    ros2 launch <ros2_ws>/src/rover_nav2/launch/nav2_preview.launch.py \
        params_file:=<ros2_ws>/src/rover_nav2/config/nav2_preview.yaml fixture_map_tf:=true &
    python3 tools/preview_fixture_check.py

What it fakes: rover at the odom origin facing +x, a 360 lidar that sees a wall
at x = 3 m (|y| <= 1 m) and open ground out to 5.9 m everywhere else. Nothing
beyond ~6 m is ever observed, so it must stay UNKNOWN.

What it checks (contract section 4 items 2, 3, 5, 7 -- terrain and GPS faults
need nodes that do not exist yet):
  A  goal behind the wall (lidar shadow)          -> route around the wall, tail PROVISIONAL
  A2 goal beside the wall, fully observed         -> LIDAR_OBSERVED (zero unknown cells;
                                                     NOT terrain-verified -- no terrain layer)
  B  goal at 10 m, beyond anything seen          -> route exists, tail PROVISIONAL
  C  goal inside the wall                         -> REJECTED as GOAL_OCCUPIED (206), not
                                                     any failure (207 = TIMEOUT is a FAIL)
  D  goal 2 m to the left                         -> no pivot: min radius >= 0.30 m
  Z  nobody publishes /cmd_vel                    -> zero publishers
"""

import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

WALL_X, WALL_HALF = 3.0, 1.0
FREE_RANGE = 5.9            # > obstacle_max_range 5.0 => never marked; < raytrace 6.0 => cleared
MIN_RADIUS = 0.30


def tf(parent, child, x=0.0, z=0.0):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.z = x, z
    t.transform.rotation.w = 1.0
    return t


class Fixture(Node):
    def __init__(self):
        super().__init__('preview_fixture_check')
        self.static = StaticTransformBroadcaster(self)
        self.static.sendTransform([
            tf('odom', 'base_link'),
            tf('base_link', 'lidar_link', z=0.37),
            tf('base_link', 'camera_link', x=0.30, z=0.30),
        ])
        self.scan_pub = self.create_publisher(LaserScan, '/scan_lidar', 10)
        self.create_timer(0.1, self.publish_scan)
        self.grid = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/preview/global_costmap/costmap',
                                 self.on_grid, qos)
        self.client = ActionClient(self, ComputePathToPose, '/preview/compute_path_to_pose')

    def publish_scan(self):
        n = 720
        s = LaserScan()
        s.header.frame_id = 'lidar_link'
        s.header.stamp = self.get_clock().now().to_msg()
        s.angle_min, s.angle_increment = -math.pi, 2 * math.pi / n
        s.angle_max = s.angle_min + (n - 1) * s.angle_increment
        s.range_min, s.range_max = 0.05, 12.0
        ranges = []
        for i in range(n):
            a = s.angle_min + i * s.angle_increment
            r = FREE_RANGE
            if math.cos(a) > 1e-6:
                d = WALL_X / math.cos(a)
                if abs(d * math.sin(a)) <= WALL_HALF and d < r:
                    r = d
            ranges.append(r)
        s.ranges = ranges
        self.scan_pub.publish(s)

    def on_grid(self, msg):
        self.grid = msg

    def cell(self, x, y):
        g = self.grid
        i = int((x - g.info.origin.position.x) / g.info.resolution)
        j = int((y - g.info.origin.position.y) / g.info.resolution)
        if not (0 <= i < g.info.width and 0 <= j < g.info.height):
            return None
        return g.data[j * g.info.width + i]

    def plan(self, x, y, yaw=None):
        goal = ComputePathToPose.Goal()
        goal.goal = PoseStamped()
        goal.goal.header.frame_id = 'map'
        goal.goal.pose.position.x, goal.goal.pose.position.y = x, y
        yaw = math.atan2(y, x) if yaw is None else yaw   # QGC gives no heading: face the goal
        goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        goal.use_start = False
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return None, 'goal not accepted'
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=15)
        res = rf.result()
        if res is None:
            return None, 'timeout'
        poses = res.result.path.poses
        if not poses:
            return None, res.result.error_code
        return [(p.pose.position.x, p.pose.position.y) for p in poses], 'ok'

    def classify(self, pts):
        unknown = lethal = 0
        for x, y in pts:
            c = self.cell(x, y)
            if c is None or c < 0:
                unknown += 1
            elif c >= 99:
                lethal += 1
        return unknown, lethal

    @staticmethod
    def min_radius(pts, window=0.20):
        # heading change over ~window of arc length, endpoints included
        best = math.inf
        acc = [0.0]
        for a, b in zip(pts, pts[1:]):
            acc.append(acc[-1] + math.dist(a, b))
        j = 0
        for i in range(len(pts) - 2):
            while j < len(pts) - 1 and acc[j] - acc[i] < window:
                j += 1
            if acc[j] - acc[i] < window * 0.5:
                break
            h0 = math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0])
            h1 = math.atan2(pts[j][1] - pts[j - 1][1], pts[j][0] - pts[j - 1][0])
            dh = abs((h1 - h0 + math.pi) % (2 * math.pi) - math.pi)
            if dh > 1e-3:
                best = min(best, (acc[j] - acc[i]) / dh)
        return best


def main():
    rclpy.init()
    n = Fixture()
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    print('waiting for planner + a costmap that has seen the fixture (<= 40 s) ...', flush=True)
    t0 = time.time()
    while time.time() - t0 < 40:
        rclpy.spin_once(n, timeout_sec=0.2)
        if n.grid is not None and n.client.server_is_ready() and n.cell(WALL_X + 0.02, 0.0) == 100:
            break
    if n.grid is None or not n.client.server_is_ready() or n.cell(WALL_X + 0.02, 0.0) != 100:
        print('FAIL  setup: no costmap, no planner, or the fixture wall never appeared'); return 2
    print(f'setup: grid {n.grid.info.width}x{n.grid.info.height} @ {n.grid.info.resolution} m, '
          f'wall cell = {n.cell(WALL_X + 0.02, 0.0)}, (2,0) = {n.cell(2.0, 0.0)}, '
          f'(9,0) = {n.cell(9.0, 0.0)}', flush=True)

    # Behind the wall is the lidar's SHADOW (|y| < x/3 past x = 3): never observed,
    # so the route must go round the wall AND its tail must come back PROVISIONAL.
    pts, why = n.plan(4.5, 0.0)
    if pts:
        u, l = n.classify(pts)
        maxy = max(abs(y) for _, y in pts)
        check('A behind wall', u > 0 and l == 0 and maxy > WALL_HALF,
              f'{len(pts)} poses, unknown {u} (shadow => PROVISIONAL), lethal {l}, '
              f'max|y| {maxy:.2f} m, min radius {n.min_radius(pts):.2f} m')
    else:
        check('A behind wall', False, why)

    # Beside the wall, every cell observed free => VERIFIED end to end.
    pts, why = n.plan(4.0, 2.2)
    if pts:
        u, l = n.classify(pts)
        check('A2 seen goal', u == 0 and l == 0,
              f'{len(pts)} poses, unknown {u}, lethal {l} (=> LIDAR_OBSERVED, terrain not assessed)')
    else:
        check('A2 seen goal', False, why)

    pts, why = n.plan(10.0, 4.0)
    if pts:
        u, l = n.classify(pts)
        check('B beyond seen', u > 0 and l == 0,
              f'{len(pts)} poses, unknown {u} (=> PROVISIONAL tail), lethal {l}')
    else:
        check('B beyond seen', False, why)

    # Nav2 1.3.12 Smac does NOT pre-check the goal cell: it searches until the
    # iteration/time budget and returns TIMEOUT (207). The preview service must
    # reject an occupied goal BEFORE planning; until it exists this stays a FAIL.
    pts, why = n.plan(WALL_X + 0.02, 0.0)
    check('C goal in wall', pts is None and why == ComputePathToPose.Result.GOAL_OCCUPIED,
          f'error_code {why} (want {ComputePathToPose.Result.GOAL_OCCUPIED} GOAL_OCCUPIED)'
          if pts is None else f'got a {len(pts)}-pose path')

    pts, why = n.plan(0.0, 2.0)
    if pts:
        r = n.min_radius(pts)
        check('D lateral goal', r >= MIN_RADIUS,
              f'{len(pts)} poses, min radius {r:.2f} m (guard {MIN_RADIUS})')
    else:
        check('D lateral goal', False, why)

    pubs = n.get_publishers_info_by_topic('/cmd_vel')
    check('Z no /cmd_vel', len(pubs) == 0, f'{len(pubs)} publishers')

    print(f'{sum(results)}/{len(results)} passed', flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
