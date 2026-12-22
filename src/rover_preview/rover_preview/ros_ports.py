"""ROS implementation of the PreviewService ports (service.py docstring). Runs on Terra.

  alignment()  <- /preview/alignment            (projection_node, latched JSON, 1 Hz)
  base_map()   <- TF map -> base_link           (map->odom: projection_node on Terra;
                                                 odom->base_link: rover-odometry on Terra)
  set_mask()   -> /preview/exclusion_mask       (latched OccupancyGrid, -1/100 only) and
                  WAITS until /preview/global_costmap/costmap (ROZ-NAV2) shows the probe
                  cells as 100 in a costmap NEWER than the mask
  snapshot()   <- the latest costmap received AFTER the mask was applied
  plan()       -> action /preview/compute_path_to_pose on ROZ-NAV2, explicit planner_id,
                  use_start, hard DEADLINE (then cancel)
All calls spin the given node; nothing here publishes anything a vehicle could act on.
"""

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import core, mask

LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
ALIGNMENT_RX_MAX_S = 2.0      # == service.ALIGNMENT_MAX_AGE_S; projection heartbeat is 1 Hz
COSTMAP_MAX_AGE_S = 2.0       # costmap header stamp vs now (observation freshness)
MASK_HALF_M = 13.0            # costmap window is 24 m; mask covers it with margin
MASK_RES = 0.10               # == nav2_preview.yaml global_costmap resolution


def _reject_constant(name):
    raise ValueError(f'non-finite JSON constant {name}')


def _yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RosPorts:
    def __init__(self, node, plan_deadline_s=8.0, mask_timeout_s=8.0):
        self.n = node
        self.plan_deadline_s, self.mask_timeout_s = plan_deadline_s, mask_timeout_s
        self._align = None
        self._align_rx = None
        self._grid_msg = None
        self._grid_rx = None
        node.create_subscription(String, '/preview/alignment', self._on_align, LATCHED)
        node.create_subscription(OccupancyGrid, '/preview/global_costmap/costmap', self._on_grid, LATCHED)
        self.mask_pub = node.create_publisher(OccupancyGrid, '/preview/exclusion_mask', LATCHED)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, node, spin_thread=False)
        self.client = ActionClient(node, ComputePathToPose, '/preview/compute_path_to_pose')
        self.mask_applied_after = None
        self.mask_gen = None
        self.last_mask_marker = None
        self.last_snapshot_error = None
        self.last_pose_error = None

    # -- callbacks ------------------------------------------------------------------
    def _on_align(self, m):
        # Strict: NaN / Infinity in the JSON = a broken publisher, not a status.
        try:
            a = json.loads(m.data, parse_constant=_reject_constant)
        except ValueError:
            a = None
        self._align = a if isinstance(a, dict) else None
        self._align_rx = time.monotonic()

    def _on_grid(self, m):
        self._grid_msg, self._grid_rx = m, time.monotonic()

    def spin_for(self, s):
        t0 = time.monotonic()
        while time.monotonic() - t0 < s:
            rclpy.spin_once(self.n, timeout_sec=0.02)

    def spin_until(self, pred, timeout):
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            rclpy.spin_once(self.n, timeout_sec=0.02)
            if pred():
                return True
        return False

    def wait_ready(self, timeout=5.0):
        """Startup: spin until the latched alignment, the costmap and map->base_link have all
        ARRIVED (DDS discovery of a fresh process can exceed a fixed 1.5 s on a loaded Pi --
        e2e fixture 12-22: once no alignment status, once no base_link TF). Bounded; a missing
        input is then rejected by the service with its own detail. Returns True if all came."""
        return self.spin_until(lambda: self._align is not None and self._grid_msg is not None
                               and self.tf.can_transform('map', 'base_link', Time()), timeout)

    # -- ports ----------------------------------------------------------------------
    def now_utc(self):
        return time.time()

    def alignment(self):
        """Latest status, or None if it was not RECEIVED within the heartbeat limit (monotonic
        clock: immune to wall-clock steps; the service also checks the status's own stamp)."""
        self.spin_for(0.05)
        if self._align_rx is None or time.monotonic() - self._align_rx > ALIGNMENT_RX_MAX_S:
            return None
        return self._align

    def base_map(self):
        """Rover pose in map from a FRESH (< 1 s) TF, waiting up to 1 s for one. On failure
        self.last_pose_error says why (the e2e fixture once got a single 50 ms window)."""
        res = {}

        def fresh():
            try:
                tr = self.tf.lookup_transform('map', 'base_link', Time())
            except Exception as e:  # noqa: BLE001
                res['err'] = f'{type(e).__name__}: {e}'
                return False
            age = (self.n.get_clock().now() - Time.from_msg(tr.header.stamp)).nanoseconds * 1e-9
            if age > 1.0:
                res['err'] = f'map->base_link {age:.1f} s old'
                return False
            res['pose'] = (tr.transform.translation.x, tr.transform.translation.y, _yaw(tr.transform.rotation))
            return True
        self.spin_until(fresh, 1.0)
        self.last_pose_error = res.get('err') if 'pose' not in res else None
        return res.get('pose')

    def set_mask(self, boundary, exclusions, key):
        """Publish the mask for `key` = (request_id, epoch, session_id) and wait until the
        costmap has applied THIS generation (mask.py: GENERATION MARKER). -> generation ID,
        or None (not applied in time / no pose)."""
        pose = self.base_map()
        if pose is None:
            return None
        gen = mask.generation_id(*key, boundary, exclusions)
        ox, oy, w, h = mask.window_around(pose[0], pose[1], MASK_HALF_M, MASK_RES)
        data = mask.rasterize(boundary, exclusions, ox, oy, MASK_RES, w, h)
        before = core.Grid.from_msg(self._grid_msg) if self._grid_msg is not None else None

        def usable(i, j):
            # inside the costmap, and not where an OLDER mask's hole may show (mask.py)
            if before is None:
                return False
            x, y = ox + (i + 0.5) * MASK_RES, oy + (j + 0.5) * MASK_RES
            return before.value_at(x, y) is not None and not mask.looks_like_hole(before, x, y)
        data, holes = mask.add_marker(data, w, h, gen, usable)
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = MASK_RES, w, h
        m.info.origin.position.x, m.info.origin.position.y = ox, oy
        m.info.origin.orientation.w = 1.0
        m.data = data
        self.mask_gen = None
        t_pub = time.monotonic()
        self.mask_pub.publish(m)
        self.last_mask_marker = len(holes)
        seen = {'n': 0, 'rx': None}

        def applied():
            # 2026-12-22: probes of a few keep-out cells passed on the PREVIOUS mask. Now:
            # EVERY keep-out cell in view reads lethal, and this generation's holes do not.
            if self._grid_msg is None or self._grid_rx <= t_pub or self._grid_rx == seen['rx']:
                return False
            seen['rx'] = self._grid_rx
            ok = mask.applied(core.Grid.from_msg(self._grid_msg), ox, oy, MASK_RES, w, data, holes)
            seen['n'] = seen['n'] + 1 if ok else 0
            return seen['n'] >= 2                             # two consecutive costmaps agree
        ok = self.spin_until(applied, self.mask_timeout_s)
        self.n.get_logger().info(f'mask {gen}: marker {len(holes)} holes '
                                 f'({"marker evidence" if holes else "NO marker: keep-out check only"}; generation UNVERIFIED), '
                                 f'{"applied" if ok else "NOT applied"} after {time.monotonic() - t_pub:.1f} s')
        self.mask_applied_after = t_pub if ok else None
        self.mask_gen = gen if ok else None
        return self.mask_gen

    def snapshot(self, gen):
        """The latest costmap, only if it was received after generation `gen` was confirmed
        applied and its own stamp is fresh (observation freshness, separate from the mask)."""
        self.spin_for(0.05)
        if gen is None or gen != self.mask_gen or self._grid_msg is None or \
                self.mask_applied_after is None or self._grid_rx <= self.mask_applied_after:
            return None
        age = (self.n.get_clock().now() - Time.from_msg(self._grid_msg.header.stamp)).nanoseconds * 1e-9
        if not -COSTMAP_MAX_AGE_S <= age <= COSTMAP_MAX_AGE_S:
            self.last_snapshot_error = f'costmap stamp {age:+.1f} s old'
            return None
        self.last_snapshot_error = None
        return core.Grid.from_msg(self._grid_msg)

    def plan(self, planner_id, start, goal):
        if not self.client.wait_for_server(timeout_sec=2.0):
            return None, 'ACTION_REJECTED'
        g = ComputePathToPose.Goal()
        for ps, (x, y, a) in ((g.start, start), (g.goal, goal)):
            ps.header.frame_id = 'map'
            ps.header.stamp = self.n.get_clock().now().to_msg()
            ps.pose.position.x, ps.pose.position.y = float(x), float(y)
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
        g.planner_id, g.use_start = planner_id, True
        t0 = time.monotonic()
        fut = self.client.send_goal_async(g)
        if not self.spin_until(fut.done, self.plan_deadline_s) or not fut.result() or not fut.result().accepted:
            return None, 'ACTION_REJECTED'
        gh = fut.result()
        rf = gh.get_result_async()
        if not self.spin_until(rf.done, max(0.1, self.plan_deadline_s - (time.monotonic() - t0))):
            gh.cancel_goal_async()
            self.spin_for(0.2)
            return None, 'DEADLINE'
        r = rf.result().result
        if r.error_code != 0:
            return None, int(r.error_code)
        if r.path.header.frame_id not in ('map', ''):
            return None, 202
        return [(p.pose.position.x, p.pose.position.y, _yaw(p.pose.orientation)) for p in r.path.poses], 0
