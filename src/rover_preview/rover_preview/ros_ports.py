"""ROS implementation of the PreviewService ports (service.py docstring). Runs on Terra.

  alignment()  <- /preview/alignment            (projection_node, latched JSON, 1 Hz)
  base_map()   <- TF map -> base_link           (map->odom: projection_node on Terra;
                                                 odom->base_link: rover-odometry on Terra)
  set_mask()   -> /preview/exclusion_mask       (latched rover_preview_msgs/ExclusionMask:
                  OccupancyGrid -1/100 only + its generation) and WAITS until
                  /preview/certified_costmap (rover_preview_layers/CertifyLayer, ROZ-NAV2)
                  reports an update that WROTE that generation (and shows its keep-out)
  snapshot(gen) <- the latest CERTIFIED update that wrote generation gen (stamp fresh)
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
from rover_preview_msgs.msg import CertifiedCostmap, ExclusionMask
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from . import core, mask
from .certified import CertifiedTracker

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
        self._cert = CertifiedTracker()
        node.create_subscription(String, '/preview/alignment', self._on_align, LATCHED)
        # VOLATILE like the publisher: an old update must never be replayed to us.
        node.create_subscription(CertifiedCostmap, '/preview/certified_costmap', self._on_cert,
                                 QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                            durability=DurabilityPolicy.VOLATILE,
                                            history=HistoryPolicy.KEEP_LAST, depth=2))
        self.mask_pub = node.create_publisher(ExclusionMask, '/preview/exclusion_mask', LATCHED)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, node, spin_thread=False)
        self.client = ActionClient(node, ComputePathToPose, '/preview/compute_path_to_pose')
        self.mask_gen = None
        self.mask_key = None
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

    def _on_cert(self, m):
        self._cert.accept(m)          # drops replays (certified.py)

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
        return self.spin_until(lambda: self._align is not None and self._cert.latest is not None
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
        """Publish the mask for `key` = (request_id, epoch, session_id) and wait until a
        CERTIFIED costmap update reports that it wrote this generation (and every keep-out
        cell in view reads lethal in that same update). -> generation ID, or None."""
        pose = self.base_map()
        if pose is None:
            return None
        rid, epoch, session = key
        gen = mask.generation_id(rid, epoch, session, boundary, exclusions)
        ox, oy, w, h = mask.window_around(pose[0], pose[1], MASK_HALF_M, MASK_RES)
        data = mask.rasterize(boundary, exclusions, ox, oy, MASK_RES, w, h)
        m = ExclusionMask()
        m.header.frame_id = 'map'
        m.header.stamp = self.n.get_clock().now().to_msg()
        m.generation, m.request_id, m.session_id = gen, str(rid), str(session or '')
        m.epoch = int(epoch)
        m.grid.header = m.header
        m.grid.info.resolution, m.grid.info.width, m.grid.info.height = MASK_RES, w, h
        m.grid.info.origin.position.x, m.grid.info.origin.position.y = ox, oy
        m.grid.info.origin.orientation.w = 1.0
        m.grid.data = data
        self.mask_gen, self.mask_key = None, (str(rid), int(epoch), str(session or ''))
        t_pub = time.monotonic()
        self.mask_pub.publish(m)

        def applied():
            c = self._cert.latest
            return CertifiedTracker.is_ours(c, gen, self.mask_key) and \
                mask.applied(core.Grid.from_msg(c.grid), ox, oy, MASK_RES, w, data)
        ok = self.spin_until(applied, self.mask_timeout_s)
        c = self._cert.latest
        self.n.get_logger().info(
            f'mask {gen}: {"CERTIFIED applied" if ok else "NOT certified"} after '
            f'{time.monotonic() - t_pub:.1f} s'
            + (f' (costmap {c.instance} seq {c.seq})' if ok else
               f' (latest certified update: {c.generation or "no mask"!r})' if c else ' (no certified costmap)'))
        self.mask_gen = gen if ok else None
        return self.mask_gen

    def snapshot(self, gen):
        """The latest certified update, only if it wrote generation `gen` (identity checked
        on EVERY snapshot, Codex 12-23) and its own stamp is fresh."""
        self.spin_for(0.05)
        c = self._cert.latest
        if gen is None or gen != self.mask_gen or not CertifiedTracker.is_ours(c, gen, self.mask_key):
            self.last_snapshot_error = 'no certified update for this mask generation'
            return None
        age = (self.n.get_clock().now() - Time.from_msg(c.header.stamp)).nanoseconds * 1e-9
        if not -COSTMAP_MAX_AGE_S <= age <= COSTMAP_MAX_AGE_S:
            self.last_snapshot_error = f'certified costmap stamp {age:+.1f} s old'
            return None
        self.last_snapshot_error = None
        return core.Grid.from_msg(c.grid)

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
