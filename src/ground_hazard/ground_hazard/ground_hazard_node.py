#!/usr/bin/env python3
"""Ground hazards from the Gemini depth cloud, remembered in the odom frame.

What it adds to the existing stack: the costmap today marks only what stands
0.12-0.45 m above the floor (see nav2_forward_flat.yaml), so a low step, a kerb,
a hole or a slope is invisible to the planner. This node looks at the floor
itself and publishes an OccupancyGrid (odom frame) for a Nav2 StaticLayer:

    100  step   a point higher than step_height above the floor (and below
                overhead_height, above which the rover drives underneath)
    100  hole   a point lower than hole_depth below the floor
    100  slope  a 0.20 m patch tilted more than slope_deg from the rover's plane
     60  rough  height spread in a cell above rough_std (a cost, not a block)
      0  seen and fine
     -1  never seen

WHY IT REMEMBERS (operator, 2026-12-12). The camera sits 0.345 m behind the
front edge and the rover's own front plate blocks every ray below ~-12 deg, so
the floor is first seen ~0.85 m past the front edge and reliably from ~1.3 m
(measured in the corridor, 12-12; the blind zone is ACCEPTED, the mount stays).
A hazard is therefore always marked while it is still ahead, and the grid keeps
it after it leaves the view. Cells are only changed by a fresh observation, so
reverse and rotate-in-place see what was seen on the way in. The memory is only
as good as /odom: fine over a few metres, not a site map.

Hysteresis: a cell needs hits_to_mark consecutive-ish hazard frames to be
marked and must be seen fine again until its evidence returns to 0 to be
cleared, so one noisy depth frame neither creates nor erases a hazard. Cells
under the footprint are cleared -- the rover is standing on them.

Limits (v0.1): slope is relative to the plane the rover stands on, not to
gravity; "no floor returned where floor should be" (the shadow of a drop) is
not used yet -- dark or shiny floors return nothing too.
"""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from nav_msgs.msg import OccupancyGrid
import tf2_ros
from scipy.spatial.transform import Rotation

LETHAL, ROUGH_DEFAULT, FREE, UNKNOWN = 100, 60, 0, -1


class GroundHazard(Node):
    def __init__(self):
        super().__init__('ground_hazard')
        p = self.declare_parameter
        self.cloud_topic = p('cloud_topic', '/camera/depth/points').value
        self.base_frame = p('base_frame', 'base_link').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.rate_hz = p('rate_hz', 5.0).value
        self.cell = p('cell', 0.05).value
        self.grid_size = p('grid_size', 10.0).value
        self.recentre_dist = p('recentre_dist', 2.0).value
        self.x_min = p('x_min', 0.45).value            # rover body ends ~0.40
        self.x_max = p('x_max', 2.2).value             # depth noise grows past this
        self.y_max = p('y_max', 1.2).value
        self.fit_x = p('floor_fit_x', [0.8, 2.5]).value
        self.fit_band = p('floor_fit_band', 0.10).value
        self.fit_tol = p('floor_fit_tol', 0.015).value
        self.fit_min_pts = p('floor_fit_min_pts', 200).value
        self.fit_max_tilt = p('floor_fit_max_tilt_deg', 15.0).value
        self.step_h = p('step_height', 0.04).value
        self.hole_d = p('hole_depth', 0.04).value
        self.overhead = p('overhead_height', 0.45).value
        self.slope_deg = p('slope_deg', 12.0).value
        self.patch = p('slope_patch', 0.20).value
        self.patch_min_pts = p('slope_patch_min_pts', 30).value
        self.rough_std = p('rough_std', 0.015).value
        self.rough_cost = p('rough_cost', ROUGH_DEFAULT).value
        self.min_pts = p('min_pts_cell', 3).value
        self.hits_to_mark = p('hits_to_mark', 2).value
        self.ev_cap = p('evidence_cap', 4).value
        self.footprint = np.array(p('footprint_x_y', [0.345, -0.385, 0.225]).value)

        self.n = int(round(self.grid_size / self.cell))
        self.ev = np.zeros((self.n, self.n), np.int8)       # lethal evidence
        self.ev_r = np.zeros((self.n, self.n), np.int8)     # rough evidence
        self.lethal = np.zeros((self.n, self.n), bool)
        self.rough = np.zeros((self.n, self.n), bool)
        self.seen = np.zeros((self.n, self.n), bool)
        self.origin = None                                  # odom xy of cell (0,0)

        self.tf_buf = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buf, self)
        self.cam_tf = None                                  # static, cached
        self.latest = None
        self.create_subscription(PointCloud2, self.cloud_topic, self._on_cloud,
                                 qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(OccupancyGrid, 'ground_hazard_grid', latched)
        self.create_timer(1.0 / self.rate_hz, self._tick)
        self.stats = dict(frames=0, fallback=0, skipped=0)
        self.create_timer(30.0, self._log_stats)
        self.get_logger().info(
            f'step>{self.step_h} hole>{self.hole_d} slope>{self.slope_deg}deg '
            f'rough>{self.rough_std} range x {self.x_min}-{self.x_max} m, grid '
            f'{self.grid_size} m @ {self.cell} m')

    # ------------------------------------------------------------------ input
    def _on_cloud(self, msg):
        self.latest = msg

    def _lookup(self, target, source, stamp):
        try:
            return self.tf_buf.lookup_transform(target, source, stamp,
                                                timeout=Duration(seconds=0.05))
        except Exception:
            try:
                return self.tf_buf.lookup_transform(target, source, Time())
            except Exception:
                return None

    @staticmethod
    def _apply(tf, pts):
        q, t = tf.transform.rotation, tf.transform.translation
        return Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(pts) + [t.x, t.y, t.z]

    # ------------------------------------------------------------ floor model
    def _fit_floor(self, b):
        """RANSAC plane z = a x + b y + c on near-floor points; None if unsure."""
        x, y, z = b.T
        m = (np.abs(z) < self.fit_band) & (x > self.fit_x[0]) & (x < self.fit_x[1])
        c = b[m]
        if len(c) < self.fit_min_pts:
            return None
        rng = np.random.default_rng()
        A = np.c_[c[:, 0], c[:, 1], np.ones(len(c))]
        best, best_n = None, 0
        for _ in range(40):
            i = rng.choice(len(c), 3, replace=False)
            try:
                coef = np.linalg.solve(A[i], c[i, 2])
            except np.linalg.LinAlgError:
                continue
            inl = np.abs(A @ coef - c[:, 2]) < self.fit_tol
            if inl.sum() > best_n:
                best, best_n = inl, inl.sum()
        if best is None or best_n < self.fit_min_pts // 2:
            return None
        coef, *_ = np.linalg.lstsq(A[best], c[best, 2], rcond=None)
        tilt = math.degrees(math.atan(math.hypot(coef[0], coef[1])))
        if tilt > self.fit_max_tilt or abs(coef[2]) > self.fit_band:
            return None
        return coef

    # ------------------------------------------------------------- the grid
    def _recentre(self, rx, ry):
        half = self.grid_size / 2.0
        if self.origin is None:
            self.origin = np.array([rx - half, ry - half])
            return
        cx, cy = self.origin + half
        if math.hypot(rx - cx, ry - cy) < self.recentre_dist:
            return
        dx = int(round((rx - cx) / self.cell))
        dy = int(round((ry - cy) / self.cell))
        for g in (self.ev, self.ev_r, self.lethal, self.rough, self.seen):
            g[:] = np.roll(g, (-dy, -dx), axis=(0, 1))
            if dy > 0:
                g[-dy:, :] = 0
            elif dy < 0:
                g[:-dy, :] = 0
            if dx > 0:
                g[:, -dx:] = 0
            elif dx < 0:
                g[:, :-dx] = 0
        self.origin += np.array([dx, dy]) * self.cell

    def _cells(self, xy):
        ij = np.floor((xy - self.origin) / self.cell).astype(int)   # (col, row)
        ok = (ij >= 0).all(1) & (ij < self.n).all(1)
        return ij[:, 1] * self.n + ij[:, 0], ok

    # ------------------------------------------------------------------ tick
    def _tick(self):
        msg, self.latest = self.latest, None
        if msg is None:
            return
        if self.cam_tf is None:
            self.cam_tf = self._lookup(self.base_frame, msg.header.frame_id, Time())
            if self.cam_tf is None:
                return
        odom_tf = self._lookup(self.odom_frame, self.base_frame,
                               Time.from_msg(msg.header.stamp))
        if odom_tf is None:
            self.stats['skipped'] += 1
            return

        pts = pc2.read_points_numpy(msg, field_names=('x', 'y', 'z'), skip_nans=True)
        pts = pts[np.isfinite(pts).all(1)]
        b = self._apply(self.cam_tf, pts)
        b = b[(b[:, 0] > self.x_min) & (b[:, 0] < max(self.x_max, self.fit_x[1]))
              & (np.abs(b[:, 1]) < self.y_max) & (b[:, 2] < self.overhead + 0.10)]

        coef = self._fit_floor(b)
        if coef is None:                     # base_link's own plane (z = 0)
            coef = np.zeros(3)
            self.stats['fallback'] += 1
        self.stats['frames'] += 1
        b = b[b[:, 0] < self.x_max]
        h = b[:, 2] - (coef[0] * b[:, 0] + coef[1] * b[:, 1] + coef[2])
        keep = h < self.overhead
        b, h = b[keep], h[keep]

        t = odom_tf.transform.translation
        self._recentre(t.x, t.y)
        o = self._apply(odom_tf, b)
        idx, ok = self._cells(o[:, :2])
        idx, h, b = idx[ok], h[ok], b[ok]
        if len(idx) == 0:
            self._publish(msg.header.stamp, odom_tf)
            return

        N = self.n * self.n
        cnt = np.bincount(idx, minlength=N)
        hmax = np.full(N, -np.inf); np.maximum.at(hmax, idx, h)
        hmin = np.full(N, np.inf); np.minimum.at(hmin, idx, h)
        s1 = np.bincount(idx, weights=h, minlength=N)
        s2 = np.bincount(idx, weights=h * h, minlength=N)
        obs = cnt >= self.min_pts
        with np.errstate(invalid='ignore', divide='ignore'):
            std = np.sqrt(np.maximum(s2 / cnt - (s1 / cnt) ** 2, 0.0))
        bad = obs & ((hmax > self.step_h) | (hmin < -self.hole_d))
        bad |= self._slope_cells(b, h, idx, N) & obs
        rough = obs & ~bad & (std > self.rough_std)

        self._update(self.ev, self.lethal, obs, bad)
        self._update(self.ev_r, self.rough, obs, rough)
        self.seen.ravel()[obs] = True
        self._clear_footprint(odom_tf)
        self._publish(msg.header.stamp, odom_tf)

    def _slope_cells(self, b, h, idx, N):
        """Cells whose 0.20 m patch is tilted more than slope_deg."""
        out = np.zeros(N, bool)
        near = np.abs(h) < 0.15
        if near.sum() < self.patch_min_pts:
            return out
        pb, pidx = b[near], idx[near]
        key = np.floor(pb[:, :2] / self.patch).astype(int)
        _, inv = np.unique(key, axis=0, return_inverse=True)
        lim = math.tan(math.radians(self.slope_deg))
        for k in range(inv.max() + 1):
            m = inv == k
            if m.sum() < self.patch_min_pts:
                continue
            q = pb[m]
            A = np.c_[q[:, 0], q[:, 1], np.ones(len(q))]
            coef, *_ = np.linalg.lstsq(A, q[:, 2], rcond=None)
            if math.hypot(coef[0], coef[1]) > lim:
                out[pidx[m]] = True
        return out

    def _update(self, ev, marked, obs, hit):
        e, mk = ev.ravel(), marked.ravel()
        up, down = obs & hit, obs & ~hit
        e[up] = np.minimum(e[up] + 1, self.ev_cap)
        e[down] = np.maximum(e[down] - 1, 0)
        mk[e >= self.hits_to_mark] = True
        mk[e == 0] = False

    def _clear_footprint(self, odom_tf):
        fx, rx, hw = self.footprint
        xs = np.arange(rx, fx + self.cell, self.cell)
        ys = np.arange(-hw, hw + self.cell, self.cell)
        g = np.array(np.meshgrid(xs, ys)).reshape(2, -1).T
        o = self._apply(odom_tf, np.c_[g, np.zeros(len(g))])
        idx, ok = self._cells(o[:, :2])
        idx = idx[ok]
        for a in (self.ev, self.ev_r):
            a.ravel()[idx] = 0
        for a in (self.lethal, self.rough):
            a.ravel()[idx] = False
        self.seen.ravel()[idx] = True

    # --------------------------------------------------------------- output
    def _publish(self, stamp, odom_tf):
        g = OccupancyGrid()
        g.header.stamp = stamp
        g.header.frame_id = self.odom_frame
        g.info.resolution = float(self.cell)
        g.info.width = g.info.height = self.n
        g.info.origin.position.x = float(self.origin[0])
        g.info.origin.position.y = float(self.origin[1])
        g.info.origin.orientation.w = 1.0
        d = np.full((self.n, self.n), UNKNOWN, np.int8)
        d[self.seen] = FREE
        d[self.rough] = self.rough_cost
        d[self.lethal] = LETHAL
        g.data = d.ravel().tolist()
        self.pub.publish(g)

    def _log_stats(self):
        s = self.stats
        self.get_logger().info(
            f"frames {s['frames']} (floor-fit fallback {s['fallback']}, no tf "
            f"{s['skipped']}); marked lethal {int(self.lethal.sum())} rough "
            f"{int(self.rough.sum())} seen {int(self.seen.sum())} cells")
        self.stats = dict(frames=0, fallback=0, skipped=0)


def main():
    rclpy.init()
    node = GroundHazard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
