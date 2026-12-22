#!/usr/bin/env python3
"""Offline fixture check for the MOTION-FREE preview planner, v2 (nav2_preview.yaml).

Safety class: read-only / host. Moves nothing. Run it through the runner, which
enforces isolation and starts/stops the planner:

    tools/preview_fixture_run.sh            # the config as shipped (smoother off)
    tools/preview_fixture_run.sh --smooth   # same tests, Smac smoother on

This script itself REFUSES to start unless ROS_DOMAIN_ID=42 and
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST: it publishes fake TF, a fake
/scan_lidar and a keepout mask that live costmaps would otherwise consume.

What it fakes: rover at the map/odom origin facing +x, a 360 lidar that sees a
wall at x = 3 m (|y| <= 1 m) and open ground out to 5.9 m elsewhere. Behind the
wall (its SHADOW) and beyond ~6 m nothing is ever observed.

The request logic below is the SERVICE's, emulated: goal pre-check on a frozen
grid copy -> strict pass -> permissive pass -> kinematic validation -> swept
footprint on the same copy. All checks come from rover_preview.core, the code
the service will import. No terrain layer exists, so nothing can be READY.

  A  goal in the wall's shadow        -> permissive only, PARTIAL/UNKNOWN_COVERAGE, or BLOCKED/
                                         FOOTPRINT_CONFLICT rounding the wall end inside the 12-23
                                         yaw margin (operator: keep the margin)
  A2 goal beside the wall, observed   -> PreviewStrict route, PARTIAL (3.4 m out: D500 0.72 deg
                                         rays leave unobserved holes from ~4 m). TERRAIN_UNASSESSED
                                         or UNKNOWN_COVERAGE: since 12-23 the sweep adds a 5 deg yaw
                                         margin (+3.4 cm) that can reach those holes (operator: keep)
  B  goal 10 m out, never seen        -> permissive only, PARTIAL/UNKNOWN_COVERAGE; or INVALIDATED
                                         when Smac emits its occasional 30 deg CRAB segment (yaw
                                         60 -> 60 moving along 30) -- only that failure is accepted
  C  goal inside the wall             -> REJECTED GOAL_OCCUPIED 206 (PRECHECK), 0 planner calls
  D  goal 2 m to the side             -> kinematics pass: both radius rulers >= 0.30 m, endpoint
  E  keepout strip across the A2 line -> strict still succeeds, swept path never enters it
  E2 goal inside the keepout          -> REJECTED GOAL_OCCUPIED 206 (PRECHECK), 0 planner calls
  U  after the mask loads, never-seen cells are STILL unknown (-1), not free
  K  same update: the certified costmap carries the keepout's generation + shows its cells
  S  exclusion over the rover itself   -> REJECTED START_OCCUPIED 205 (PRECHECK), 0 planner calls
     (per-Nav2-error-code mapping is tested against the real service, step 3 -- not here)
  Z  isolation                        -> no /cmd_vel or /fmu/in/* publishers, no execution
                                         action servers, checked at start AND end
"""

import json
import math
import random
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import OccupancyGrid
from rover_preview_msgs.msg import CertifiedCostmap, ExclusionMask
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

try:
    from rover_preview import core
except ImportError:  # not built yet: use the source tree
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src', 'rover_preview'))
    from rover_preview import core

WALL_X, WALL_HALF = 3.0, 1.0
FREE_RANGE = 5.9            # > obstacle_max_range 5.0 => never marked; < raytrace 6.0 => cleared
KEEPOUT = (1.2, 0.5, 1.8, 2.8)   # x0, y0, x1, y1 [m] -- observed ground, across the A2 line
A2_GOAL = (2.8, 2.0)             # beside the wall end, 3.4 m out: inside D500 full coverage
START = (0.0, 0.0, 0.0)
EXEC_ACTIONS = ('navigate_to_pose', 'follow_path', 'navigate_through_poses',
                'spin', 'backup', 'drive_on_heading')


PATH_DUMP = os.path.join(os.environ.get('TMPDIR', '/tmp'), 'preview_fixture_paths.ndjson')


def latched():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def tf(parent, child, x=0.0, z=0.0):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.z = x, z
    t.transform.rotation.w = 1.0
    return t


class Fixture(Node):
    def __init__(self):
        super().__init__('preview_fixture_check')
        StaticTransformBroadcaster(self).sendTransform([
            tf('odom', 'base_link'),
            tf('base_link', 'lidar_link', z=0.37),
            tf('base_link', 'camera_link', x=0.30, z=0.30),
        ])
        self.scan_pub = self.create_publisher(LaserScan, '/scan_lidar', 10)
        self.create_timer(0.1, self.publish_scan)
        self.mask_pub = self.create_publisher(ExclusionMask, '/preview/exclusion_mask', latched())
        self.grid = None
        self.create_subscription(OccupancyGrid, '/preview/global_costmap/costmap',
                                 self.on_grid, latched())
        self.cert = None
        self.create_subscription(CertifiedCostmap, '/preview/certified_costmap',
                                 lambda m: setattr(self, 'cert', m), 2)
        self.mask_n = 0
        self.client = ActionClient(self, ComputePathToPose, '/preview/compute_path_to_pose')
        self.planner_calls = 0

    def publish_scan(self):
        n = 500   # D500: 502 pts/scan, 0.72 deg -- holes in a 0.05 m grid start at ~4 m
        s = LaserScan()
        s.header.frame_id = 'lidar_link'
        s.header.stamp = self.get_clock().now().to_msg()
        # Start angle drifts scan to scan like a real D500 (2026-12-22): a fixed start
        # angle repeated identical rays and overstated unobserved holes 5-10x.
        s.angle_min, s.angle_increment = -math.pi + random.uniform(0, 2 * math.pi / n), 2 * math.pi / n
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

    def publish_keepout(self, rect):
        """Mask in map: 100 inside rect (cell centres), -1 (NO_INFORMATION) elsewhere.

        NOT 0 elsewhere: found 2026-12-21 (then with KeepoutFilter) -- a mask 0 written
        over UNKNOWN costmap cells turned never-seen ground into 'free' and the strict
        planner went through it. -1 = the exclusion layer skips the cell."""
        res, w, h, ox, oy = 0.05, 480, 480, -12.0, -12.0
        self.mask_n += 1
        e = ExclusionMask()
        e.header.frame_id = 'map'
        e.header.stamp = self.get_clock().now().to_msg()
        e.generation, e.request_id, e.epoch, e.session_id = f'fixture{self.mask_n}', f'r{self.mask_n}', 1, 'fx'
        m = e.grid
        m.header = e.header
        m.info.resolution, m.info.width, m.info.height = res, w, h
        m.info.origin.position.x, m.info.origin.position.y = ox, oy
        m.info.origin.orientation.w = 1.0
        data = [-1] * (w * h)
        if rect:
            x0, y0, x1, y1 = rect
            for j in range(h):
                cy = oy + (j + 0.5) * res
                if not y0 <= cy <= y1:
                    continue
                for i in range(w):
                    cx = ox + (i + 0.5) * res
                    if x0 <= cx <= x1:
                        data[j * w + i] = 100
        m.data = data
        self.mask_pub.publish(e)
        return e.generation

    def on_grid(self, msg):
        self.grid = msg

    def snapshot(self):
        return core.Grid.from_msg(self.grid)

    def call(self, planner_id, x, y, yaw):
        self.planner_calls += 1
        goal = ComputePathToPose.Goal()
        for ps, (px, py, pa) in ((goal.start, START), (goal.goal, (x, y, yaw))):
            ps.header.frame_id = 'map'
            ps.pose.position.x, ps.pose.position.y = px, py
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pa / 2), math.cos(pa / 2)
        goal.planner_id, goal.use_start = planner_id, True
        fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10)
        gh = fut.result()
        if gh is None or not gh.accepted:
            return None, 'ACTION_REJECTED'
        rf = gh.get_result_async()
        rclpy.spin_until_future_complete(self, rf, timeout_sec=15)
        res = rf.result()
        if res is None:
            return None, 'TIMEOUT'
        r = res.result
        if r.error_code != 0 or not r.path.poses:
            return None, r.error_code
        return [(p.pose.position.x, p.pose.position.y,
                 2 * math.atan2(p.pose.orientation.z, p.pose.orientation.w)) for p in r.path.poses], 0

    def preview(self, x, y):
        """Emulates the service. Returns a result dict."""
        yaw = core.terminal_yaw(START[:2], (x, y))
        if yaw is None:
            return {'status': 'REJECTED', 'reason': 'ALREADY_AT_GOAL', 'calls': 0}
        calls0 = self.planner_calls
        snap = self.snapshot()
        sreason, scode = core.start_precheck(snap, *START)
        if sreason != 'OK':
            return {'snapshot_id': snap.snapshot_id, 'precheck': sreason, 'status': 'REJECTED',
                    'reason': sreason, 'nav2_code': scode, 'source': 'PRECHECK',
                    'calls': self.planner_calls - calls0}
        reason, code = core.goal_precheck(snap, x, y, yaw)
        out = {'snapshot_id': snap.snapshot_id, 'precheck': reason}
        if reason == 'GOAL_OCCUPIED':
            return dict(out, status='REJECTED', reason=reason, nav2_code=code, source='PRECHECK',
                        calls=self.planner_calls - calls0)
        if reason == 'GOAL_OUTSIDE_MAP':
            return dict(out, status='PARTIAL', reason=reason, nav2_code=code, source='PRECHECK',
                        calls=self.planner_calls - calls0)
        passes = []
        path = None
        if reason == 'OK':
            path, code = self.call('PreviewStrict', x, y, yaw)
            passes.append(('PreviewStrict', code))
        if path is None and (reason == 'GOAL_UNKNOWN' or code == 208):
            path, code = self.call('PreviewPermissive', x, y, yaw)
            passes.append(('PreviewPermissive', code))
        out.update(passes=passes, calls=self.planner_calls - calls0)
        if path is None:
            if code == 208:
                return dict(out, status='BLOCKED', reason='NO_VALID_PATH', nav2_code=208, source='NAV2')
            return dict(out, status='INVALIDATED', reason=f'NAV2_{code}', nav2_code=code, source='NAV2')
        # Every planned path, for offline replay of validate_path (appended per run).
        with open(PATH_DUMP, 'a') as fh:
            fh.write(json.dumps({'goal': [x, y, yaw], 'start': list(START), 'planner': passes[-1][0],
                                 'path': [list(q) for q in path]}) + '\n')
        fails, stats = core.validate_path(path, (x, y), yaw, start_pose=START)
        sw = core.sweep(snap, path)
        out.update(path=path, fails=fails, stats=stats, sweep=sw, planner=passes[-1][0])
        if fails:
            return dict(out, status='INVALIDATED', reason=fails[0][0])
        if sw['conflict'] is not None:
            return dict(out, status='BLOCKED', reason='FOOTPRINT_CONFLICT')
        if sw['first_unknown'] is not None:
            return dict(out, status='PARTIAL', reason='UNKNOWN_COVERAGE')
        return dict(out, status='PARTIAL', reason='TERRAIN_UNASSESSED')   # never READY: no terrain layer

    def isolation(self):
        """(ok, detail): nothing on this graph could move a vehicle."""
        bad = []
        for name, types in self.get_topic_names_and_types():
            if name == '/cmd_vel' or name.startswith('/fmu/in/') or name.endswith('/cmd_vel'):
                n = len(self.get_publishers_info_by_topic(name))
                if n:
                    bad.append(f'{name}:{n} pub')
            if any(name.endswith(f'/{a}/_action/status') for a in EXEC_ACTIONS):
                bad.append(name)
        return not bad, ', '.join(bad) or 'clean'


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '42' or \
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        print('REFUSED: needs ROS_DOMAIN_ID=42 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST '
              '(this publishes fake TF, /scan_lidar and a keepout mask)')
        return 3
    rclpy.init()
    n = Fixture()
    results = []

    def check(name, ok, detail):
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    def spin_until(cond, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(n, timeout_sec=0.2)
            if cond():
                return True
        return False

    def grid_val(x, y):
        return None if n.grid is None else n.snapshot().value_at(x, y)

    n.publish_keepout(None)
    print('waiting for planner + a costmap that has seen the fixture (<= 40 s) ...', flush=True)
    if not spin_until(lambda: n.client.server_is_ready() and grid_val(WALL_X + 0.02, 0.0) == 100, 40):
        print('FAIL  setup: no costmap, no planner, or the fixture wall never appeared')
        return 2
    print(f'setup: grid {n.grid.info.width}x{n.grid.info.height} @ {n.grid.info.resolution:.2f} m, '
          f'wall {grid_val(WALL_X + 0.02, 0.0)}, (2,0) {grid_val(2.0, 0.0)}, (9,0) {grid_val(9.0, 0.0)}',
          flush=True)
    ok, det = n.isolation()
    check('Z0 isolation at start', ok, det)

    def summary(r):
        s = f"{r['status']}/{r['reason']}, calls {r['calls']}"
        if 'passes' in r:
            s += f", passes {r['passes']}"
        if 'stats' in r:
            st = r['stats']
            s += (f", radius 3pt {st.get('min_circle_radius', math.inf):.2f} / start arc "
                  f"{st.get('start_arc', math.inf):.2f} / end arc {st.get('end_arc', math.inf):.2f} m, "
                  f"arrival {st.get('end_dev_deg', 0):+.1f} deg")
        if r.get('fails'):
            s += f", fails {r['fails']}"
        return s

    r = n.preview(4.5, 0.0)
    maxy = max((abs(p[1]) for p in r.get('path', [])), default=0)
    check('A  shadow goal', (r['status'], r['reason']) in
          (('PARTIAL', 'UNKNOWN_COVERAGE'), ('BLOCKED', 'FOOTPRINT_CONFLICT'))
          and r.get('planner') == 'PreviewPermissive' and maxy > WALL_HALF,
          summary(r) + f', max|y| {maxy:.2f}')

    r = n.preview(*A2_GOAL)
    check('A2 observed goal', r['status'] == 'PARTIAL' and r['reason'] in ('TERRAIN_UNASSESSED', 'UNKNOWN_COVERAGE')
          and r.get('planner') == 'PreviewStrict' and bool(r.get('path')), summary(r))

    r = n.preview(10.0, 4.0)
    crab = r['status'] == 'INVALIDATED' and any('off its primitive' in f[1] for f in r.get('fails', []))
    check('B  beyond seen', ((r['status'], r['reason']) == ('PARTIAL', 'UNKNOWN_COVERAGE') or crab)
          and r.get('planner') == 'PreviewPermissive', summary(r) + (' [Smac crab segment rejected]' if crab else ''))

    r = n.preview(WALL_X + 0.02, 0.0)
    check('C  goal in wall', r['status'] == 'REJECTED' and r.get('nav2_code') == 206
          and r.get('source') == 'PRECHECK' and r['calls'] == 0, summary(r))

    r = n.preview(0.0, 2.0)
    check('D  lateral goal', r['status'] == 'PARTIAL' and not r.get('fails'), summary(r))

    gen = n.publish_keepout(KEEPOUT)
    kx, ky = (KEEPOUT[0] + KEEPOUT[2]) / 2, (KEEPOUT[1] + KEEPOUT[3]) / 2
    applied = spin_until(lambda: grid_val(kx, ky) == 100, 20)
    print(f'keepout applied: {applied} (cell ({kx:.2f},{ky:.2f}) = {grid_val(kx, ky)})', flush=True)
    # CertifyLayer: the final grid of an update arrives WITH the generation written in it.
    seq0 = n.cert.seq if n.cert else 0
    certified = spin_until(lambda: n.cert is not None and n.cert.generation == gen and n.cert.seq > seq0, 10)
    cg = core.Grid.from_msg(n.cert.grid) if n.cert else None
    check('K  certified generation', certified and cg.value_at(kx, ky) == 100 and n.cert.request_id == 'r2'
          and cg.value_at(9.0, 0.0) == -1,
          f"latest certified: generation {n.cert.generation if n.cert else None!r} (want {gen}), "
          f"seq {n.cert.seq if n.cert else None}, keepout cell {cg.value_at(kx, ky) if cg else None}, "
          f"(9,0) {cg.value_at(9.0, 0.0) if cg else None}")
    check('U  unknown survives the mask', grid_val(9.0, 0.0) == -1 and grid_val(4.5, 0.0) == -1,
          f'(9,0) = {grid_val(9.0, 0.0)}, shadow (4.5,0) = {grid_val(4.5, 0.0)} (must stay -1)')
    r = n.preview(*A2_GOAL)
    inside = [p for p in r.get('path', []) if KEEPOUT[0] <= p[0] <= KEEPOUT[2]
              and KEEPOUT[1] <= p[1] <= KEEPOUT[3]]
    check('E  keepout detour', applied and r['status'] == 'PARTIAL' and r.get('planner') == 'PreviewStrict'
          and r.get('sweep', {}).get('conflict') is None and not inside,
          summary(r) + f', poses inside keepout {len(inside)}')

    r = n.preview(kx, ky)
    check('E2 goal in keepout', r['status'] == 'REJECTED' and r.get('nav2_code') == 206
          and r['calls'] == 0, summary(r))

    # S: an exclusion drawn over the rover itself -> START_OCCUPIED 205 before any planner call
    n.publish_keepout((-0.2, -0.1, 0.2, 0.1))
    applied = spin_until(lambda: grid_val(0.0, 0.0) == 100, 20)
    r = n.preview(*A2_GOAL)
    check('S  start inside an exclusion', applied and r['status'] == 'REJECTED'
          and r.get('nav2_code') == 205 and r.get('source') == 'PRECHECK' and r['calls'] == 0,
          f'mask applied {applied}; ' + summary(r))

    ok, det = n.isolation()
    check('Z  isolation at end', ok, det)

    print(f'{sum(results)}/{len(results)} passed, {n.planner_calls} planner calls', flush=True)
    n.destroy_node()
    rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
