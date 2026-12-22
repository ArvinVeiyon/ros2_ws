#!/usr/bin/env python3
"""END-TO-END preview fixture: fake PX4 + fake D500 -> projection_node -> preview planner/costmap
-> preview_request CLI (QGC-style NDJSON in, events out). Offline, ~3 min. Moves nothing.

Safety class: read-only / host. REFUSES unless ROS_DOMAIN_ID=42 + ROS_AUTOMATIC_DISCOVERY_RANGE=
LOCALHOST (fake PX4 topics, TF, /scan_lidar). Every child runs in its own process group and is
killed after; leftovers are checked.

    source /opt/ros/jazzy/setup.bash && source install/setup.bash   # (after colcon build rover_preview)
    export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    python3 tools/preview_e2e_fixture.py

The rover sits at the site origin facing east (map yaw 0); a wall at x = 3 m (|y| <= 1 m);
boundary = 20 x 20 m square around it. Unlike the planner fixture, map->odom here comes from
the REAL projection node -- nav2_preview.launch.py runs WITHOUT fixture_map_tf.
  E1 observed goal (2.8, 2.0)       -> ACK, PLANNING, PARTIAL/TERRAIN_UNASSESSED via PreviewStrict,
                                       route ends within 0.30 m of the pin, verified = []
  E2 goal inside the wall           -> REJECTED GOAL_OCCUPIED 206 PRECHECK
  E3 exclusion across the E1 route  -> mask reaches the costmap; PARTIAL with no route point inside
                                       it, or BLOCKED/FOOTPRINT_CONFLICT: the detour hugs the padded
                                       keep-out and the 12-23 yaw margin can flip it (2 of 4 runs)
  E3b same goal, exclusion removed  -> PARTIAL, route crosses the old exclusion again (A -> empty)
  E4 goal in the wall's shadow      -> PARTIAL/UNKNOWN_COVERAGE, or BLOCKED/FOOTPRINT_CONFLICT when
                                       the route rounds the wall end inside the 12-23 yaw margin --
                                       never TERRAIN_UNASSESSED (the goal was never seen)
  E5 goal outside the boundary      -> REJECTED OUTSIDE_BOUNDARY
  E6 projection node stopped        -> REJECTED POSE_INVALID (no fresh alignment)
  Z  no /cmd_vel or /fmu/in/* publisher, no execution action server; no child left running
"""

import json
import math
import random
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster

sys.path.insert(0, os.path.dirname(__file__))
import preview_projection_fixture as P            # noqa: E402  (FakePX4, LIMITS, ORIGIN_P, ORIGIN)
from rover_preview import geo, wire              # noqa: E402

WS = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
ORIGIN = P.ORIGIN
LC = geo.LocalCartesian(*ORIGIN, 'fixture_field')
WALL_X, WALL_HALF = 3.0, 1.0
EXCL = (1.2, 0.5, 1.8, 2.8)
LOG = os.path.join(os.environ.get('TMPDIR', '/tmp'), 'preview_e2e_fixture.log')


class FakeLidar(Node):
    def __init__(self):
        super().__init__('fake_d500_e2e')
        StaticTransformBroadcaster(self).sendTransform([self._tf('base_link', 'lidar_link', 0.37),
                                                        self._tf('base_link', 'camera_link', 0.30)])
        self.pub = self.create_publisher(LaserScan, '/scan_lidar', 10)
        self.create_timer(0.1, self.scan)

    @staticmethod
    def _tf(parent, child, z):
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        t.transform.translation.z = z
        t.transform.rotation.w = 1.0
        return t

    def scan(self):
        # base_link is at odom (2, 1) facing +x (FakePX4.ODOM); lidar at base_link
        n = 500
        s = LaserScan()
        s.header.frame_id = 'lidar_link'
        s.header.stamp = self.get_clock().now().to_msg()
        # Start angle drifts scan to scan like a real D500 (2026-12-22): a fixed start
        # angle repeated identical rays and overstated unobserved holes 5-10x.
        s.angle_min, s.angle_increment = -math.pi + random.uniform(0, 2 * math.pi / n), 2 * math.pi / n
        s.angle_max = s.angle_min + (n - 1) * s.angle_increment
        s.range_min, s.range_max = 0.05, 12.0
        r = []
        for i in range(n):
            a = s.angle_min + i * s.angle_increment
            d = 5.9
            if math.cos(a) > 1e-6:
                w = WALL_X / math.cos(a)
                if abs(w * math.sin(a)) <= WALL_HALF:
                    d = min(d, w)
            r.append(d)
        s.ranges = r
        self.pub.publish(s)


def ll(x, y):
    lat, lon, _ = LC.reverse(x, y, 0.0)
    return {'lat': lat, 'lon': lon}


BOUNDARY = [ll(-10, -10), ll(10, -10), ll(10, 10), ll(-10, 10)]


def request(rid, goal, exclusions=()):
    return json.dumps({'version': 1, 'operation': 'PREVIEW_ONLY', 'request_id': rid,
                       'timestamp_utc': wire.utc_iso(time.time()), 'frame': 'WGS84', 'goal': ll(*goal),
                       'boundary': BOUNDARY, 'exclusions': [[ll(x, y) for x, y in r] for r in exclusions]})


def spawn(cmd, log):
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                            start_new_session=True)


def kill(p):
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(p.pid, sig)
            p.wait(timeout=5)
            return
        except Exception:
            pass


def children_alive():
    out = []
    for d in os.listdir('/proc'):
        if d.isdigit():
            try:
                a = open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0')
            except OSError:
                continue
            s = b' '.join(a)
            if (b'rover_preview' in s and b'python' in os.path.basename(a[0])) or b'__ns:=/preview' in s:
                out.append(int(d))
    return out


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '42' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        print('REFUSED: needs ROS_DOMAIN_ID=42 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')
        return 3
    if children_alive():
        print(f'REFUSED: preview processes already running: {children_alive()}')
        return 3
    log = open(LOG, 'w')
    rclpy.init()
    px4, lidar = P.FakePX4(), FakeLidar()
    px4.st.update(lat=ORIGIN[0], lon=ORIGIN[1], heading=math.pi / 2, eph=0.3, heading_reset=0,
                  freeze=None, raw_hrt=False)
    results, procs = [], {}

    def spin(s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(px4, timeout_sec=0.01)
            rclpy.spin_once(lidar, timeout_sec=0.01)

    def check(name, ok, detail):
        ok = bool(ok)
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    def ask(rid, goal, exclusions=()):
        p = subprocess.Popen([sys.executable, '-m', 'rover_preview.preview_request', '--origin-lat', str(ORIGIN[0]),
                              '--origin-lon', str(ORIGIN[1]), '--origin-h', str(ORIGIN[2]),
                              '--origin-id', 'fixture_field'],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, start_new_session=True)
        p.stdin.write((request(rid, goal, exclusions) + '\n').encode())
        p.stdin.close()
        t0 = time.time()
        while p.poll() is None and time.time() - t0 < 60:
            spin(0.1)                               # keep fake PX4 / lidar flowing meanwhile
        if p.poll() is None:
            kill(p)
            return [{'status': 'HUNG', 'reason': 'preview_request did not finish in 60 s', 'route': {}}]
        evs = [json.loads(l) for l in p.stdout.read().decode().splitlines() if l.strip()]
        return evs or [{'status': 'NONE', 'reason': 'no events', 'route': {}}]

    def fmt(evs):
        e = evs[-1]
        return f"{' -> '.join(x['status'] for x in evs)} / {e['reason']} ({e.get('detail')})"

    def route_xy(e):
        return [LC.forward(p['lat'], p['lon'])[:2] for p in e['route'].get('provisional', [])]

    try:
        procs['proj'] = spawn([sys.executable, '-m', 'rover_preview.projection_node', '--ros-args',
                               *P.ORIGIN_P, *P.LIMITS, '-p', 'heading_source:=fixture'], log)
        procs['nav'] = spawn(['ros2', 'launch', os.path.join(WS, 'src/rover_nav2/launch/nav2_preview.launch.py'),
                              f"params_file:={os.path.join(WS, 'src/rover_nav2/config/nav2_preview.yaml')}"], log)
        print('waiting for alignment + planner + costmap (~20 s) ...', flush=True)
        spin(20)

        evs = ask('e1', (2.8, 2.0))
        e = evs[-1]
        end = route_xy(e)[-1] if e.get('route', {}).get('provisional') else (99, 99)
        check('E1 observed goal', [x['status'] for x in evs] == ['ACK', 'PLANNING', 'PARTIAL']
              and e['reason'] == 'TERRAIN_UNASSESSED' and 'PreviewStrict' in (e.get('detail') or '')
              and e['route']['verified'] == [] and math.hypot(end[0] - 2.8, end[1] - 2.0) <= 0.30,
              fmt(evs) + f', end ({end[0]:.2f},{end[1]:.2f}), epoch {e.get("epoch")}')

        evs = ask('e2', (3.02, 0.0))
        check('E2 goal in wall', evs[-1]['status'] == 'REJECTED' and evs[-1]['reason'] == 'GOAL_OCCUPIED'
              and evs[-1].get('nav2_code') == 206 and evs[-1].get('source') == 'PRECHECK', fmt(evs))

        x0, y0, x1, y1 = EXCL
        evs = ask('e3', (2.8, 2.0), [[(x0, y0), (x1, y0), (x1, y1), (x0, y1)]])
        pts = route_xy(evs[-1])
        inside = [p for p in pts if x0 <= p[0] <= x1 and y0 <= p[1] <= y1]
        detour = evs[-1]['status'] == 'PARTIAL' and pts and not inside
        tight = (evs[-1]['status'], evs[-1]['reason']) == ('BLOCKED', 'FOOTPRINT_CONFLICT')
        check('E3 exclusion detour', bool(detour or tight),
              fmt(evs) + f', {len(pts)} route points, {len(inside)} inside the exclusion')

        # A -> empty (planner review item 2): same goal, exclusion REMOVED. The route must
        # cross the old exclusion again -- the old mask must be replaced, not just "confirmed".
        evs = ask('e3b', (2.8, 2.0))
        pts = route_xy(evs[-1])
        back = [p for p in pts if x0 <= p[0] <= x1 and y0 <= p[1] <= y1]
        check('E3b exclusion removed (A -> empty)', evs[-1]['status'] == 'PARTIAL' and back,
              fmt(evs) + f', {len(back)} route points inside the OLD exclusion (must be > 0)')

        evs = ask('e4', (4.5, 0.0))
        check('E4 shadow goal', (evs[-1]['status'], evs[-1]['reason']) in
              (('PARTIAL', 'UNKNOWN_COVERAGE'), ('BLOCKED', 'FOOTPRINT_CONFLICT')), fmt(evs))

        evs = ask('e5', (12.0, 0.0))
        check('E5 outside boundary', evs[-1]['status'] == 'REJECTED' and evs[-1]['reason'] == 'OUTSIDE_BOUNDARY',
              fmt(evs))

        # isolation, while everything is up
        bad = []
        for name, _ in px4.get_topic_names_and_types():
            if (name == '/cmd_vel' or name.startswith('/fmu/in/') or name.endswith('/cmd_vel')) \
                    and px4.get_publishers_info_by_topic(name):
                bad.append(name)
            if any(name.endswith(f'/{a}/_action/status') for a in ('navigate_to_pose', 'follow_path')):
                bad.append(name)
        check('Z  isolation', not bad, ', '.join(bad) or 'clean')

        kill(procs.pop('proj'))
        spin(3.0)
        evs = ask('e6', (2.8, 2.0))
        check('E6 projection stopped', evs[-1]['status'] == 'REJECTED' and evs[-1]['reason'] == 'POSE_INVALID',
              fmt(evs))
    finally:
        for p in procs.values():
            kill(p)
        spin(2.0)
        left = children_alive()
        check('Z2 nothing left running', not left, left or 'clean')
        print(f'{sum(results)}/{len(results)} passed   (log: {LOG})', flush=True)
        px4.destroy_node()
        lidar.destroy_node()
        rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
