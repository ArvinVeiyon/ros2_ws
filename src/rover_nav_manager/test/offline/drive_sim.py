#!/usr/bin/env python3
"""OFFLINE ONLY (domain 42 or 43, localhost): real Nav2 + real manager drive a simulated rover on an exported map. It follows /cmd_vel while the
motion permit is fresh, publishes /odom + TF, and its lidar sees the map's walls and boxes that are NOT on the map. No PX4, no collision
stop of autonav_mode, ideal wheels: it checks routes and driving around things, not stopping distances.

    VIEW=1: repeats the scenarios until it is stopped (tools/drive_view.sh shows it live in Foxglove).
    drive_sim.py <map export dir> <zones json or -> <scenario ...>     scenario = name:x,y,yaw:gx,gy[;gx,gy ...][:box ...][:blocked|:safe]
    several goals = one mission, all of them must be reached in this order (out and back, loops)
    ROVER_NAV2_PIVOT=1 = the rover may turn on the spot (Terra's autonav_mode does not allow it yet)
    SPEED=0.30 = another top speed (default: the manager's own)
    box = x,y,half size            stands there before Start (as many as wanted)
          x,y,half@d               appears after d metres driven
          x,y,half@d/x0,y0[/t]     stands at x0,y0 and walks to x,y (1 m/s) after d metres driven; goes back after t seconds
    hole=x0,y0,x1,y1,depth   thing=x0,y0,x1,y1,z0,z1   ramp=x0,y0,x1,y1,height     ground with heights: seen by a simulated Gemini on the front edge and
          the real ground_hazard program, which feeds the planner. The lidar sees only what crosses its height. Any part of the body over one of them = FAIL
    blocked = must stop; safe = may arrive or stop, but must not touch anything"""
import itertools
import json
import math
import os
import pathlib
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point, Twist, TransformStamped
from nav_msgs.msg import Odometry
from PIL import Image
from scipy.ndimage import distance_transform_edt
from scipy.spatial.transform import Rotation
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2 as pc2
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster

HERE = pathlib.Path(__file__).resolve().parent
SRC = HERE.parents[2]
sys.path[:0] = [str(HERE), str(SRC / 'rover_nav_manager'), str(SRC.parent / 'tools'), str(SRC / 'ground_hazard')]
from fake_px4 import FakeRover  # noqa: E402
from rover_nav_manager import revision  # noqa: E402
from rover_nav_manager.core import Limits  # noqa: E402
from rover_nav_manager.nogo import BODY, Zones  # noqa: E402
import nogo_mask  # noqa: E402
from ground_hazard import fake_gemini as gemini  # noqa: E402
from ground_hazard.core import Config as Ground  # noqa: E402

BEAMS, RANGE, LIDAR_Z = 500, 6.0, 0.37          # as the D500 (502 per turn, 8 Hz); with 240 the rays leave gaps and old obstacles are never cleared


class Rover(FakeRover):
    def __init__(self, name, occ, res, org):
        super().__init__(name, (0.0, 0.0))
        self.dist = distance_transform_edt(~occ) * res
        self.occ, self.res, self.org, self.boxes, self.way = occ, res, org, [], 0.0
        self.yaw, self.cmd, self.cmd_t, self.permit_t, self.v, self.w = 0.0, (0.0, 0.0), 0.0, 0.0, 0.0, 0.0
        self.track, self.vmax, self.back, self.closest, self.t = [], 0.0, False, 9.0, time.monotonic()
        self.sub = [self.n.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10),
                    self.n.create_subscription(Header, '/nav_manager/motion_permit', self.on_permit, 10)]
        self.od = self.n.create_publisher(Odometry, '/odom', 10)
        self.sc = self.n.create_publisher(LaserScan, '/scan_lidar', qos_profile_sensor_data)
        st = TransformStamped()
        st.header.frame_id, st.child_frame_id, st.transform.rotation.w = 'base_link', 'lidar_link', 1.0
        self.static = StaticTransformBroadcaster(self.n)
        g = TransformStamped()                               # the Gemini where it is on Terra: right, down, forward
        g.header.frame_id, g.child_frame_id = 'base_link', 'camera_depth_optical_frame'
        g.transform.translation.x, g.transform.translation.y, g.transform.translation.z = gemini.CAM
        c, s = math.cos(gemini.PITCH), math.sin(gemini.PITCH)
        self.gem = np.array([[0, -s, c], [-1, 0, 0], [0, -c, -s]])
        q = Rotation.from_matrix(self.gem).as_quat()
        g.transform.rotation.x, g.transform.rotation.y, g.transform.rotation.z, g.transform.rotation.w = map(float, q)
        self.static.sendTransform([st, g])
        self.things, self.fell, self.rng = [], [], np.random.default_rng(5)
        self.cloud, self.few = self.n.create_publisher(PointCloud2, '/camera/depth/points', qos_profile_sensor_data), self.n.create_publisher(PointCloud2, '/sim/gemini', 1)
        if os.environ.get('ROVER_NAV2_GROUND') == '1':
            self.n.create_timer(0.2, self.look)
        self.view = self.n.create_publisher(MarkerArray, '/sim/view', 1)
        self.goal, self.word = None, ''
        self.n.create_timer(0.2, self.show)
        self.n.create_timer(0.02, self.move)
        self.n.create_timer(0.125, self.scan)
        edge = []
        for (ax, ay), (bx, by) in zip(BODY, BODY[1:] + BODY[:1]):
            edge += [(ax + (bx - ax) * k / 12, ay + (by - ay) * k / 12) for k in range(12)]
        self.edge = np.array(edge)
        xs, ys = [p[0] for p in BODY], [p[1] for p in BODY]                  # the whole area, not only the outline: 2 cm steps, edges included
        self.area = np.array([(a, b) for a in np.linspace(min(xs), max(xs), 38) for b in np.linspace(min(ys), max(ys), 24)])
        self.pivot, self.spun = os.environ.get('ROVER_NAV2_PIVOT') == '1', 0.0

    def on_cmd(self, m):
        self.cmd, self.cmd_t = (m.linear.x, m.angular.z), time.monotonic()

    def on_permit(self, _):
        self.permit_t = time.monotonic()

    def there(self):
        return [b['at'] for b in self.boxes if b['at']]

    def walk(self, dt):
        for b in self.boxes:
            if self.way < b['after']:
                continue
            if not b['at']:
                b['at'] = list(b['end'])
            b['t'] += dt
            if b['stay'] and b['t'] > b['stay']:
                b['end'], b['stay'] = b['home'], None
            dx, dy = b['end'][0] - b['at'][0], b['end'][1] - b['at'][1]
            k = min(1.0, 1.0 * dt / max(math.hypot(dx, dy), 1e-6))
            b['at'][0] += k * dx
            b['at'][1] += k * dy

    def hit(self, x, y, boxes=True):
        i, j = np.floor((x - self.org[0]) / self.res).astype(int), np.floor((y - self.org[1]) / self.res).astype(int)
        h, w = self.occ.shape
        ok = (i >= 0) & (i < w) & (j >= 0) & (j < h)
        o = np.zeros(x.shape, bool)
        o[ok] = self.occ[h - 1 - j[ok], i[ok]]
        for q in self.things if boxes == 'lidar' else []:
            if q['kind'] == 'box' and q['z0'] < LIDAR_Z < q['z1']:
                o |= (x > q['x0']) & (x < q['x1']) & (y > q['y0']) & (y < q['y1'])
        for b in self.there() if boxes else []:
            o |= (abs(x - b[0]) < b[2]) & (abs(y - b[1]) < b[2])
        return o

    def move(self):
        t = time.monotonic()
        dt, self.t = min(t - self.t, 0.1), t
        go = t - self.cmd_t < 0.5 and t - self.permit_t < 0.3 and self.nav == 23 and self.arm == 2
        v, w = self.cmd if go else (0.0, 0.0)
        self.back |= v < -1e-3
        if not self.pivot:
            w = max(-abs(v) / 0.30, min(abs(v) / 0.30, w))      # autonav_mode's no-pivot guard
        self.v += max(-1.0 * dt, min(1.0 * dt, v - self.v))
        self.w += max(-2.0 * dt, min(2.0 * dt, w - self.w))
        self.yaw += self.w * dt
        self.spun += abs(self.w) * dt if abs(self.v) < 0.02 else 0.0
        self.odom[0] += self.v * math.cos(self.yaw) * dt
        self.odom[1] += self.v * math.sin(self.yaw) * dt
        self.vmax = max(self.vmax, self.v)
        self.way += abs(self.v) * dt
        self.walk(dt)

    def q(self, r):
        r.z, r.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)

    def frames(self):
        now, out = self.n.get_clock().now().to_msg(), []
        for parent, child, x, y in (('map', 'odom', 0.0, 0.0), ('odom', 'base_link', *self.odom[:2])):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id, t.transform.rotation.w = now, parent, child, 1.0
            t.transform.translation.x, t.transform.translation.y = x, y
            if child == 'base_link':
                self.q(t.transform.rotation)
            out.append(t)
        self.tf.sendTransform(out)
        if not hasattr(self, 'od'):
            return
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.odom[0], self.odom[1]
        self.q(o.pose.pose.orientation)
        o.twist.twist.linear.x, o.twist.twist.angular.z = self.v, self.w
        self.od.publish(o)

    def rtab(self):
        class Pub:                                       # the parent writes heading 0: put the real one in
            def publish(_, p):
                self.q(p.pose.pose.orientation)
                self.real.publish(p)
        if not hasattr(self, 'real'):
            self.real, self.pp = self.pp, Pub()
        super().rtab()

    def look(self):
        """One depth picture, as the driver sends it. The map's walls stand from floor to ceiling."""
        def wall(x, y, a):
            r = np.arange(0.05, 5.0, 0.04)
            h = self.hit(x + np.outer(r, np.cos(a)), y + np.outer(r, np.sin(a)), boxes=False)
            return np.where(h.any(0), r[h.argmax(0)], np.inf)
        now, solid = self.n.get_clock().now().to_msg(), [dict(kind='box', x0=b[0] - b[2], x1=b[0] + b[2], y0=b[1] - b[2], y1=b[1] + b[2], z0=0, z1=.4) for b in self.there()]
        p = gemini.look(self.things + solid, (*self.odom[:2], self.yaw), wall, self.rng)
        p = ((p - gemini.CAM) @ self.gem).astype(np.float32)
        h = Header(stamp=now, frame_id='camera_depth_optical_frame')
        self.cloud.publish(pc2.create_cloud_xyz32(h, p))
        if os.environ.get('VIEW'):
            self.few.publish(pc2.create_cloud_xyz32(h, p[::11]))

    def falls(self):
        """Any part of the body over a hole, or in something that stands or hangs lower than Terra is high. The truth, not what was seen."""
        c, (x, y) = Ground(), self.body()
        return [q['kind'] for q in self.things if (q['kind'] == 'hole' and q['d'] > c.hole_depth or q['kind'] == 'box' and q['z1'] > c.step_height and q['z0'] < c.overhead_height)
                and ((x > q['x0']) & (x < q['x1']) & (y > q['y0']) & (y < q['y1'])).any()]

    def scan(self):
        a = np.linspace(-math.pi, math.pi, BEAMS, endpoint=False)
        r = np.arange(0.05, RANGE, 0.04)
        x = self.odom[0] + np.outer(r, np.cos(a + self.yaw))
        y = self.odom[1] + np.outer(r, np.sin(a + self.yaw))
        h = self.hit(x, y, 'lidar')
        rng = np.where(h.any(0), r[h.argmax(0)], np.inf)
        m = LaserScan(angle_min=-math.pi, angle_max=math.pi - 2 * math.pi / BEAMS, angle_increment=2 * math.pi / BEAMS, range_min=0.05,
                      range_max=RANGE, ranges=rng.astype(np.float32).tolist())
        m.header.stamp, m.header.frame_id = self.n.get_clock().now().to_msg(), 'lidar_link'
        self.sc.publish(m)
        self.track.append((round(self.odom[0], 2), round(self.odom[1], 2), round(self.yaw, 2), round(self.cmd[0], 2), round(self.cmd[1], 2)))

    def show(self):
        """Body, front, box, goal and one line of text for a viewer."""
        def m(i, kind, xy, size, rgb, z=0.1, text=''):
            k = Marker(ns='sim', id=i, type=kind, action=Marker.ADD if xy else Marker.DELETE, text=text)
            k.header.frame_id, k.header.stamp, k.pose.orientation.w = 'map', self.n.get_clock().now().to_msg(), 1.0
            k.scale.x, k.scale.y, k.scale.z = size
            k.lifetime.sec = 1                           # a viewer that stays connected must not keep what an older run drew
            k.color.r, k.color.g, k.color.b, k.color.a = *rgb, 0.9
            if xy:
                k.pose.position.x, k.pose.position.y, k.pose.position.z = float(xy[0]), float(xy[1]), z
            return k
        c, s, (x, y) = math.cos(self.yaw), math.sin(self.yaw), self.odom[:2]
        body = m(0, Marker.CUBE, (x - 0.02 * c, y - 0.02 * s), (0.73, 0.45, 0.2), (0.1, 0.4, 1.0))
        front = m(1, Marker.ARROW, (x, y), (0.6, 0.08, 0.08), (1.0, 1.0, 1.0), 0.25)
        self.q(body.pose.orientation)
        self.q(front.pose.orientation)
        b, T = self.there(), []
        for i in range(8):
            q = self.things[i] if i < len(self.things) else None
            zs = (0.0, 0.0) if not q else (-0.01, 0.01) if q['kind'] == 'hole' else (0.0, 0.03) if q['kind'] == 'ramp' else (q['z0'], q['z1'])
            T.append(m(30 + i, Marker.CUBE, ((q['x0'] + q['x1']) / 2, (q['y0'] + q['y1']) / 2) if q else None, (q['x1'] - q['x0'], q['y1'] - q['y0'], zs[1] - zs[0]) if q else (.1, .1, .1),
                       (0.1, 0.1, 0.1) if q and q['kind'] == 'hole' else (0.6, 0.3, 0.8), sum(zs) / 2))
        cone = m(5, Marker.LINE_STRIP, (0, 0) if self.things else None, (0.02, 0.0, 0.0), (0.0, 0.8, 0.9), 0.02)
        e = [(0.331, 0.0475)] + [(0.331 + 2.0 * math.cos(a), 0.0475 + 2.0 * math.sin(a)) for a in np.linspace(-0.785, 0.785, 15)] + [(0.331, 0.0475)]
        cone.points = [Point(x=x + c * u - s * v, y=y + s * u + c * v, z=0.0) for u, v in e]
        T.append(cone)
        self.view.publish(MarkerArray(markers=[
            body, front, *T, *[m(10 + i, Marker.CUBE, b[i] if i < len(b) else None, (2 * b[i][2] if i < len(b) else 0.1,) * 2 + (0.4,), (1.0, 0.5, 0.0), 0.2)
                           for i in range(8)],
            m(3, Marker.CYLINDER, self.goal, (0.3, 0.3, 0.05), (0.1, 0.8, 0.2)),
            m(4, Marker.TEXT_VIEW_FACING, (x, y + 0.6), (0.2, 0.2, 0.2), (0.9, 0.1, 0.6), 0.5, f'{self.word}  {self.v:.2f} m/s')]))

    def gap(self):
        """Distance from the body's outline to the nearest box (0 = touching)."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = self.odom[0] + c * self.edge[:, 0] - s * self.edge[:, 1], self.odom[1] + s * self.edge[:, 0] + c * self.edge[:, 1]
        return min([float(np.hypot(np.maximum(abs(x - b[0]) - b[2], 0), np.maximum(abs(y - b[1]) - b[2], 0)).min()) for b in self.there()], default=9.0)

    def touches(self):
        """Any part of the body on a wall or the box?"""
        return bool(self.hit(*self.body()).any())

    def body(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return self.odom[0] + c * self.area[:, 0] - s * self.area[:, 1], self.odom[1] + s * self.area[:, 0] + c * self.area[:, 1]

    def wall_gap(self):
        """Distance from the body to the nearest wall cell of the map (cell centres: +- half a cell)."""
        x, y = self.body()
        i, j = np.floor((x - self.org[0]) / self.res).astype(int), np.floor((y - self.org[1]) / self.res).astype(int)
        h, w = self.occ.shape
        return float(self.dist[np.clip(h - 1 - j, 0, h - 1), np.clip(i, 0, w - 1)].min())


def main(folder, zones, *scen):
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))           # so that `finally` ends Nav2 and the manager
    d, name = pathlib.Path(folder).expanduser(), pathlib.Path(folder).name
    T = pathlib.Path(tempfile.mkdtemp(prefix='drive_sim_'))
    os.environ['NAV_SPOOL'], os.environ['ROS_LOG_DIR'] = str(T / 'spool'), str(T / 'log')
    os.environ.setdefault('ROVER_NAV2_CONFIG', str(SRC / 'rover_nav2/config'))      # a copy with other values can be tried
    os.environ['PYTHONPATH'] = f'{SRC}/rover_nav_manager:{SRC}/ground_hazard:' + os.environ.get('PYTHONPATH', '')
    m = yaml.safe_load(open(d / f'{name}.yaml'))
    for e in ('png', 'yaml'):
        (T / f'{name}.{e}').write_bytes((d / f'{name}.{e}').read_bytes())
    y = T / f'{name}.yaml'                       # exports from before 12-25 call unknown space free; OLD_YAML=1 keeps that: Start must be refused
    if not os.environ.get('OLD_YAML'):
        y.write_text(y.read_text().replace('free_thresh: 0.25', 'free_thresh: 0.10'))
    sha = revision.sha(T / f'{name}.png')
    (T / 'nogo.json').write_text(json.dumps({'map': name, 'map_sha256': sha, 'zones': json.load(open(zones))['zones'] if zones != '-' else []}))
    z = Zones.load(T / 'nogo.json')
    mask, meta, _ = nogo_mask.make(str(T), z)
    nogo_mask.save(str(T), mask, meta)
    (T / 'reloc.json').write_text(json.dumps({'accepted_revision': {'db_sha256': 'd' * 64, **revision.exported(str(T), name)}}))
    occ = np.array(Image.open(T / f'{name}.png').convert('L')) < 90
    if any('=' in a for a in scen):
        os.environ['ROVER_NAV2_GROUND'] = '1'
    ground = os.environ.get('ROVER_NAV2_GROUND') == '1'
    rclpy.init()
    r = Rover(name, occ, m['resolution'], m['origin'][:2])
    ex = SingleThreadedExecutor()
    for n in r.nodes():
        ex.add_node(n)

    def place(s):
        r.odom[:2], r.yaw, r.v, r.w, r.boxes, r.way, r.things = [s[0], s[1]], s[2], 0.0, 0.0, [], 0.0, []

    def thing(t):
        k, v = t.split('=')
        v = [float(a) for a in v.split(',')]
        return dict(kind='box' if k == 'thing' else k, x0=v[0], y0=v[1], x1=v[2], y1=v[3], **({'z0': v[4], 'z1': v[5]} if k == 'thing' else {'d': v[4]} if k == 'hole' else {'h': v[4]}))

    S, G = [], {}
    for a in scen:
        G[a.split(':')[0]] = [thing(t) for t in a.split(':') if '=' in t]
        f = [t for t in a.split(':') if '=' not in t]
        S.append((f[0], [float(v) for v in f[1].split(',')], [[float(v) for v in x.split(',')] for x in f[2].split(';')],
                  [x for x in f[3:] if ',' in x], next((x for x in f[3:] if x in ('blocked', 'safe')), '')))
    place(S[0][1])
    r.indoors()                                          # as in the house: no GPS, the wheels only after the operator's word
    procs = [subprocess.Popen(c, stdout=open(T / f'{n}.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True) for n, c in (
        ('nav2', ['ros2', 'launch', str(SRC / 'rover_nav2/launch/nav2_map_nav.launch.py'), f'map:={T}/{name}.yaml']),
        ('mgr', [sys.executable, '-c', 'from rover_nav_manager.node import main; main()', '--ros-args', '-p', f'spool:={T}/spool', '-p', f'map_name:={name}', '-p',
                 f'nogo_file:={T}/nogo.json', '-p', f'accepted_file:={T}/reloc.json', '-p', 'map_db_sha256:=' + 'd' * 64, *(['-p', 'max_speed:=' + os.environ['SPEED']] if os.environ.get('SPEED') else [])]),
        *([('ground', [sys.executable, '-c', 'from ground_hazard.ground_hazard_node import main; main()', '--ros-args', '--params-file', str(SRC / 'ground_hazard/config/ground_hazard.yaml')])] if ground else []))]
    spool = pathlib.Path.home() / 'codex-work/scripts/rover_map/nav_spool.py'

    def box(a):
        a, first, stay = (a.split('/') + ['', ''])[:3]
        end, _, after = a.partition('@')
        end = [float(v) for v in end.split(',')]
        at = [*map(float, first.split(',')), end[2]] if first else None if after else list(end)
        return {'end': end, 'after': float(after or 0), 'at': at, 'home': list(at or end), 't': 0.0, 'stay': float(stay) if stay else None}

    def spin(s, until=lambda: False):
        end = time.monotonic() + s
        while time.monotonic() < end and not until():
            for _ in range(10):
                ex.spin_once(timeout_sec=0.002)
            (T / 'spool/keepalive').write_text(open('/proc/uptime').read().split()[0]) if (T / 'spool').exists() else None

    def status():
        try:
            return json.loads((T / 'spool/status.json').read_text())
        except (OSError, ValueError):
            return {}

    def cmd(**k):
        p = subprocess.Popen([sys.executable, str(spool), 'cmd', json.dumps(k)], stdout=subprocess.PIPE, text=True)
        spin(15, lambda: p.poll() is not None)
        return json.loads(p.stdout.read() or '{}')

    bad, top = 0, float(os.environ.get('SPEED') or Limits().max_speed)
    try:
        up = lambda: 'Managed nodes are active' in (T / 'nav2.log').read_text()
        spin(60, up)
        spin(4)
        for n, s, goals, boxes, want in itertools.cycle(S) if os.environ.get('VIEW') else S:
            g = goals[-1]
            r.goal, r.word = g, n
            r.nav, r.arm = 4, 1
            if ground:                                   # a jump empties the ground memory: the scenario before had other holes
                place([s[0] + 3.0, s[1], s[2]])
                spin(1)
            place(s)
            r.things = G[n]
            spin(4)
            steps = [{'x': a[0], 'y': a[1]} for a in goals]
            loaded = cmd(cmd='load', kind='goto', goal=steps[0]) if len(steps) == 1 else cmd(cmd='load', kind='mission', steps=steps)
            word = cmd(cmd='floor', plan_id=loaded.get('plan_id'), on_floor=True)
            spin(2)
            r.nav, r.arm = 23, 2
            spin(1)
            r.boxes = [box(a) for a in boxes]
            spin(3)                                      # what stands there is seen before Start
            r.track, r.vmax, r.back, r.closest, r.spun, wall = [], 0.0, False, 9.0, 0.0, [9.0]
            hit, zone, st, reached, r.fell = [], [], status(), [0], []
            ans = cmd(cmd='start', plan_id=(st.get('plan') or {}).get('plan_id') or 'none', stop_seq=st.get('stop_seq'), epoch=st['position']['epoch'],
                      sha256=st['position']['reference_id'])
            t0 = time.monotonic()
            over = lambda: status().get('state') not in ('running', 'loaded', 'waiting_start') or status().get('reason') not in (None, '')

            def look():
                r.closest, wall[0] = min(r.closest, r.gap()), min(wall[0], r.wall_gap())
                bad_zone = z.body_in((r.odom[0], r.odom[1], r.yaw))
                if bad_zone:
                    zone.append((bad_zone, round(r.odom[0], 2), round(r.odom[1], 2)))
                if reached[0] < len(goals) and math.dist(goals[reached[0]], r.odom[:2]) <= 0.45:      # in this order
                    reached[0] += 1
                r.fell += [k for k in r.falls() if k not in r.fell]
                if r.touches():
                    hit.append((round(r.odom[0], 2), round(r.odom[1], 2)))

            def done():
                look()
                return time.monotonic() - t0 > 2 and over()
            long = sum(math.dist(a, b) for a, b in zip([s[:2], *goals], goals))
            spin(60 + 3 * long / top, done)
            st = status()
            spin(1, look)                                # let it come to rest; look() returns None: watched to the end
            off = math.dist(r.odom[:2], g)
            way = sum(math.dist(a[:2], b[:2]) for a, b in zip(r.track, r.track[1:]))
            missed = goals[reached[0]:]
            turned = sum(math.remainder(b[2] - a[2], math.tau) for a, b in zip(r.track, r.track[1:]))
            ok = loaded.get('ok') and word.get('ok') and ans.get('ok') and not hit and not r.fell and not r.back and r.vmax <= top + 0.01 and not zone and r.v < 0.02 and (
                r.way > 0.3 if want == 'safe' else off > 0.5 if want else off < 0.45 and not missed and st.get('state') == 'done')
            bad += not ok
            print('PASS' if ok else 'FAIL', n, f'{time.monotonic() - t0:.0f} s, {way:.1f} m driven, turned {math.degrees(turned):.0f} deg, missed {missed or "nothing"}, {off:.2f} m from the goal, top {r.vmax:.2f} m/s,'
                  f'{" OVER A " + " ".join(r.fell).upper() if r.fell else ""}'
                  f' on the spot {math.degrees(r.spun):.0f} deg, wall gap {wall[0]:.2f} m, box gap {r.closest:.2f} m,'
                  f' touched {hit[:2] or "nothing"}, no-go {zone[:2] or "never"}, state {st.get("state")} {st.get("reason")}, start {ans.get("ok")} {ans.get("error", "")} {ans.get("reason", "")}',
                  'track', r.track[::20], flush=True)
            r.word = f'{n}: {"arrived" if off < 0.45 else "stopped"}'
            cmd(cmd='cancel')
            if os.environ.get('VIEW'):
                spin(6)
    finally:
        for p in procs:
            os.killpg(p.pid, signal.SIGINT)
        time.sleep(4)
        for p in procs:
            try:
                os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
    print('logs', T)
    return bad


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
