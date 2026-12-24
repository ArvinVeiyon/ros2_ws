#!/usr/bin/env python3
"""Watcher of live_match.sh: judges the live matches with rover_nav_manager's own rules (LocMonitor)."""
import bisect
import csv
import math
import os
import sys
import time
from collections import OrderedDict, deque

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rtabmap_msgs.msg import Info

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../src/rover_nav_manager'))
from rover_nav_manager.localisation import LocMonitor, apart, carry  # noqa: E402


def se2(p):
    q = p.orientation
    return p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


rclpy.init()
n = rclpy.create_node('live_match')
mon, odom, poses, hits = LocMonitor(), deque(maxlen=1500), OrderedDict(), OrderedDict()
t0, dur = None, float(sys.argv[1])
s = dict(frames=0, matches=0, after=0, first=None, localised=None, gap=0.0, last=None, lost=[], losses=0, driven=0.0, late=0.0)
out = csv.writer(open(sys.argv[2], 'w'))
out.writerow('t stamp match x y yaw problem losses'.split())


hit_log = csv.writer(open(sys.argv[2].replace('.csv', '_matches.csv'), 'w'))      # every accepted match
hit_log.writerow('stamp x y yaw odom_x odom_y odom_yaw step_m step_deg'.split())
prev = None


def on_odom(m):
    p = se2(m.pose.pose)
    if odom:
        d = math.hypot(p[0] - odom[-1][1][0], p[1] - odom[-1][1][1])
        s['driven'] += d if d < 0.2 else 0.0
    odom.append((stamp(m), p))


def pair(st):
    global prev
    if st in hits and st in poses and odom:
        i = min(bisect.bisect_left([o[0] for o in odom], st), len(odom) - 1)
        if abs(odom[i][0] - st) < 0.1:
            p, o = poses[st], odom[i][1]
            mon.on_match(hits.pop(st), st, p, o)
            d, a = apart(p, carry(prev[0], prev[1], o)) if prev else (0.0, 0.0)    # vs the previous match + odometry
            prev = (p, o)
            s['step'] = (d, math.degrees(a))
            hit_log.writerow([st, *p, *o, round(d, 3), round(math.degrees(a), 1)])


def on_pose(m):
    poses[stamp(m)] = se2(m.pose.pose)
    pair(stamp(m))
    while len(poses) > 50:
        poses.popitem(last=False)


def on_info(m):
    global t0
    now, st = time.monotonic(), stamp(m)
    t0 = t0 or now
    if not mon.on_info(now, st, m.ref_id):
        return
    s['frames'] += 1
    s['late'] = max(s['late'], time.time() - st)
    ok = m.loop_closure_id > 0 or m.proximity_detection_id > 0
    if ok:
        s['first'] = s['first'] if s['first'] is not None else now - t0
        s['matches'] += 1
        s['gap'] = max(s['gap'], now - s['last']) if s['last'] else 0.0
        s['last'] = now
        hits[st] = now
        pair(st)
    s['after'] += s['first'] is not None


n.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
n.create_subscription(PoseWithCovarianceStamped, '/localization_pose', on_pose, 10)
n.create_subscription(Info, '/info', on_info, 10)
shown, begin = 0.0, time.monotonic()
try:
    while time.monotonic() - begin < 60 if t0 is None else time.monotonic() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)
        now = time.monotonic()
        if t0 is None:
            continue
        for st in list(hits):
            pair(st)
        here = mon.ref[0] if mon.ref else None
        prob = mon.problem(now, here, mon.ref[1] if mon.ref else None)
        if prob is None and s['localised'] is None:
            s['localised'] = now - t0
        if mon.losses != s['losses']:
            s['losses'] = mon.losses
            s['lost'].append((round(now - t0, 1), mon.lost_reason))
            print(f'{now - t0:6.1f} s  >>> LOST: {mon.lost_reason}  (step %.2f m, %.0f deg)' % s.get('step', (0, 0)), flush=True)
        if now - shown > 3:
            shown = now
            pose = 'x %.2f  y %.2f  yaw %.0f deg' % (here[0], here[1], math.degrees(here[2])) if here else 'unknown'
            print(f'{now - t0:6.1f} s  {prob or "LOCALISED":18} matches {s["matches"]}/{s["frames"]}  {pose}  driven {s["driven"]:.1f} m',
                  flush=True)
            out.writerow([round(now - t0, 2), odom[-1][0] if odom else '', s['matches'], *(here or ('', '', '')), prob or '', mon.losses])
except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
    pass
if not s['frames']:
    sys.exit('RESULT: RTAB-Map gave no frames (camera, /scan_lidar and /odom running?)')
f = lambda v: 'never' if v is None else f'{v:.1f} s'                                          # noqa: E731
print(f'RESULT: matched {s["matches"]}/{s["after"]} after the first match | first match {f(s["first"])}, localised {f(s["localised"])} | '
      f'longest gap {s["gap"]:.1f} s | frame delay max {s["late"]:.1f} s | driven {s["driven"]:.1f} m | lost: {s["lost"] or "never"}')
