#!/usr/bin/env python3
"""OFFLINE: the REAL Nav2 on a real map export with its no-go zones (domain 42). ~1 min.

    test/offline/nogo_test.py [map export dir] [x0 y0 x1 y1]     default: Indoor_House_nocrop, start room -> small room

Plans to and around the zones, reads both costmaps, and drives a simulated rover whose /cmd_vel is obeyed."""
import json
import math
import os
import shutil
import pathlib
import signal
import subprocess
import sys
import tempfile
import threading
import time

os.environ.update(ROS_DOMAIN_ID='42', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
import rclpy                                                                    # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist              # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry                                # noqa: E402
from nav2_msgs.action import ComputePathToPose, NavigateToPose                  # noqa: E402
from rclpy.action import ActionClient                                           # noqa: E402
from rclpy.executors import MultiThreadedExecutor                               # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile                              # noqa: E402
from rover_nav_manager.nogo import Zones, distance, seg_dist                            # noqa: E402
from rover_nav_manager.unknown import Unknown                                   # noqa: E402
from tf2_ros import TransformBroadcaster                                        # noqa: E402

d = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/map_export/Indoor_House_nocrop')
x0, y0, x1, y1 = map(float, sys.argv[2:6]) if len(sys.argv) > 5 else (1.6, -2.3, -0.5, -2.4)      # large room: Terra has no route through the doorway
Z = Zones.load(d + '/nogo.json')
W = tempfile.mkdtemp(prefix='nogo_test_')
# Nav2 as in THIS checkout (not the installed one), on a copy of the export as it is written now, with a fresh mask.
SRC = pathlib.Path(__file__).resolve().parents[3]
sys.path.insert(0, str(SRC.parent / 'tools'))
import nogo_mask                                                                # noqa: E402
os.environ['ROVER_NAV2_CONFIG'] = str(SRC / 'rover_nav2/config')
name = os.path.basename(os.path.normpath(d))
shutil.copytree(d, f'{W}/{name}')
d = f'{W}/{name}'
y = pathlib.Path(f'{d}/{name}.yaml')
y.write_text(y.read_text().replace('free_thresh: 0.25', 'free_thresh: 0.10'))
nogo_mask.save(d, *nogo_mask.make(d, Z)[:2])
fails, grids, pose, vel, trail = [], {}, [x0, y0, math.atan2(y1 - y0, x1 - x0)], [0.0, 0.0, 0.0], []


def check(what, ok, extra=''):
    print(('  ok    ' if ok else '  FAIL  ') + what + (f'   {extra}' if extra else ''), flush=True)
    if not ok:
        fails.append(what)


rclpy.init()
n = rclpy.create_node('fake_rover')
tf, odom = TransformBroadcaster(n), n.create_publisher(Odometry, '/odom', 10)


def on_cmd(m):
    vel[:] = [m.linear.x, m.angular.z, time.monotonic()]


def step():
    v, w, t = vel
    if time.monotonic() - t > 0.5:
        v = w = 0.0
    pose[2] += w * 0.02
    pose[0] += v * math.cos(pose[2]) * 0.02
    pose[1] += v * math.sin(pose[2]) * 0.02
    trail.append(tuple(pose))
    now, out = n.get_clock().now().to_msg(), []
    for p, c, (x, y, a) in (('map', 'odom', (0.0, 0.0, 0.0)), ('odom', 'base_link', pose)):
        t = TransformStamped()
        t.header.stamp, t.header.frame_id, t.child_frame_id = now, p, c
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation.z, t.transform.rotation.w = math.sin(a / 2), math.cos(a / 2)
        out.append(t)
    tf.sendTransform(out)
    o = Odometry()
    o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_link'
    o.pose.pose.position.x, o.pose.pose.position.y = pose[0], pose[1]
    o.pose.pose.orientation = out[1].transform.rotation
    o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
    odom.publish(o)


n.create_timer(0.02, step)
n.create_subscription(Twist, '/cmd_vel', on_cmd, 10)
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
for k in ('global', 'local'):
    n.create_subscription(OccupancyGrid, f'/{k}_costmap/costmap', lambda m, k=k: grids.__setitem__(k, m), q)
ex = MultiThreadedExecutor(4)
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
log = open(W + '/nav2.log', 'w')
nav = subprocess.Popen(['ros2', 'launch', str(SRC / 'rover_nav2/launch/nav2_map_nav.launch.py'), f'map:={d}/{name}.yaml'], stdout=log,
                       stderr=log, start_new_session=True)


def goal_pose(x, y):
    p = PoseStamped()
    p.header.frame_id, p.pose.position.x, p.pose.position.y, p.pose.orientation.w = 'map', float(x), float(y), 1.0
    return p


def call(client, goal, t):
    f = client.send_goal_async(goal)
    end = time.monotonic() + t
    while not f.done() and time.monotonic() < end:
        time.sleep(0.02)
    if not f.done() or not f.result().accepted:
        return None
    r = f.result().get_result_async()
    while not r.done() and time.monotonic() < end:
        time.sleep(0.02)
    if not r.done():
        f.result().cancel_goal_async()
        return None
    return r.result()


def plan(x, y):
    r = call(planner, ComputePathToPose.Goal(goal=goal_pose(x, y)), 10)
    return [(p.pose.position.x, p.pose.position.y) for p in r.result.path.poses] if r else None


def clearance(pts):
    return min(distance(p[:2], poly) for p in pts for _, poly in Z.zones)


try:
    end = time.monotonic() + 60
    while time.monotonic() < end and 'Managed nodes are active' not in open(W + '/nav2.log').read():
        time.sleep(0.3)
    check('Nav2 comes up with the zones', 'Managed nodes are active' in open(W + '/nav2.log').read())
    planner, driver = (ActionClient(n, a, s) for a, s in ((ComputePathToPose, 'compute_path_to_pose'),
                                                          (NavigateToPose, 'navigate_to_pose')))
    planner.wait_for_server(10)
    time.sleep(3)
    g = grids.get('global')
    check('the planner costmap blocks every zone', bool(g) and Z.active_in(g.info, g.data))
    u = Unknown(y.read_text(), open(f'{d}/{name}.png', 'rb').read())
    check('never-mapped space is closed for the planner', bool(g) and u.passable(g.info, g.data) == 0, str(g and u.passable(g.info, g.data)))
    for i, poly in Z.zones:
        c = [sum(p[k] for p in poly) / len(poly) for k in (0, 1)]
        check(f'no route into zone {i}', not plan(*c))
    p = plan(x1, y1)
    check('route to the test goal', bool(p), f'{len(p or [])} points')
    check('  its centre line keeps the body (0.225 m) out of every zone', bool(p) and clearance(p) > 0.225,
          f'closest {clearance(p):.2f} m' if p else '')
    near = [(-1.35, -2.45)] if name == 'Indoor_House_nocrop' else []
    for x, y in near:
        pn = plan(x, y)
        check(f'route to 0.55 m before the balcony zone ({x}, {y}) stays out', not pn or clearance(pn) > 0.225,
              f'closest {clearance(pn):.2f} m' if pn else 'no route')
    # Drive towards the glass across the large room (the doorway is a question of its own, not of the zones).
    if near:
        pose[:], (x1, y1) = [1.6, -2.3, math.pi], (-0.5, -2.4)
        time.sleep(3)
    trail.clear()
    r = call(driver, NavigateToPose.Goal(pose=goal_pose(x1, y1)), 45)
    check('simulated drive reaches the goal', bool(r) and r.status == 4, f'at {pose[0]:.2f}, {pose[1]:.2f}')
    check('  body never in a zone', not any(Z.body_in(t) for t in trail[::5]), f'closest centre {clearance(trail[::5]):.2f} m')
    if near:
        trail.clear()                           # a goal hard against the zone: may fail, must not enter
        call(driver, NavigateToPose.Goal(pose=goal_pose(*near[0])), 12)
        check('goal hard against the balcony zone: body never in it', not any(Z.body_in(t) for t in trail[::5]),
              f'closest centre {clearance(trail[::5]):.2f} m')
        # Does the CONTROLLER see the wall? Without sensors Nav2 redraws only around the rover, so judge its
        # reach: every zone cell within 0.85 m of the centre (nose 0.345 + 0.5 m = more than DWB looks ahead).
        for x in (-1.2, -1.4, -1.55):
            pose[:] = [x, -2.45, math.pi]
            time.sleep(2)
            g, poly = grids['local'], dict(Z.zones)['C']
            r0, gx, gy = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y
            v = [g.data[b * g.info.width + a] for a in range(g.info.width) for b in range(g.info.height)
                 for c in [(gx + (a + .5) * r0, gy + (b + .5) * r0)]
                 if math.dist(c, pose[:2]) < 0.85 and distance(c, poly) == 0 and
                 min(seg_dist(c, p, q) for p, q in zip(poly, poly[1:] + poly[:1])) > r0]
            check(f'controller sees the balcony wall from x {x}', len(v) >= 10 and min(v) == 100, f'{len(v)} cells')
finally:
    os.killpg(nav.pid, signal.SIGINT)
    try:
        nav.wait(10)
    except subprocess.TimeoutExpired:
        os.killpg(nav.pid, signal.SIGKILL)
print(f'{len(fails)} FAILED {fails}  ({W}/nav2.log)' if fails else 'ALL PASSED', flush=True)
json.dump(trail[::5], open(W + '/trail.json', 'w'))
print('trail', W + '/trail.json', flush=True)
os._exit(len(fails))
