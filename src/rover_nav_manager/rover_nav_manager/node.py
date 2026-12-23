#!/usr/bin/env python3
"""rover_nav_manager: runs the unified AutoNav command family on ROZ-NAV2 (core.py holds the rules).

Interface = a file spool in ~/.nav_manager (rover-map on the companion reaches it over SSH; no rclpy
start-up per poll):
  cmd/<id>.json    {"cmd": "goto"|"mission"|"cancel"|"plan", ...}   written atomically by the client
  reply/<id>.json  the answer                                         written atomically here
  status.json      core.status() + stamp, rewritten at 2 Hz
  keepalive        touched by every nav-status poll; its age is the link keep-alive

Nav2: navigate_to_pose (one goal per step) and compute_path_to_pose (plan-preview), map frame
(nav2_map_nav.launch.py). Speed cap via /speed_limit (DWB reads max_vel_x only at start-up).
⛔ Never arms, never changes a parameter. Desk step 1 (2026-12-24): not a service yet.
"""

import json
import math
import os
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from .core import Inputs, Limits, NavCore

PLAN_MAX_POINTS = 200
# From the message itself (Jazzy numbers them 200-208), so a Nav2 update cannot silently shift them.
NAV2_PLAN_ERRORS = {getattr(ComputePathToPose.Result, n): n for n in dir(ComputePathToPose.Result)
                    if n.isupper() and isinstance(getattr(ComputePathToPose.Result, n), int)}


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def write_atomic(path, obj):
    tmp = path.with_name('.' + path.name + '.tmp')
    tmp.write_text(json.dumps(obj, separators=(',', ':')))
    os.replace(tmp, path)


class NavManager(Node):
    def __init__(self):
        super().__init__('rover_nav_manager')
        lim = Limits()
        p = {k: self.declare_parameter(k, getattr(lim, k)).value for k in vars(lim)}
        # Name of the map nav2_map_nav loaded (rover-map refuses goals for any other map).
        self.core = NavCore(Limits(**p), map_name=self.declare_parameter('map_name', '').value or None)
        self.autonav_state = self.declare_parameter('autonav_nav_state', VehicleStatus.NAVIGATION_STATE_EXTERNAL1).value
        self.spool = Path(os.path.expanduser(self.declare_parameter('spool', '~/.nav_manager').value))
        for d in ('cmd', 'reply'):
            (self.spool / d).mkdir(parents=True, exist_ok=True)
        (self.spool / 'keepalive').touch()

        self.vs = None
        self.vs_t = -math.inf
        self.eph = None
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vs, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos,
                                 qos_profile_sensor_data)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.goal_handle = None
        self.goal_gen = 0                   # results of replaced goals are dropped
        self.create_timer(0.1, self.tick)
        self.create_timer(0.5, self.write_status)
        self.get_logger().info(f'nav manager up, spool {self.spool}, limits {vars(self.core.limits)}')

    # ------------------------------------------------------------ inputs
    def mono(self):
        return time.monotonic()

    def on_vs(self, m):
        self.vs, self.vs_t = m, self.mono()

    def on_lpos(self, m):
        self.eph = float(m.eph) if math.isfinite(m.eph) else None

    def inputs(self):
        pose, age = None, math.inf
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
            q = t.transform.rotation
            pose = (t.transform.translation.x, t.transform.translation.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            st = Time.from_msg(t.header.stamp)
            age = 0.0 if st.nanoseconds == 0 else (self.get_clock().now() - st).nanoseconds * 1e-9
        except Exception:
            pass
        try:
            poll_age = time.time() - (self.spool / 'keepalive').stat().st_mtime
        except OSError:
            poll_age = math.inf
        vs = self.vs
        return Inputs(px4_autonav=bool(vs and vs.nav_state == self.autonav_state),
                      px4_armed=bool(vs and vs.arming_state == VehicleStatus.ARMING_STATE_ARMED),
                      px4_age_s=self.mono() - self.vs_t, pose=pose, pose_age_s=age, eph=self.eph,
                      poll_age_s=poll_age)

    # ------------------------------------------------------------ loop
    def tick(self):
        inp = self.inputs()
        self.run(self.core.tick(self.mono(), inp))
        for f in sorted((self.spool / 'cmd').glob('*.json')):
            try:
                req = json.loads(f.read_text())
            except (OSError, ValueError):
                req = None
            f.unlink(missing_ok=True)
            rid = f.stem
            if req is None:
                self.reply(rid, {'ok': False, 'error': 'unreadable command'})
            else:
                self.handle_cmd(rid, req, inp)

    def handle_cmd(self, rid, req, inp):
        (self.spool / 'keepalive').touch()          # a command proves the link too
        cmd = req.get('cmd')
        now = self.mono()
        if cmd in ('goto', 'mission'):
            steps = [req.get('goal')] if cmd == 'goto' else req.get('steps')
            r, actions = self.core.start(cmd, steps, now, inp, name=req.get('name'))
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'cancel':
            r, actions = self.core.cancel(req.get('reason', 'cancelled'))
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'plan':
            self.plan(rid, req, inp)
        else:
            self.reply(rid, {'ok': False, 'error': f'unknown cmd {cmd!r}'})
        self.write_status()                         # status.json reflects the command at once

    def reply(self, rid, obj):
        write_atomic(self.spool / 'reply' / f'{rid}.json', obj)

    def write_status(self):
        write_atomic(self.spool / 'status.json', {**self.core.status(self.mono()), 'stamp_utc': time.time()})

    # ------------------------------------------------------------ actions
    def run(self, actions):
        for a in actions:
            if a[0] == 'speed_limit':
                self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=float(a[1])))
            elif a[0] == 'send_goal':
                self.send_goal(*a[1:])
            elif a[0] == 'cancel':
                self.cancel_goal()

    def pose_msg(self, x, y, yaw):
        if yaw is None:                             # face along the leg; heading is not checked anyway
            cur = self.core.last.pose
            yaw = math.atan2(y - cur[1], x - cur[0]) if cur else 0.0
        m = PoseStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = yaw_q(yaw)
        return m

    def send_goal(self, x, y, yaw):
        self.goal_gen += 1
        gen = self.goal_gen
        if not self.nav.server_is_ready():
            self.core.nav_result(False, self.mono(), code='nav2_not_ready')
            return
        fut = self.nav.send_goal_async(NavigateToPose.Goal(pose=self.pose_msg(x, y, yaw)),
                                       feedback_callback=lambda fb: gen == self.goal_gen and
                                       self.core.nav_feedback(fb.feedback.distance_remaining))
        fut.add_done_callback(lambda f: self.on_accept(f, gen))

    def on_accept(self, fut, gen):
        gh = fut.result()
        if gen != self.goal_gen:                     # replaced or cancelled meanwhile
            if gh.accepted:
                gh.cancel_goal_async()
            return
        if not gh.accepted:
            self.core.nav_result(False, self.mono(), code='goal_rejected')
            return
        self.goal_handle = gh
        gh.get_result_async().add_done_callback(lambda f: self.on_result(f, gen))

    def on_result(self, fut, gen):
        if gen != self.goal_gen:
            return
        res = fut.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED
        code = None if ok else (getattr(res.result, 'error_code', None) or f'status_{res.status}')
        self.run(self.core.nav_result(ok, self.mono(), code=code))

    def cancel_goal(self):
        self.goal_gen += 1                           # drop any in-flight accept/result
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    # ------------------------------------------------------------ plan-preview
    def plan(self, rid, req, inp):
        g = req.get('goal') or {}
        if not all(isinstance(g.get(k), (int, float)) for k in ('x', 'y')):
            self.reply(rid, {'ok': False, 'error': 'goal needs x, y (map metres)'})
            return
        if not self.planner.server_is_ready():
            self.reply(rid, {'ok': False, 'error': 'planner not ready (is nav2_map_nav running?)'})
            return
        goal = ComputePathToPose.Goal(goal=self.pose_msg(g['x'], g['y'], g.get('yaw')))
        s = req.get('start')
        if s:
            goal.start, goal.use_start = self.pose_msg(s['x'], s['y'], s.get('yaw')), True
        elif inp.pose is None:
            self.reply(rid, {'ok': False, 'error': 'no start: not localised and no "start" given'})
            return
        fut = self.planner.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_plan_accept(f, rid))

    def on_plan_accept(self, fut, rid):
        gh = fut.result()
        if not gh.accepted:
            self.reply(rid, {'ok': False, 'error': 'planner rejected the request'})
            return
        gh.get_result_async().add_done_callback(lambda f: self.on_plan(f, rid))

    def on_plan(self, fut, rid):
        res = fut.result()
        poses = [(p.pose.position.x, p.pose.position.y) for p in res.result.path.poses]
        code = int(getattr(res.result, 'error_code', 0))
        if res.status != GoalStatus.STATUS_SUCCEEDED or not poses:
            self.reply(rid, {'ok': True, 'path': None, 'reason': NAV2_PLAN_ERRORS.get(code, f'code_{code}'),
                             'error_code': code})
            return
        length = sum(math.dist(a, b) for a, b in zip(poses, poses[1:]))
        step = max(1, math.ceil(len(poses) / PLAN_MAX_POINTS))
        pts = poses[::step] + ([poses[-1]] if (len(poses) - 1) % step else [])
        self.reply(rid, {'ok': True, 'frame': 'map', 'length_m': round(length, 2),
                         'path': [[round(x, 3), round(y, 3)] for x, y in pts], 'reason': None})


def main():
    rclpy.init()
    n = NavManager()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
