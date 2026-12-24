#!/usr/bin/env python3
"""rover_nav_manager: runs the unified AutoNav command family on ROZ-NAV2 (core.py holds the rules).

Interface = a file spool in ~/.nav_manager (rover-map on the companion reaches it over SSH; no rclpy
start-up per poll):
  cmd/<ns>_<id>.json  {"cmd": "load"|"start"|"stop"|"cancel"|"plan", ...}  written atomically by nav_spool.py;
                      names start with time.time_ns() so sorting = arrival order (a cancel is never
                      overtaken by an older goto); older than CMD_MAX_AGE_S => dropped, not executed
  reply/<id>.json     the answer, written atomically; abandoned replies are deleted after REPLY_MAX_AGE_S
  status.json         core.status() + stamp, rewritten at 2 Hz and after every command
  keepalive           touched ONLY by nav-status polls; a CHANGE of its mtime renews the lease
                      (measured on this node's monotonic clock, so a wall-clock step cannot fake it)

Nav2: navigate_to_pose (one goal per step) and compute_path_to_pose (plan-preview), map frame
(nav2_map_nav.launch.py). Speed cap via /speed_limit, re-sent at 1 Hz while a job is active (never 0:
0 means "no limit" to Nav2).

Motion permit (Codex review 2026-12-24, critical #1): /nav_manager/motion_permit (std_msgs/Header) at
10 Hz ONLY while a leg is being driven. autonav_mode (require_motion_permit:=true) zeroes /cmd_vel when
the permit is older than its timeout, so a dead manager, a lost cancel or an orphaned Nav2 goal still
stops the wheels. Cancelling the Nav2 goal is the polite stop; the permit is the one that is guaranteed.

Localisation freshness = /localization_pose (RTAB-Map publishes it every processed frame) + TF
map->base_link for the value. Freshness only proves RTAB-Map processes frames, so `localised` also needs a
recent ACCEPTED closure from its /info (loop_closure_id or proximity_detection_id > 0). The fix is forgotten
when RTAB-Map restarts (ref_id or stamp goes back). No /info => never localised => no Start.
⛔ Never arms, never changes a parameter.
"""

import json
import math
import os
import time
import traceback
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from px4_msgs.msg import VehicleLocalPosition, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rtabmap_msgs.msg import Info
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener

from .core import Inputs, Limits, NavCore, finite

PLAN_MAX_POINTS = 200
CMD_MAX_AGE_S = 5.0
REPLY_MAX_AGE_S = 60.0
CMDS_PER_TICK = 10
EPH_MAX_AGE_S = 1.0
# From the message itself (Jazzy numbers them 200-208), so a Nav2 update cannot silently shift them.
NAV2_PLAN_ERRORS = {getattr(ComputePathToPose.Result, n): n for n in dir(ComputePathToPose.Result)
                    if n.isupper() and isinstance(getattr(ComputePathToPose.Result, n), int)}


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def write_atomic(path, obj):
    tmp = path.with_name('.' + path.name + '.tmp')
    tmp.write_text(json.dumps(obj, separators=(',', ':')))
    os.replace(tmp, path)


def xy_ok(d):
    return isinstance(d, dict) and finite(d.get('x')) and finite(d.get('y')) and \
        (d.get('yaw') is None or finite(d['yaw']))


class NavManager(Node):
    def __init__(self):
        super().__init__('rover_nav_manager')
        lim = Limits()
        p = {k: self.declare_parameter(k, getattr(lim, k)).value for k in vars(lim)}
        # Name of the map nav2_map_nav loaded (rover-map refuses goals for any other map).
        self.core = NavCore(Limits(**p), map_name=self.declare_parameter('map_name', '').value or None)
        self.autonav_state = self.declare_parameter('autonav_nav_state', VehicleStatus.NAVIGATION_STATE_EXTERNAL1).value
        self.spool = Path(os.path.expanduser(self.declare_parameter('spool', '~/.nav_manager').value))
        # Offline tests only: accept a static (stamp 0) map->base_link and no /localization_pose.
        self.allow_static_tf = self.declare_parameter('allow_static_tf', False).value
        for d in ('cmd', 'reply'):
            (self.spool / d).mkdir(parents=True, exist_ok=True)
        for f in (self.spool / 'cmd').iterdir():    # nothing queued before a restart may execute
            f.unlink(missing_ok=True)
        (self.spool / 'keepalive').touch()
        self.ka_mtime = (self.spool / 'keepalive').stat().st_mtime
        self.ka_seen = -math.inf                    # monotonic time of the last poll actually observed

        self.vs, self.vs_t, self.exit_latched = None, -math.inf, False
        self.eph, self.eph_t = None, -math.inf
        self.loc_t = -math.inf
        self.fix_t = -math.inf                      # monotonic time of the last accepted map match
        self.info_ref, self.info_stamp = None, None
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vs, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_loc, 10)
        self.create_subscription(Info, self.declare_parameter('info_topic', '/info').value, self.on_info, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.permit_pub = self.create_publisher(Header, '/nav_manager/motion_permit', 1)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.handles = {}                           # gen -> accepted goal handle, until terminal
        self.goal_gen = 0                           # results of replaced goals are dropped
        self.create_timer(0.1, self.guarded(self.tick))
        self.create_timer(0.5, self.guarded(self.write_status))
        self.create_timer(1.0, self.guarded(self.refresh_speed_limit))
        self.get_logger().info(f'nav manager up, spool {self.spool}, limits {vars(self.core.limits)}')

    # ------------------------------------------------------------ containment
    def guarded(self, fn):
        """Any exception => cancel every goal and abort the job. The manager must never die silently
        while Nav2 drives (and if it dies anyway, the motion permit expires)."""
        def wrapper(*a, **kw):
            try:
                return fn(*a, **kw)
            except Exception:
                self.get_logger().error('manager error, stopping:\n' + traceback.format_exc())
                try:
                    self.run(self.core.cancel('manager_error')[1])
                except Exception:
                    pass
        return wrapper

    # ------------------------------------------------------------ inputs
    def mono(self):
        return time.monotonic()

    def on_vs(self, m):
        self.vs, self.vs_t = m, self.mono()
        # Latch every exit the moment it is seen: an exit + re-entry between two ticks must still end the job.
        if m.nav_state != self.autonav_state or m.arming_state != VehicleStatus.ARMING_STATE_ARMED:
            self.exit_latched = True

    def on_lpos(self, m):
        if math.isfinite(m.eph):
            self.eph, self.eph_t = float(m.eph), self.mono()

    def on_loc(self, m):
        self.loc_t = self.mono()

    def on_info(self, m):
        st = Time.from_msg(m.header.stamp).nanoseconds
        if self.info_ref is not None and (m.ref_id < self.info_ref or st < self.info_stamp):
            self.fix_t = -math.inf                  # RTAB-Map restarted: the old match says nothing
        self.info_ref, self.info_stamp = m.ref_id, st
        if m.loop_closure_id > 0 or m.proximity_detection_id > 0:
            lag = (self.get_clock().now().nanoseconds - st) * 1e-9
            if lag >= -0.2:                         # future stamp = invalid; a late frame is an OLD fix
                self.fix_t = max(self.fix_t, self.mono() - max(0.0, lag))

    def inputs(self):
        now = self.mono()
        pose, age = None, math.inf
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
            q = t.transform.rotation
            pose = (t.transform.translation.x, t.transform.translation.y,
                    math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            st = Time.from_msg(t.header.stamp)
            if st.nanoseconds == 0:
                age = 0.0 if self.allow_static_tf else math.inf          # static TF is not localisation
            else:
                tf_age = (self.get_clock().now() - st).nanoseconds * 1e-9
                age = math.inf if tf_age < -0.2 else max(0.0, tf_age)    # future stamp = invalid
            if not self.allow_static_tf:
                age = max(age, now - self.loc_t)                         # RTAB-Map must be localising
        except Exception:
            pass
        try:
            m = (self.spool / 'keepalive').stat().st_mtime
            if m != self.ka_mtime:
                self.ka_mtime, self.ka_seen = m, now
        except OSError:
            pass
        vs = self.vs
        latched, self.exit_latched = self.exit_latched, False
        return Inputs(px4_autonav=bool(vs and vs.nav_state == self.autonav_state) and not latched,
                      px4_armed=bool(vs and vs.arming_state == VehicleStatus.ARMING_STATE_ARMED) and not latched,
                      px4_age_s=now - self.vs_t, pose=pose, pose_age_s=age,
                      fix_age_s=now - self.fix_t,
                      eph=self.eph if now - self.eph_t <= EPH_MAX_AGE_S else None,
                      poll_age_s=now - self.ka_seen)

    # ------------------------------------------------------------ loop
    def tick(self):
        inp = self.inputs()
        self.run(self.core.tick(self.mono(), inp))
        if self.core.motion_permitted():
            self.permit_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id='permit'))
        now_wall = time.time()
        cmds = sorted((self.spool / 'cmd').glob('*.json'))
        for f in cmds[:CMDS_PER_TICK]:
            try:
                age = now_wall - f.stat().st_mtime
                req = json.loads(f.read_text())
            except (OSError, ValueError):
                age, req = 0.0, None
            f.unlink(missing_ok=True)
            rid = f.stem.split('_', 1)[-1]
            if req is None:
                self.reply(rid, {'ok': False, 'error': 'unreadable command'})
            elif age > CMD_MAX_AGE_S:
                self.reply(rid, {'ok': False, 'error': f'command expired ({age:.0f} s old), not executed'})
            else:
                self.handle_cmd(rid, req, inp)
        for f in (self.spool / 'reply').glob('*.json'):
            try:
                if now_wall - f.stat().st_mtime > REPLY_MAX_AGE_S:
                    f.unlink(missing_ok=True)
            except OSError:
                pass

    def handle_cmd(self, rid, req, inp):
        cmd = req.get('cmd') if isinstance(req, dict) else None
        now = self.mono()
        if cmd == 'load':                           # store + validate only, never drives
            kind = req.get('kind')
            if kind not in ('goto', 'mission'):
                self.reply(rid, {'ok': False, 'error': 'rejected', 'reason': 'kind must be goto or mission'})
            else:
                steps = [req.get('goal')] if kind == 'goto' else req.get('steps')
                r = self.core.load(kind, steps, now, name=req.get('name'), plan_id=req.get('plan_id'))
                self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'start':                        # the ONLY command that drives
            pid, seq = req.get('plan_id'), req.get('stop_seq')
            if not (pid is None or isinstance(pid, str)) or \
                    not (seq is None or (isinstance(seq, int) and not isinstance(seq, bool))):
                self.reply(rid, {'ok': False, 'error': 'rejected', 'reason': 'plan_id must be a string, stop_seq an int'})
                self.write_status()
                return
            r, actions = self.core.start(now, inp, plan_id=pid, stop_seq=seq)
            if r.get('ok'):
                self.ka_seen = now                  # the lease starts with the job
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'stop':                         # end the leg now, keep the job (G-Control Stop)
            r, actions = self.core.stop()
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
        write_atomic(self.spool / 'status.json', {**self.core.status(self.mono()), 'stamp_utc': time.time(),
                                                  'outstanding_goals': len(self.handles)})

    def refresh_speed_limit(self):
        # Volatile QoS: a controller (re)start can miss the first one. Never publish 0 (= no limit).
        if self.core.state in ('running', 'waiting', 'waiting_position') and self.core.limits.max_speed > 0:
            self.speed_pub.publish(SpeedLimit(percentage=False, speed_limit=float(self.core.limits.max_speed)))

    # ------------------------------------------------------------ actions
    def run(self, actions):
        for a in actions:
            if a[0] == 'speed_limit':
                if a[1] > 0:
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

    def fail_goal(self, code):
        """A goal could not be placed: kill whatever Nav2 may still be driving, then end the job."""
        self.cancel_goal()
        self.run(self.core.nav_result(False, self.mono(), code=code))

    def send_goal(self, x, y, yaw):
        self.goal_gen += 1
        gen = self.goal_gen
        if not self.nav.server_is_ready():
            self.fail_goal('nav2_not_ready')
            return
        fut = self.nav.send_goal_async(NavigateToPose.Goal(pose=self.pose_msg(x, y, yaw)),
                                       feedback_callback=lambda fb: gen == self.goal_gen and
                                       self.core.nav_feedback(fb.feedback.distance_remaining))
        fut.add_done_callback(self.guarded(lambda f: self.on_accept(f, gen)))

    def on_accept(self, fut, gen):
        gh = fut.result()
        if not gh.accepted:
            if gen == self.goal_gen:
                self.fail_goal('goal_rejected')    # the replaced goal must not keep driving either
            return
        self.handles[gen] = gh
        gh.get_result_async().add_done_callback(self.guarded(lambda f: self.on_result(f, gen)))
        if gen != self.goal_gen:                     # replaced or cancelled meanwhile
            gh.cancel_goal_async()

    def on_result(self, fut, gen):
        self.handles.pop(gen, None)                  # terminal: no longer outstanding
        if gen != self.goal_gen:
            return
        res = fut.result()
        ok = res.status == GoalStatus.STATUS_SUCCEEDED
        code = None if ok else (getattr(res.result, 'error_code', None) or f'status_{res.status}')
        # Re-check every safety rule on FRESH inputs before the next leg can be dispatched.
        self.run(self.core.tick(self.mono(), self.inputs()))
        self.run(self.core.nav_result(ok, self.mono(), code=code))

    def cancel_goal(self):
        self.goal_gen += 1                           # drop any in-flight accept/result
        for gh in list(self.handles.values()):       # every outstanding goal, not just the latest
            gh.cancel_goal_async()

    # ------------------------------------------------------------ plan-preview
    def plan(self, rid, req, inp):
        g = req.get('goal')
        if not xy_ok(g):
            self.reply(rid, {'ok': False, 'error': 'goal needs finite x, y (map metres), yaw number or null'})
            return
        s = req.get('start')
        if s is not None and not xy_ok(s):
            self.reply(rid, {'ok': False, 'error': 'start needs finite x, y (map metres), yaw number or null'})
            return
        if not self.planner.server_is_ready():
            self.reply(rid, {'ok': False, 'error': 'planner not ready (is nav2_map_nav running?)'})
            return
        goal = ComputePathToPose.Goal(goal=self.pose_msg(g['x'], g['y'], g.get('yaw')))
        if s is not None:
            goal.start, goal.use_start = self.pose_msg(s['x'], s['y'], s.get('yaw')), True
        elif not self.core.localised(inp):
            self.reply(rid, {'ok': False, 'error': 'no start: not localised and no "start" given'})
            return
        fut = self.planner.send_goal_async(goal)
        fut.add_done_callback(self.guarded(lambda f: self.on_plan_accept(f, rid)))

    def on_plan_accept(self, fut, rid):
        gh = fut.result()
        if not gh.accepted:
            self.reply(rid, {'ok': False, 'error': 'planner rejected the request'})
            return
        gh.get_result_async().add_done_callback(self.guarded(lambda f: self.on_plan(f, rid)))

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
