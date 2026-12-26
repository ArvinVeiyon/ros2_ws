#!/usr/bin/env python3
"""rover_nav_manager: runs the unified AutoNav command family on ROZ-NAV2 (core.py holds the rules).

Interface = a file spool in ~/.nav_manager (rover-map on the companion reaches it over SSH; no rclpy
start-up per poll):
  cmd/<ns>_<id>.json  {"cmd": "load"|"floor"|"start"|"stop"|"cancel"|"plan", ...}  written atomically by nav_spool.py;
                      names start with time.time_ns() so sorting = arrival order (a cancel is never
                      overtaken by an older goto); older than CMD_MAX_AGE_S => dropped, not executed
  reply/<id>.json     the answer, written atomically; abandoned replies are deleted after REPLY_MAX_AGE_S
  status.json         core.status() + stamp, rewritten at 2 Hz and after every command
  keepalive           written ONLY by nav-watch: CLOCK_MONOTONIC of our newest answer that G-Control has proved to have. The lease counts from THAT
                      (measured on this node's monotonic clock, so a wall-clock step cannot fake it)

Nav2: navigate_to_pose (one goal per step) and compute_path_to_pose (plan-preview), map frame
(nav2_map_nav.launch.py). Speed cap via /speed_limit, re-sent at 1 Hz while a job is active (never 0:
0 means "no limit" to Nav2).

Motion permit (Codex review 2026-12-24, critical #1): /nav_manager/motion_permit (std_msgs/Header) at
10 Hz ONLY while a leg is being driven. autonav_mode (motion_permit.required:=true) zeroes /cmd_vel when
the permit is older than its timeout, so a dead manager, a lost cancel or an orphaned Nav2 goal still
stops the wheels. Cancelling the Nav2 goal is the polite stop; the permit is the one that is guaranteed.

Localisation freshness = /localization_pose (RTAB-Map publishes it every processed frame) + TF
map->base_link for the value. Freshness only proves RTAB-Map processes frames, so `localised` also needs
accepted matches (/info: loop_closure_id or proximity_detection_id > 0) that agree: rules in localisation.py.
/info and /localization_pose are paired by header stamp. No /info => never localised => no Start.

Setup check, every 2 s (check_setup): RTAB-Map's database_path, map_server's yaml_filename and our map_name
must name the same map, and autonav_mode must enforce the motion permit at <= our speed limit and the
position wait (autonav_mode/config/map_nav.yaml). The no-go zones (nogo.py) must belong to the loaded map
image and be visible in the planner's costmap; the body touching one stops the drive. Unverified or
wrong => no Start; found wrong while driving => stop. A slow answer keeps the last verdict.
Position bridge (bridge.py): `floor` {plan_id, on_floor: true} = the operator's word that Terra stands on the floor. Then
/nav_manager/bridge_request asks rover_ekf_bridge for the wheel speed PX4 needs before it can be armed in AutoNav.

⛔ Never arms, never changes a parameter.
"""

import hashlib
import json
import math
import os
import time
import traceback
from collections import OrderedDict
from dataclasses import replace
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid
from px4_msgs.msg import EstimatorStatusFlags, VehicleLocalPosition, VehicleStatus
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rtabmap_msgs.msg import Info
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener

from . import revision
from .core import Inputs, Limits, NavCore, finite
from .localisation import LocLimits, LocMonitor
from .position import PositionArbiter, PositionLimits, map_report, start_refusal
from .nogo import Zones
from .unknown import Unknown
from .bridge import BridgeControl, Slip

PLAN_MAX_POINTS = 200
CMD_MAX_AGE_S = 5.0
REPLY_MAX_AGE_S = 60.0
CMDS_PER_TICK = 10
EPH_MAX_AGE_S = 1.0
FUTURE_S = 0.2                     # a stamp further ahead of our clock is invalid
ODOM_MAX_AGE_S = 0.5
PAIR_KEEP = 20                     # /info or poses waiting for their partner
QUIET_S = 2.0               # after a goal ends, Nav2's smoother still sends its speed: 1.0 s hold + 0.6 s ramp down
GOAL_SETTLE_S = 3.0                # a new goal must be accepted, and replaced ones gone, within this
SETUP_TIMEOUT_S = 2.0       # one parameter question
SETUP_MAX_AGE_S = 4.0       # asked every 1 s; an older answer proves nothing
COSTMAP_MAX_AGE_S = 5.0     # the planner's costmap must have shown the no-go zones this recently
PERMIT_TOPIC = '/nav_manager/motion_permit'
NAV_STATUS = '/navigate_to_pose/_action/status'
STATUS_QOS = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED)


def alive(m):
    """goal id -> when that server accepted it [ns], for every goal that has not ended."""
    return {bytes(g.goal_info.goal_id.uuid): Time.from_msg(g.goal_info.stamp).nanoseconds
            for g in m.status_list if g.status not in TERMINAL}

SETUP_NODES = {'rtabmap': ['database_path'], 'map_server': ['yaml_filename'],
               'autonav_mode': ['motion_permit.required', 'motion_permit.max_speed', 'position_wait.enabled', 'disarm_guard.enabled']}
# From the message itself (Jazzy numbers them 200-208), so a Nav2 update cannot silently shift them.
NAV2_PLAN_ERRORS = {getattr(ComputePathToPose.Result, n): n for n in dir(ComputePathToPose.Result)
                    if n.isupper() and isinstance(getattr(ComputePathToPose.Result, n), int)}


def yaw_q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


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
        # Position display without AutoNav (rover-map loc-start): judges and shows, can never start a drive.
        self.display_only = self.declare_parameter('display_only', False).value is not False
        self.indoor = self.declare_parameter('indoor', True).value is not False      # false only for a drive on GPS, chosen by the operator
        self.autonav_state = self.declare_parameter('autonav_nav_state', VehicleStatus.NAVIGATION_STATE_EXTERNAL1).value
        self.spool = Path(os.path.expanduser(self.declare_parameter('spool', '~/.nav_manager').value))
        for d in ('cmd', 'reply'):
            (self.spool / d).mkdir(parents=True, exist_ok=True)
        for f in (self.spool / 'cmd').iterdir():    # nothing queued before a restart may execute
            f.unlink(missing_ok=True)
        (self.spool / 'keepalive').unlink(missing_ok=True)       # a proof from before this start counts for nothing
        self.born = self.mono()
        self.ka_seen = -math.inf                    # when G-Control was last proved to hear us

        self.vs, self.vs_t, self.exit_latched = None, -math.inf, False
        self.eph, self.eph_t = None, -math.inf
        self.fused = False                          # PX4 uses the wheel speed of rover_ekf_bridge
        self.vel_ok = False                         # PX4 has a position and speed AutoNav can be armed with
        self.bridge, self.slip, self.slip_t = BridgeControl(self.core.limits.eph_max), Slip(), -math.inf
        self.bridge_state, self.bridge_t, self.bridge_told = None, -math.inf, (None, -math.inf)
        self.bridge_line = None
        self.gps, self.gps_t = None, -math.inf      # does EKF2 use GPS now?
        self.create_subscription(String, '/autonav_mode/safety_stop', self.on_stop, 10)
        self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags', self.on_flags, qos_profile_sensor_data)
        self.bridge_pub = self.create_publisher(Header, '/nav_manager/bridge_request', 1)
        self.create_subscription(String, '/rover_ekf_bridge/state', self.on_bridge, 1)
        self.loc_t = -math.inf
        ll = LocLimits()
        ll.match_max_s = self.core.limits.fix_max_age_s
        self.loc = LocMonitor(LocLimits(**{k: self.declare_parameter('loc.' + k, getattr(ll, k)).value for k in vars(ll)}))
        self.loc_losses = 0                         # losses already reported to core
        self.matches, self.poses = OrderedDict(), OrderedDict()     # stamp ns -> waiting for the partner
        self.info_gids = None
        self.autonav_gids, self.map_gids, self.nav_gids = [], [], []
        self.setup, self.setup_clients, self.setup_calls = {}, {}, {}
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vs, qos_profile_sensor_data)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', self.on_lpos,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/localization_pose', self.on_loc, 10)
        self.info_topic = self.declare_parameter('info_topic', '/info').value
        self.create_subscription(Info, self.info_topic, self.on_info, 10)
        f = self.declare_parameter('nogo_file', '').value or f'~/map_export/{self.core.map_name}/nogo.json'
        self.nogo_file, self.nogo, self.nogo_key = Path(os.path.expanduser(f)), None, None
        # The place the operator selected (Vinoth 12-25: indoor or outdoor, by hand). Only a saved map so far.
        f = self.declare_parameter('map_image', '').value or self.nogo_file.parent / f'{self.core.map_name}.png'
        acc = self.declare_parameter('accepted_file', '').value or f'~/rover_data/maps/{self.core.map_name}.reloc.json'
        self.accepted_file, self.accepted, self.accepted_key = Path(os.path.expanduser(acc)), None, None
        # sha256 of the file RTAB-Map was started with, from whoever started it. Unknown = no driving.
        self.db_owner = None
        self.db_sha = self.declare_parameter('map_db_sha256', '').value or None
        self.nogo_sha, self.yaml_sha = None, (None, None)
        self.map_image, self.image_id = Path(os.path.expanduser(str(f))), (None, None)
        self.loc_image = None                       # sha256 of the image the matches so far belong to
        pl = PositionLimits(fix_max_age_s=self.core.limits.fix_max_age_s)
        self.position = PositionArbiter(PositionLimits(
            **{k: self.declare_parameter('position.' + k, getattr(pl, k)).value for k in vars(pl)}))
        # Provisional: live drives 12-25 stepped up to 0.18 m between matches in the doorway.
        self.map_error = (self.declare_parameter('position.map_xy_error_m', 0.20).value,
                          self.declare_parameter('position.map_yaw_error_rad', 0.07).value)
        self.position_line = self.position.update(self.mono(), time.time(), None, None)
        self.unknown, self.unknown_ok_t = (None, None), -math.inf
        self.nogo_error, self.nogo_ok_t, self.nogo_seen_t, self.image_sha = 'nogo_missing', -math.inf, -math.inf, (None, None)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, STATUS_QOS)
        self.map_t = None                           # [ns] when map_server loaded the map it serves
        self.create_subscription(OccupancyGrid, '/map', self.on_map, STATUS_QOS)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.speed_pub = self.create_publisher(SpeedLimit, '/speed_limit', 1)
        self.permit_pub = self.create_publisher(Header, PERMIT_TOPIC, 1)
        self.session = f'{time.time_ns():x}'         # permit ids must not repeat after a manager restart
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.planner = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.handles = {}                           # gen -> accepted goal handle, until terminal
        self.goal_gen = 0                           # results of replaced goals are dropped
        self.live_goals = {}                        # gen -> time sent, until Nav2 says it is over
        self.goal_t = -math.inf                     # goal sent, or last time it was the only one alive
        # What Nav2 itself says is alive: includes goals of other clients and ones we lost track of.
        self.nav_active, self.fp_active = {}, {}
        self.other_t = self.mono()                  # last time a goal other than the current one was alive or ended
        self.create_subscription(GoalStatusArray, NAV_STATUS, self.on_nav_status, STATUS_QOS)
        self.create_subscription(GoalStatusArray, '/follow_path/_action/status', self.on_fp_status, STATUS_QOS)
        self.create_timer(0.1, self.guarded(self.tick))
        self.create_timer(0.5, self.guarded(self.write_status))
        self.create_timer(1.0, self.guarded(self.refresh_speed_limit))
        self.create_timer(0.5, self.guarded(self.check_publishers))
        self.create_timer(1.0, self.guarded(self.check_setup))
        self.create_timer(1.0, self.guarded(self.check_nogo))
        self.create_timer(1.0, self.guarded(self.check_accepted))
        self.create_timer(1.0, self.guarded(self.check_image))
        self.check_nogo()
        self.check_accepted()
        self.check_image()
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

    def on_bridge(self, m):
        try:
            s = json.loads(m.data)
        except ValueError:
            return
        if isinstance(s, dict):
            self.bridge_state, self.bridge_t = s, self.mono()

    def on_stop(self, m):
        try:
            self.bridge.stopped(json.loads(m.data))
        except ValueError:
            pass

    def on_flags(self, m):
        self.gps, self.gps_t = bool(m.cs_gnss_pos or m.cs_gnss_vel), self.mono()
        self.fused = bool(m.cs_ev_vel)

    def maybe_armed(self):
        """What PX4 says, NOT inputs().px4_armed: that one is False after every mode change (Codex 12-25)."""
        return self.vs is None or self.vs.arming_state != VehicleStatus.ARMING_STATE_DISARMED

    def wheels_used(self, now):
        """PX4 says that it uses the wheel speed (it sends its flags at 1 Hz)."""
        return self.fused and now - self.gps_t < 3.0

    def ask_bridge(self, inp):
        """Every tick; sent at 2 Hz and at once when it changes."""
        now = self.mono()
        req, self.bridge_line = self.bridge.update(
            now, None if self.display_only else self.core.current_id(), self.maybe_armed(), inp.px4_age_s, self.core.localised(inp),
            now - self.slip_t < 1.0, self.bridge_state, now - self.bridge_t, self.wheels_used(now) and self.vel_ok and inp.eph is not None, inp.eph,
            None if self.display_only else self.core.confirmable_id(), self.gps if now - self.gps_t < 5.0 else None)
        if req != self.bridge_told[0] or now - self.bridge_told[1] >= 0.5:
            if req.split(':')[0] != str(self.bridge_told[0]).split(':')[0]:
                self.get_logger().info(f'position bridge: {req} {self.bridge_line}')
            self.bridge_told = (req, now)
            self.bridge_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id=req))

    def on_lpos(self, m):
        self.vel_ok = bool(m.xy_valid and m.v_xy_valid)
        if math.isfinite(m.eph):
            self.eph, self.eph_t = float(m.eph), self.mono()

    def odom_at(self, when):
        """odom->base_link at a stamp (Time() = latest), or None."""
        try:
            t = self.tf.lookup_transform('odom', 'base_link', when).transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        except Exception:
            return None

    def watch_odom(self):
        """Show the monitor the newest wheel pose, also a late one: a gap or a step voids the matches."""
        try:
            st = Time.from_msg(self.tf.lookup_transform('odom', 'base_link', Time()).header.stamp)
        except Exception:
            return
        odom = self.odom_at(st)
        if odom is not None:
            self.loc.on_odom(st.nanoseconds * 1e-9, odom)

    def odom_now(self):
        """Latest odom->base_link, or None when the wheels' TF has stopped (a frozen pose is no estimate)."""
        try:
            st = Time.from_msg(self.tf.lookup_transform('odom', 'base_link', Time()).header.stamp)
            age = (self.get_clock().now() - st).nanoseconds * 1e-9
            return self.odom_at(st) if -FUTURE_S <= age <= ODOM_MAX_AGE_S else None
        except Exception:
            return None

    def on_loc(self, m):
        st = Time.from_msg(m.header.stamp).nanoseconds
        lag = (self.get_clock().now().nanoseconds - st) * 1e-9
        if lag < -FUTURE_S:
            return
        self.loc_t = max(self.loc_t, self.mono() - max(0.0, lag))        # a late pose is an OLD pose
        p = m.pose.pose
        self.poses[st] = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.pair(st)

    def on_info(self, m):
        st = Time.from_msg(m.header.stamp).nanoseconds
        lag = (self.get_clock().now().nanoseconds - st) * 1e-9
        before = self.loc.losses
        if lag < -FUTURE_S or not self.loc.on_info(self.mono(), st * 1e-9, m.ref_id):
            return
        if self.loc.losses != before:                # restarted: poses from before it must not pair up
            self.matches.clear()
            self.poses = OrderedDict((k, v) for k, v in self.poses.items() if k == st)
        if m.loop_closure_id > 0 or m.proximity_detection_id > 0:
            self.matches[st] = self.mono() - max(0.0, lag)
            self.pair(st)

    def pair(self, st):
        """An accepted match and the pose of the SAME frame, whichever came last."""
        if st in self.matches and st in self.poses:
            odom = self.odom_at(Time(nanoseconds=st, clock_type=self.get_clock().clock_type))
            if odom is not None:                     # its TF may still be on the way: tick() tries again
                pose = self.poses.pop(st)
                if self.slip.add(st * 1e-9, pose, odom):       # before the monitor judges it: a slip looks like a jump there
                    self.slip_t = self.mono()
                self.loc.on_match(self.matches.pop(st), st * 1e-9, pose, odom)
        for d in (self.matches, self.poses):
            while len(d) > PAIR_KEEP:
                d.popitem(last=False)

    def check_publishers(self):
        """Another /info publisher = another localiser session, even if its ids and stamps look continuous."""
        gids = sorted(bytes(p.endpoint_gid) for p in self.get_publishers_info_by_topic(self.info_topic))
        if self.info_gids is not None and gids != self.info_gids:
            self.loc.reset('rtabmap_restarted')
            self.matches.clear()
            self.poses.clear()
            self.forget_setup('rtabmap')             # it may have loaded another map
        self.info_gids = gids
        # map_db_sha256 was said of ONE RTAB-Map: another one may have been started on another file of the same name.
        for g in gids:
            self.db_owner = self.db_owner or g
            if g != self.db_owner:
                self.db_sha = None
        # autonav_mode subscribes to the permit only when it enforces it. Another subscription = restarted.
        gids = sorted(bytes(s.endpoint_gid) for s in self.get_subscriptions_info_by_topic(PERMIT_TOPIC)
                      if s.node_name == 'autonav_mode')
        if gids != self.autonav_gids:
            self.forget_setup('autonav_mode')
        self.autonav_gids = gids
        gids = sorted(bytes(p.endpoint_gid) for p in self.get_publishers_info_by_topic('/map')
                      if p.node_name == 'map_server')
        if gids != self.map_gids:
            self.forget_setup('map_server')
        self.map_gids = gids
        # Another bt_navigator instance: the goals of the old one are really gone.
        gids = sorted(bytes(p.endpoint_gid) for p in self.get_publishers_info_by_topic(NAV_STATUS))
        if gids:
            if self.nav_gids and not set(gids) & set(self.nav_gids):
                self.live_goals.clear()
                self.handles.clear()
                self.nav_active = {}
                if self.core.state == 'running':
                    self.fail_goal('nav2_gone')
            self.nav_gids = gids

    def forget_setup(self, name):
        """Its answer, and one still on the way, belong to an earlier instance."""
        self.setup.pop(name, None)
        self.setup_calls.pop(name, None)

    def check_setup(self):
        for name, params in SETUP_NODES.items():
            c = self.setup_clients.get(name)
            if c is None:
                c = self.setup_clients[name] = self.create_client(GetParameters, f'/{name}/get_parameters')
            old = self.setup_calls.get(name)
            if old is not None and not old[0].done():
                if self.mono() - old[1] < SETUP_TIMEOUT_S:
                    continue
                c.remove_pending_request(old[0])     # that server is gone; ask again
            self.setup_calls.pop(name, None)
            if c.service_is_ready():
                fut = c.call_async(GetParameters.Request(names=params))
                self.setup_calls[name] = (fut, self.mono())
                fut.add_done_callback(self.guarded(lambda f, n=name: self.on_setup(f, n)))

    def on_setup(self, fut, name):
        call = self.setup_calls.get(name)
        if call is None or call[0] is not fut:       # asked before a restart: not this instance's answer
            return
        if not fut.cancelled() and fut.exception() is None and fut.result() is not None:
            self.setup[name] = call[1], [{ParameterType.PARAMETER_STRING: v.string_value,
                                 ParameterType.PARAMETER_BOOL: v.bool_value,
                                 ParameterType.PARAMETER_DOUBLE: v.double_value}.get(v.type) for v in fut.result().values]

    def setup_of(self, name):
        """The parameters, or None when the answer is older than SETUP_MAX_AGE_S (counted from the question)."""
        t, got = self.setup.get(name, (-math.inf, None))
        return got if self.mono() - t <= SETUP_MAX_AGE_S else None

    def setup_problem(self):
        if self.display_only:
            return 'display_only'
        want = self.core.map_name
        for name in ('rtabmap', 'map_server'):
            got = self.setup_of(name)
            if not got:
                return f'{name}_not_verified'
            if not want or not isinstance(got[0], str) or Path(got[0]).stem != want:
                return 'wrong_map'
        got = self.setup_of('autonav_mode')
        if not got:
            return 'autonav_not_verified'
        if len(got) != 4 or got[0] is not True or not finite(got[1]) or got[1] > self.core.limits.max_speed + 1e-6:
            return 'motion_permit_not_enforced'
        if got[2] is not True:
            return 'position_wait_not_enabled'
        if got[3] is not True:                       # without it nothing disarms and nothing watches the measured speed (Codex 12-26)
            return 'disarm_guard_not_enabled'
        return None

    def check_accepted(self):
        """(Re)read what the operator accepted when that file changes."""
        try:
            st = self.accepted_file.stat()
            key = (st.st_ctime_ns, st.st_ino, st.st_size)
            if key != self.accepted_key:
                self.accepted, self.accepted_key = None, None
                self.accepted = json.loads(self.accepted_file.read_text()).get('accepted_revision')
                self.accepted_key = key
        except (OSError, ValueError, AttributeError):
            self.accepted = self.accepted_key = None

    def revision_problem(self):
        """Is what is loaded exactly what the operator accepted? None = yes. Cheap: files are read only when they change."""
        served, yaml = self.setup_of('map_server'), None      # judge_position checks that it was not touched after loading
        if served and isinstance(served[0], str):
            try:
                st = os.stat(served[0])
                key = (served[0], st.st_ctime_ns, st.st_ino, st.st_size)
                if key != self.yaml_sha[0]:
                    self.yaml_sha = key, revision.sha(served[0])
                yaml = self.yaml_sha[1]
            except OSError:
                pass
        return revision.problem(self.accepted, db_sha256=self.db_sha, image_sha256=self.position.reference_id,
                                yaml_sha256=yaml, zones_sha256=self.nogo_sha if self.nogo else None)

    # ------------------------------------------------------------ no-go zones
    def check_nogo(self):
        """(Re)load the zones when the file changes, and check they belong to the image Nav2 has loaded."""
        try:
            st = self.nogo_file.stat()
            key = (st.st_mtime_ns, st.st_ctime_ns, st.st_ino, st.st_size)
            if key != self.nogo_key:
                self.nogo, self.nogo_ok_t, self.nogo_error = None, -math.inf, 'nogo_invalid'
                self.nogo_key = key
                raw = self.nogo_file.read_bytes()        # judged and used: the same bytes
                self.nogo_sha = hashlib.sha256(raw).hexdigest()
                self.nogo = Zones(json.loads(raw))
        except FileNotFoundError:
            self.nogo, self.nogo_key, self.nogo_error = None, None, 'nogo_missing'
            return
        except Exception as e:
            self.get_logger().error(f'{self.nogo_file}: {e!r}', throttle_duration_sec=30.0)
            return
        if self.nogo is None:
            return
        got = self.setup_of('map_server')
        if got and isinstance(got[0], str):
            self.nogo_error = None if self.nogo.map == self.core.map_name and self.nogo.sha == self.sha_of(got[0]) \
                else 'nogo_wrong_map'

    def on_map(self, m):
        self.map_t = Time.from_msg(m.header.stamp).nanoseconds

    def sha_of(self, map_yaml):
        """sha256 of the image a map YAML names, or None if either file was touched after map_server loaded it
        (ctime: also changes on a rename or a copy that keeps the old date)."""
        try:
            line = next(ln for ln in Path(map_yaml).read_text().splitlines() if ln.startswith('image:'))
            img = Path(map_yaml).parent / line.split(':', 1)[1].strip().strip('"\'')
            st = img.stat()
            key = (str(img), st.st_ctime_ns, st.st_ino, st.st_dev, st.st_size)
            if self.map_t is None or max(key[1], Path(map_yaml).stat().st_ctime_ns) >= self.map_t:
                return None
            if key != self.image_sha[0]:
                sha = hashlib.sha256(img.read_bytes()).hexdigest()
                st = img.stat()
                if (st.st_ctime_ns, st.st_ino, st.st_dev, st.st_size) != key[1:]:
                    return None                      # swapped while it was being read
                self.image_sha = key, sha
            return self.image_sha[1]
        except (OSError, StopIteration):
            return None

    def on_costmap(self, m):
        """Proof, not a promise: the planner's own costmap must block every zone."""
        if self.nogo is None or m.header.frame_id != 'map' or self.mono() - self.nogo_seen_t < 0.9:
            return
        self.nogo_seen_t = self.mono()
        age = (self.get_clock().now() - Time.from_msg(m.header.stamp)).nanoseconds * 1e-9
        if self.nogo.active_in(m.info, m.data):
            self.nogo_ok_t = self.mono() - max(0.0, age)
        else:
            self.nogo_ok_t = -math.inf
        n = self.unknown_open(m)
        self.unknown_ok_t = self.mono() - max(0.0, age) if n == 0 else -math.inf
        if n != 0:
            self.get_logger().error(f'never-mapped space is open for the planner: {"not verified" if n is None else f"{n} cells"}', throttle_duration_sec=30.0)

    def unknown_open(self, m):
        """Never-mapped cells the planner could drive into (0 = as it must be), None = cannot be told."""
        try:
            y = Path(self.setup_of('map_server')[0])
            img = y.parent / next(ln for ln in y.read_text().splitlines() if ln.startswith('image:')).split(':', 1)[1].strip().strip('"\'')
            key = str(y), *((s.st_ctime_ns, s.st_ino, s.st_size) for s in (y.stat(), img.stat()))
            if key != self.unknown[0]:
                self.unknown = key, Unknown(y.read_text(), img.read_bytes())
            return self.unknown[1].passable(m.info, m.data)
        except Exception:                            # no map_server yet, a file is gone or broken: no proof
            self.unknown = None, None
            return None

    def check_image(self):
        """Poses are only meaningful on this exact map image: its sha256 names the place."""
        try:
            st = self.map_image.stat()
            key = (st.st_ctime_ns, st.st_ino, st.st_dev, st.st_size)
            if key != self.image_id[0]:
                self.image_id = key, hashlib.sha256(self.map_image.read_bytes()).hexdigest()
        except OSError:
            self.image_id = (None, None)
        sha = self.image_id[1]
        if sha and sha != self.loc_image:            # also after a while without any image
            if self.loc_image:                       # matches so far were for the other image: confirm again
                self.loc.reset('map_image_changed')
                self.matches.clear()
                self.poses.clear()
            self.loc_image = sha
        self.position.select('map' if sha else None, sha)

    def judge_position(self, now, pose, pose_age, odom, problem):
        """The public position line (needs no Nav2, no PX4) -> why it is not good enough to drive, or None."""
        if problem is None and not pose_age <= self.core.limits.pose_stale_s:
            problem = 'pose_stale'
        got, served = self.setup_of('rtabmap'), self.setup_of('map_server')
        if got and isinstance(got[0], str) and Path(got[0]).stem != self.core.map_name:
            problem = 'wrong_map'                    # a known mismatch outranks silence: no estimate either
        elif served and isinstance(served[0], str) and self.sha_of(served[0]) != self.position.reference_id:
            problem = 'wrong_map_image'              # with Nav2 up: the image it really loaded
        elif problem is None and not (got and isinstance(got[0], str)):
            problem = 'rtabmap_not_verified'
        r = map_report(self.position.reference_id, self.loc, now, pose, odom, *self.map_error, problem=problem)
        # An estimate is carried by the NEWEST odometry: the map TF, and its stamp, stand still by then.
        used = odom if r.problem is None else self.odom_now()
        line = self.position.update(now, time.time(), r, used)
        # odom = the wheel pose this line belongs to: `rover-map live` moves the pose to the moment of its scan.
        self.position_line = {**line, 'map': self.core.map_name,
                              'odom': [round(v, 4) for v in used] if used and line['x'] is not None else None}
        return None if line['drive_valid'] else line['reason']

    def nogo_problem(self, pose):
        if self.nogo is None or self.nogo_error:
            return self.nogo_error or 'nogo_missing'
        if self.mono() - self.nogo_ok_t > COSTMAP_MAX_AGE_S:
            return 'nogo_not_active'
        if self.mono() - self.unknown_ok_t > COSTMAP_MAX_AGE_S:
            return 'unknown_space_open'
        return 'in_nogo_zone' if pose is not None and self.nogo.body_in(pose) else None

    def goal_refused(self, steps):
        """Reason a goal may not be driven to (None = fine). Malformed steps are core's to refuse."""
        for s in steps if isinstance(steps, list) else []:
            if isinstance(s, dict) and finite(s.get('x')) and finite(s.get('y')):
                if self.nogo is None:
                    return self.nogo_error or 'nogo_missing'
                if self.nogo.near(s['x'], s['y']):
                    return 'goal_in_nogo_zone'
        return None

    def inputs(self):
        now = self.mono()
        pose, age, odom = None, math.inf, None
        try:
            t = self.tf.lookup_transform('map', 'base_link', Time())
            pose = (t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation))
            st = Time.from_msg(t.header.stamp)
            tf_age = (self.get_clock().now() - st).nanoseconds * 1e-9    # static (stamp 0) => decades old
            age = math.inf if tf_age < -FUTURE_S else max(0.0, tf_age)
            # odometry at the TF's OWN stamp: tf_mismatch must not depend on which of the two is newer
            odom = self.odom_at(st)
        except Exception:
            pass
        try:
            m = float((self.spool / 'keepalive').read_text()[:40])
            if max(self.ka_seen, self.born) < m <= now:      # not from the future or before this start, never backwards
                self.ka_seen = m
        except (OSError, ValueError):
            pass
        self.watch_odom()
        vs = self.vs
        latched, self.exit_latched = self.exit_latched, False
        problem = 'two_localisers' if len(self.info_gids or ()) > 1 else self.loc.problem(now, pose, odom)
        if problem is None and now - self.loc_t > self.loc.limits.info_stale_s:
            problem = 'rtabmap_silent'               # frames come up to 1.9 s apart (12-24): not pose_max_age_s
        if self.loc.losses != self.loc_losses:       # lost since the last tick, even if back already
            self.loc_losses = self.loc.losses
            problem = problem or self.loc.lost_reason or 'position_jump'
        doubt = self.judge_position(now, pose, age, odom, problem)
        problem = problem or doubt
        return Inputs(px4_autonav=bool(vs and vs.nav_state == self.autonav_state) and not latched,
                      px4_armed=bool(vs and vs.arming_state == VehicleStatus.ARMING_STATE_ARMED) and not latched,
                      px4_age_s=now - self.vs_t, pose=pose, pose_age_s=age,
                      fix_age_s=now - self.loc.fix_t, loc_problem=problem,
                      setup_problem=self.setup_problem() or self.nogo_problem(pose) or self.revision_problem(),
                      eph=self.eph if now - self.eph_t <= EPH_MAX_AGE_S else None,
                      poll_age_s=now - self.ka_seen, rev=revision.ident(self.accepted))

    # ------------------------------------------------------------ loop
    def tick(self):
        for st in sorted(self.matches):
            self.pair(st)
        inp = self.inputs()
        self.run(self.core.tick(self.mono(), inp))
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
        self.ask_bridge(inp)
        # Last: a Stop in this very tick must win.
        self.watch_goals()
        if self.settled() and not self.display_only:
            self.permit_pub.publish(Header(stamp=self.get_clock().now().to_msg(),
                                           frame_id=f'{self.session}:{self.goal_gen}'))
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
                bad = self.goal_refused(steps)
                r = {'ok': False, 'error': 'refused', 'reason': bad} if bad else \
                    self.core.load(kind, steps, now, name=req.get('name'), plan_id=req.get('plan_id'),
                                   rev=revision.ident(self.accepted))
                self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'start':                        # the ONLY command that drives
            pid, seq = req.get('plan_id'), req.get('stop_seq')
            if pid is None or seq is None or req.get('epoch') is None or req.get('sha256') is None:
                self.reply(rid, {'ok': False, 'error': 'refused', 'reason': 'guard_missing',
                                 'needs': ['plan_id', 'stop_seq', 'epoch', 'sha256'], 'status': self.core.status(now)})
                self.write_status()
                return
            if not isinstance(pid, str) or not isinstance(seq, int) or isinstance(seq, bool):
                self.reply(rid, {'ok': False, 'error': 'rejected', 'reason': 'plan_id must be a string, stop_seq an int'})
                self.write_status()
                return
            epoch, sha = req.get('epoch'), req.get('sha256')
            if not isinstance(epoch, int) or isinstance(epoch, bool) or not isinstance(sha, str):
                self.reply(rid, {'ok': False, 'error': 'rejected', 'reason': 'epoch must be an int, sha256 a string'})
                self.write_status()
                return
            other = start_refusal(self.position_line, epoch, sha)     # this tick's position, judged in inputs()
            if other:
                self.reply(rid, {'ok': False, 'error': 'refused', 'reason': other[0], **other[1],
                                 'status': self.core.status(now)})
                self.write_status()
                return
            # The files as they are at this moment, not as of the last look up to 1 s ago (Codex 12-25).
            self.check_nogo()
            self.check_accepted()
            self.check_image()
            inp = replace(inp, setup_problem=self.setup_problem() or self.nogo_problem(inp.pose) or self.revision_problem(),
                          rev=revision.ident(self.accepted))
            why = self.bridge.start_problem(self.bridge_state, now - self.bridge_t, self.gps if now - self.gps_t < 5.0 else None, self.wheels_used(now),
                                            self.vel_ok and inp.eph is not None, self.indoor)
            if why:
                self.reply(rid, {'ok': False, 'error': 'refused', 'reason': why, 'status': self.core.status(now)})
                self.write_status()
                return
            r, actions = self.core.start(now, inp, plan_id=pid, stop_seq=seq)
            if r.get('ok') and self.gps:                  # outdoors nobody confirms the floor
                self.bridge.last_fault = None
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'stop':                         # end the leg now, keep the job (G-Control Stop)
            r, actions = self.core.stop()
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'cancel':
            r, actions = self.core.cancel(req.get('reason', 'cancelled'))
            self.bridge.cancelled = True
            self.run(actions)
            self.reply(rid, {**r, 'status': self.core.status(now)})
        elif cmd == 'floor':                        # the operator: Terra stands on the floor with this goal. Moves nothing.
            why = 'on_floor_missing' if req.get('on_floor') is not True else 'display_only' if self.display_only else \
                self.bridge.confirm(now, req.get('plan_id'), self.core.confirmable_id(), self.maybe_armed(), now - self.vs_t, self.core.localised(inp),
                                    self.gps if now - self.gps_t < 5.0 else None)
            self.ask_bridge(inp)
            self.reply(rid, {**({'ok': False, 'error': 'refused', 'reason': why} if why else {'ok': True}), 'status': self.core.status(now),
                             'bridge': self.bridge_line})
        elif cmd == 'plan':
            self.plan(rid, req, inp)
        else:
            self.reply(rid, {'ok': False, 'error': f'unknown cmd {cmd!r}'})
        self.write_status()                         # status.json reflects the command at once

    def reply(self, rid, obj):
        write_atomic(self.spool / 'reply' / f'{rid}.json', obj)

    def write_status(self):
        write_atomic(self.spool / 'status.json', {**self.core.status(self.mono()), 'stamp_utc': time.time(),
                                                  'position': self.position_line, 'bridge': self.bridge_line,
                                                  'last_fault': self.bridge.last_fault,
                                                  'px4_disarmed': not self.maybe_armed() and self.mono() - self.vs_t < 1.0,
                                                  'outstanding_goals': len(self.live_goals)})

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

    def watch_goals(self):
        """No permit until the new goal is accepted and every replaced one is over (its /cmd_vel would be
        obeyed too). Bounded: a leg that does not settle fails."""
        if self.settled():
            self.goal_t = self.mono()
        elif self.core.state == 'running':
            if not self.nav.server_is_ready():       # its goals stay in live_goals: not seen ends, only lost sight of
                self.fail_goal('nav2_gone')
            elif self.mono() - self.goal_t > GOAL_SETTLE_S:
                self.fail_goal('goal_not_settled')

    def ours(self):
        """(id, when Nav2 accepted it) of the current goal; (None, inf) before that."""
        gh = self.handles.get(self.goal_gen)
        gid = bytes(gh.goal_id.uuid) if gh else None
        return gid, self.nav_active.get(gid, math.inf)

    def on_nav_status(self, m):
        now, (gid, _) = alive(m), self.ours()
        if set(self.nav_active) - set(now) - {gid}:
            self.other_t = self.mono()               # another goal just ended: its speed fades from HERE
        self.nav_active = now

    def on_fp_status(self, m):
        now, (_, since) = alive(m), self.ours()
        if any(t < since for g, t in self.fp_active.items() if g not in now):
            self.other_t = self.mono()
        self.fp_active = now

    def settled(self):
        """Our goal is accepted and is the ONLY thing Nav2 is driving, by our books and by Nav2's own."""
        ours, since = self.ours()                    # a path accepted before our goal is an older goal's
        old_path = any(t < since for t in self.fp_active.values())
        if set(self.live_goals) - {self.goal_gen} or set(self.nav_active) - {ours} or old_path:
            self.other_t = self.mono()
        return self.core.motion_permitted() and ours is not None and self.nav.server_is_ready() and \
            set(self.live_goals) == {self.goal_gen} and set(self.nav_active) == {ours} and \
            len(self.fp_active) <= 1 and self.mono() - self.other_t >= QUIET_S      # 2 paths = a replan, a moment

    def send_goal(self, x, y, yaw):
        if self.display_only:                        # Start is refused already; this is the second lock
            return self.fail_goal('display_only')
        self.goal_gen += 1
        gen = self.goal_gen
        self.goal_t = self.mono()
        bad = self.goal_refused([{'x': x, 'y': y}])  # the zones may have changed since the plan was loaded
        if bad:
            self.fail_goal(bad)
            return
        if not self.nav.server_is_ready():
            self.fail_goal('nav2_not_ready')
            return
        self.live_goals[gen] = self.goal_t
        fut = self.nav.send_goal_async(NavigateToPose.Goal(pose=self.pose_msg(x, y, yaw)),
                                       feedback_callback=lambda fb: gen == self.goal_gen and
                                       self.core.nav_feedback(fb.feedback.distance_remaining))
        fut.add_done_callback(self.guarded(lambda f: self.on_accept(f, gen)))

    def on_accept(self, fut, gen):
        gh = fut.result()
        if not gh.accepted:
            self.live_goals.pop(gen, None)
            if gen == self.goal_gen:
                self.fail_goal('goal_rejected')    # the replaced goal must not keep driving either
            return
        self.handles[gen] = gh
        gh.get_result_async().add_done_callback(self.guarded(lambda f: self.on_result(f, gen)))
        if gen != self.goal_gen:                     # replaced or cancelled meanwhile
            gh.cancel_goal_async()
        elif self.mono() - self.goal_t > GOAL_SETTLE_S:
            self.fail_goal('goal_not_settled')       # too late, whether or not a tick has noticed
        else:
            self.core.goal_accepted()

    def on_result(self, fut, gen):
        res = fut.result()
        if res is None or res.status not in TERMINAL:
            return                                   # not an end: it stays outstanding, watch_goals decides
        self.other_t = self.mono()
        self.handles.pop(gen, None)
        self.live_goals.pop(gen, None)
        if gen != self.goal_gen:
            return
        ok = res.status == GoalStatus.STATUS_SUCCEEDED
        code = None if ok else (getattr(res.result, 'error_code', None) or f'status_{res.status}')
        # Re-check every safety rule on FRESH inputs before the next leg can be dispatched.
        self.run(self.core.tick(self.mono(), self.inputs()))
        self.run(self.core.nav_result(ok, self.mono(), code=code))

    def cancel_goal(self):
        self.goal_gen += 1                           # drop any in-flight accept/result
        self.other_t = self.mono()
        self.permit_pub.publish(Header(stamp=self.get_clock().now().to_msg(), frame_id='revoke'))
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
        bad = self.goal_refused([g])
        if bad:
            self.reply(rid, {'ok': False, 'error': 'refused', 'reason': bad})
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
