#!/usr/bin/env python3
"""Preview projection node: PX4 global position -> ENU `map`, publishes map->odom ONLY while aligned.

Step 2 of the motion-free route preview. All decisions are in alignment.py / geo.py; this
node only gathers samples, maps PX4 time to ROS time, and publishes. Commands nothing.

  in : /fmu/out/vehicle_global_position      (lat/lon, alt_ellipsoid, eph, reset counter)
       /fmu/out/vehicle_local_position_v1    (heading, heading_var, xy/heading reset counters,
                                              ref_timestamp, dead_reckoning)
       /fmu/out/vehicle_attitude             (quat_reset_counter)
       /fmu/out/timesync_status              (only for px4_time_mode 'offset'; see __init__)
       TF odom -> base_link                  (wheel odometry, at the SAMPLE time)
  out: /preview/alignment  std_msgs/String JSON, reliable + transient_local (latched)
       TF map -> odom, 10 Hz, ONLY in state ALIGNED

Defaults are SAFE: heading_source 'none' (FC fused yaw is untrusted -- reply sec. 2) and
every limit unset => it never aligns. 'fc' uses vehicle_local_position.heading. 'fixture'
is the same source but REFUSED unless ROS_DOMAIN_ID=42 + LOCALHOST (offline tests).
COMPETING_TF: any map -> odom on /tf or /tf_static that we did not send -- before OR after
alignment -- is fatal. Every fatal error first INVALIDATES the active epoch (TF stops at
once), then reports. Status JSON is strict (no NaN/Infinity: non-finite -> null) and carries
`stamp` (heartbeat, when published) separately from `sample_stamp` (the GPS sample it used).
"""

import collections
import json
import math
import os

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleGlobalPosition, VehicleLocalPosition

from . import geo
from .alignment import Alignment, LIMIT_KEYS

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)


TF_STATIC_QOS = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                           history=HistoryPolicy.KEEP_LAST, depth=100)


def strict_json(v):
    """Non-finite floats -> None, recursively, so json.dumps(allow_nan=False) never fails."""
    if isinstance(v, float):
        return v if math.isfinite(v) else None
    if isinstance(v, dict):
        return {k: strict_json(x) for k, x in v.items()}
    if isinstance(v, (list, tuple)):
        return [strict_json(x) for x in v]
    return v


def is_map_odom(tr):
    return tr.header.frame_id.lstrip('/') == 'map' and tr.child_frame_id.lstrip('/') == 'odom'


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ProjectionNode(Node):
    def __init__(self):
        super().__init__('preview_projection')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.heading_source = p('heading_source', 'none')
        origin = (p('origin_lat', math.nan), p('origin_lon', math.nan), p('origin_h_ellipsoid', math.nan))
        self.origin_id = p('origin_id', '')
        limits = {k: p(k, math.nan) for k in LIMIT_KEYS if k != 'stable_samples'}
        limits = {k: (None if not math.isfinite(v) or v <= 0 else v) for k, v in limits.items()}
        ss = p('stable_samples', 0)
        limits['stable_samples'] = ss if ss > 0 else None
        mk = p('max_skew_s', math.nan)
        self.max_skew = mk if math.isfinite(mk) and mk > 0 else None
        self.fc_in_base = tuple(p('fc_in_base', [0.0, 0.0]))
        self.rate_hz = p('update_hz', 5.0)
        # MEASURED 2026-12-21 on the live link (read-only, 939 samples): the uXRCE bridge
        # already stamps PX4 messages in COMPANION/ROS time (rx - timestamp = 8.9 ms median,
        # p95 15.6). timesync_status.estimated_offset = PX4 boot clock - companion clock
        # (~ -1.8e15 us): informational only. 'synced' (default) uses timestamps as-is;
        # 'offset' is for a bridge that sends raw PX4 time: companion = px4 - offset.
        self.time_mode = p('px4_time_mode', 'synced')
        if self.time_mode not in ('synced', 'offset'):
            raise ValueError("px4_time_mode must be 'synced' or 'offset'")

        self.fatal = None
        if self.heading_source == 'fixture' and not (
                os.environ.get('ROS_DOMAIN_ID') == '42'
                and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') == 'LOCALHOST'):
            self.fatal = 'FIXTURE_SOURCE_OUTSIDE_FIXTURE'
        self.align = None
        if self.fatal is None:
            try:
                lc = geo.LocalCartesian(*origin, self.origin_id)
                self.align = Alignment(lc, limits, heading_source=self.heading_source,
                                       fc_in_base=self.fc_in_base)
            except ValueError as e:
                self.fatal = 'ORIGIN_INVALID'
                self.get_logger().error(f'origin rejected: {e}')

        self.glob = self.loc = self.att = self.ts = None
        self.create_subscription(VehicleGlobalPosition, '/fmu/out/vehicle_global_position',
                                 lambda m: setattr(self, 'glob', m), PX4_QOS)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 lambda m: setattr(self, 'loc', m), PX4_QOS)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude',
                                 lambda m: setattr(self, 'att', m), PX4_QOS)
        self.create_subscription(TimesyncStatus, '/fmu/out/timesync_status', self.on_ts, PX4_QOS)
        self.tfbuf = Buffer(cache_time=Duration(seconds=10))
        self.tfl = TransformListener(self.tfbuf, self)
        self.tfb = TransformBroadcaster(self)
        self.own_stamps = collections.deque(maxlen=200)     # our own map->odom stamps (20 s)
        self.create_subscription(TFMessage, '/tf', lambda m: self.on_tf(m, False), 100)
        self.create_subscription(TFMessage, '/tf_static', lambda m: self.on_tf(m, True), TF_STATIC_QOS)
        self.pub = self.create_publisher(String, '/preview/alignment', LATCHED)
        self.last_status = None
        self.clock_warned = False
        self.last_emit = None
        self.ts_rx = None
        self.started = self.get_clock().now()
        self.create_timer(1.0 / self.rate_hz, self.tick)
        self.create_timer(0.1, self.publish_tf)
        self.get_logger().info(f'preview projection: origin {self.origin_id or "(none)"} '
                               f'heading_source {self.heading_source}, '
                               f'limits {"SET" if all(v is not None for v in limits.values()) else "MISSING -> fail closed"}')

    def on_tf(self, msg, static):
        """A map->odom we did not send = a second authority, aligned or not: fatal now."""
        for tr in msg.transforms:
            if is_map_odom(tr) and (static or (tr.header.stamp.sec, tr.header.stamp.nanosec)
                                    not in self.own_stamps) and self.fatal != 'COMPETING_TF':
                self.get_logger().error(f'another node publishes map -> odom'
                                        f'{" (static)" if static else ""}: invalidating, refusing to align')
                self.fatal = 'COMPETING_TF'
                self.tick()

    # -- time --------------------------------------------------------------------
    def on_ts(self, m):
        self.ts = m
        self.ts_rx = self.get_clock().now()

    def px4_to_ros(self, px4_us):
        """PX4 message timestamp [us] -> ROS Time (see px4_time_mode above). A result more
        than 5 s from now is a clock fault, not a sample: None (=> SENSOR_STALE)."""
        if self.time_mode == 'synced':
            us = int(px4_us)
        else:
            if self.ts is None or self.ts_rx is None or \
                    (self.get_clock().now() - self.ts_rx).nanoseconds > 2e9:
                return None
            us = int(px4_us) - int(self.ts.estimated_offset)
        t = Time(nanoseconds=us * 1000, clock_type=self.get_clock().clock_type)
        if abs((self.get_clock().now() - t).nanoseconds) > 5e9:
            if not self.clock_warned:
                self.get_logger().error(f'PX4 timestamps are {(self.get_clock().now() - t).nanoseconds * 1e-9:.0f} s '
                                        f'from ROS time (px4_time_mode={self.time_mode}): refusing them')
                self.clock_warned = True
            return None
        return t

    def input_time(self, m):
        """(sample Time, age_s) for one PX4 input, or None. timestamp and timestamp_sample are
        checked SEPARATELY: both must map to ROS time, the sample may not be later than the
        publish time, and neither may be in the future by more than max_skew. A small
        negative age within max_skew is transport jitter and counts as 0."""
        if self.max_skew is None:
            return None
        t_pub, t_smp = self.px4_to_ros(m.timestamp), self.px4_to_ros(m.timestamp_sample)
        if t_pub is None or t_smp is None or (t_smp - t_pub).nanoseconds * 1e-9 > self.max_skew:
            return None
        now = self.get_clock().now()
        age = (now - t_smp).nanoseconds * 1e-9
        if (now - t_pub).nanoseconds * 1e-9 < -self.max_skew or age < -self.max_skew:
            return None
        return t_smp, max(age, 0.0)

    # -- main loop ---------------------------------------------------------------
    def tick(self):
        # Any unexpected error => permanent INTERNAL_ERROR: TF stops, status says so.
        # (2026-12-21: a clock-type TypeError used to kill the node silently and leave
        # its last status latched -- indistinguishable from a live one.)
        try:
            self._tick()
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f'INTERNAL_ERROR: {type(e).__name__}: {e}')
            self.fatal = 'INTERNAL_ERROR'
            self._tick()

    def _tick(self):
        if self.fatal:
            if self.align is not None:      # epoch moves (if ALIGNED) BEFORE we report
                self.align.invalidate(self.fatal)
                return self.emit(dict(self.align.status(), sample_stamp=None))
            return self.emit({'state': 'UNALIGNED', 'reason': self.fatal, 'epoch': 0,
                              'session_id': None, 'origin_id': self.origin_id or None, 'map_odom': None})
        g, l, a = self.glob, self.loc, self.att
        if l is None or a is None:
            return self.emit(dict(self.align.status(), reason='WAITING_FOR_PX4'))
        if g is None:
            # PX4 does not publish vehicle_global_position at all without a GPS fix
            # (measured indoors 2026-12-21: 0 msgs in 20 s while local position flowed).
            return self.emit(dict(self.align.status(), reason='GPS_DEGRADED'))
        s = dict(lat=g.lat, lon=g.lon, lat_lon_valid=bool(g.lat_lon_valid), xy_valid=bool(l.xy_valid),
                 dead_reckoning=bool(g.dead_reckoning or l.dead_reckoning), eph=float(g.eph),
                 heading=float(l.heading), heading_valid=bool(l.heading_good_for_control),
                 # NaN / inf / negative variance => NaN error => HEADING_UNTRUSTED (never 0)
                 heading_err=(math.sqrt(float(l.heading_var)) if math.isfinite(float(l.heading_var))
                              and float(l.heading_var) >= 0.0 else math.nan),
                 sample_us=int(g.timestamp_sample),
                 xy_reset=l.xy_reset_counter, heading_reset=l.heading_reset_counter,
                 lat_lon_reset=g.lat_lon_reset_counter, quat_reset=a.quat_reset_counter,
                 ref_timestamp=l.ref_timestamp)
        times = [self.input_time(m) for m in (g, l, a)]    # attitude too: a frozen stream hides quat resets
        t_sample = times[0][0] if all(times) else None
        skew_ok = self.max_skew is not None and \
            abs(int(g.timestamp_sample) - int(l.timestamp_sample)) * 1e-6 <= self.max_skew
        odom = None
        if t_sample is not None and skew_ok:
            tr = None
            try:
                tr = self.tfbuf.lookup_transform('odom', 'base_link', t_sample)
            except Exception:
                # The PX4 sample is usually a few ms NEWER than the last wheel TF (no bracket
                # yet). Accept the latest wheel TF only if it is within max_skew of the sample;
                # anything older is rejected (stale odom must not be glued to fresh GPS).
                try:
                    last = self.tfbuf.lookup_transform('odom', 'base_link', Time(clock_type=t_sample.clock_type))
                    gap = abs((Time.from_msg(last.header.stamp, clock_type=t_sample.clock_type)
                               - t_sample).nanoseconds) * 1e-9
                    tr = last if gap <= self.max_skew else None
                except Exception:
                    tr = None
            if tr is not None:
                odom = (tr.transform.translation.x, tr.transform.translation.y, yaw_of(tr.transform.rotation))
        s['timestamp_ok'] = t_sample is not None and skew_ok and odom is not None
        s['age_s'] = max(x[1] for x in times) if all(times) else math.inf
        self.align.update(s, odom if odom is not None else (0.0, 0.0, 0.0))
        st = self.align.status()
        if st['state'] == 'ALIGNED' and odom is not None:
            mb = self.align.map_base(odom)
            st['base_map'] = {'x': mb[0], 'y': mb[1], 'yaw': mb[2]}
        st['eph'] = s['eph']
        st['sample_stamp'] = t_sample.nanoseconds * 1e-9 if t_sample is not None else None
        self.emit(st)

    def emit(self, st):
        """Publish on every change AND as a 1 Hz heartbeat (fresh 'stamp'): consumers must
        treat a status older than ~2 s as no alignment at all."""
        key = (st['state'], st['reason'], st['epoch'])
        now = self.get_clock().now()
        if key == self.last_status and self.last_emit is not None and \
                (now - self.last_emit).nanoseconds < 1e9:
            return
        changed = key != self.last_status
        self.last_status, self.last_emit = key, now
        st = dict(st)
        st.setdefault('sample_stamp', None)
        st['stamp'] = self.get_clock().now().nanoseconds * 1e-9
        self.pub.publish(String(data=json.dumps(strict_json(st), allow_nan=False)))
        if changed:   # two call sites: rclpy refuses one call site changing severity
            msg = f"alignment {st['state']} / {st['reason']} epoch {st['epoch']}"
            if st['state'] == 'ALIGNED':
                self.get_logger().info(msg)
            else:
                self.get_logger().warn(msg)

    def publish_tf(self):
        if self.fatal or self.align is None or self.align.state != 'ALIGNED':
            return
        x, y, t = self.align.map_odom
        m = TransformStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        self.own_stamps.append((m.header.stamp.sec, m.header.stamp.nanosec))
        m.header.frame_id, m.child_frame_id = 'map', 'odom'
        m.transform.translation.x, m.transform.translation.y = x, y
        m.transform.rotation.z, m.transform.rotation.w = math.sin(t / 2), math.cos(t / 2)
        self.tfb.sendTransform(m)


def main():
    rclpy.init()
    n = ProjectionNode()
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
