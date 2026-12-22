#!/usr/bin/env python3
"""Offline fixture for the preview PROJECTION node (rover_preview/projection_node.py). ~2 min.

Safety class: read-only / host. REFUSES unless ROS_DOMAIN_ID=42 + ROS_AUTOMATIC_DISCOVERY_RANGE=
LOCALHOST: it publishes FAKE PX4 topics and a fake odom->base_link that live nodes would consume.

    export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 tools/preview_projection_fixture.py

Each scenario starts a FRESH node (own process group, killed after, leftovers checked):
  N1 defaults (heading_source none)        -> UNALIGNED/HEADING_UNTRUSTED, no map->odom TF
  N2 fixture heading, limits missing       -> UNALIGNED/LIMITS_MISSING, no TF
  N3 fixture heading + limits              -> ALIGNED epoch 1; map->base_link = GPS truth (<5 cm)
     heading reset counter +1              -> INVALIDATED/ESTIMATOR_RESET epoch 2, TF stops
     good again                            -> ALIGNED epoch 3 (no false COMPETING_TF from our own
                                              cached transform)
     eph 5 m                               -> INVALIDATED/GPS_DEGRADED epoch 4
     PX4 sample time frozen                -> stays INVALIDATED (SENSOR_STALE latched, no epoch bump)
  N5 raw unsynced PX4 timestamps (57-year gap) -> SENSOR_STALE, never ALIGNED
  N6 no vehicle_global_position at all (indoors)  -> UNALIGNED/GPS_DEGRADED
  N7 ALIGNED, then a foreign map->odom on /tf  -> INVALIDATED/COMPETING_TF, epoch BUMPED, TF stops
  N8 heading_var NaN                           -> HEADING_UNTRUSTED, never ALIGNED
  N9 ALIGNED, then attitude stream frozen      -> INVALIDATED/SENSOR_STALE (GPS + local still fresh)
  N4 another node already publishes map->odom -> COMPETING_TF, never ALIGNED, never publishes
  Z3 every status message is strict JSON (no NaN / Infinity) and carries stamp + sample_stamp
  Z2 the node's own log has no traceback / INTERNAL_ERROR (a crash used to be silent)
"""

import json
import math
import os
import signal
import subprocess
import sys
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from px4_msgs.msg import TimesyncStatus, VehicleAttitude, VehicleGlobalPosition, VehicleLocalPosition
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformBroadcaster, TransformListener

ORIGIN = (12.90045, 80.2012, -80.0)
NORTH_10M = ORIGIN[0] + 10.0 / 110575.0          # ~10 m north at this latitude
ODOM = (2.0, 1.0, 0.0)                           # base_link in odom
# Like the REAL bridge (measured 2026-12-21): message timestamps are already in ROS time;
# estimated_offset = PX4 boot clock - companion clock (large, negative). RAW_HRT mimics a
# bridge that would send raw PX4 boot time instead (scenario N5).
BOOT_US = 1_800_000_000                          # fake FC up for 30 min
PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
LATCHED = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
LIMITS = ['-p', 'max_eph_m:=1.0', '-p', 'max_heading_err_rad:=0.0873', '-p', 'max_age_s:=0.5',
          '-p', 'max_jump_m:=1.0', '-p', 'max_yaw_resid_rad:=0.1745', '-p', 'stable_samples:=3',
          '-p', 'max_skew_s:=0.1']
ORIGIN_P = ['-p', f'origin_lat:={ORIGIN[0]}', '-p', f'origin_lon:={ORIGIN[1]}',
            '-p', f'origin_h_ellipsoid:={ORIGIN[2]}', '-p', 'origin_id:=fixture_field']


class FakePX4(Node):
    def __init__(self):
        super().__init__('fake_px4_fixture')
        self.g_pub = self.create_publisher(VehicleGlobalPosition, '/fmu/out/vehicle_global_position', PX4_QOS)
        self.l_pub = self.create_publisher(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1', PX4_QOS)
        self.a_pub = self.create_publisher(VehicleAttitude, '/fmu/out/vehicle_attitude', PX4_QOS)
        self.t_pub = self.create_publisher(TimesyncStatus, '/fmu/out/timesync_status', PX4_QOS)
        self.tfb = TransformBroadcaster(self)
        self.static = StaticTransformBroadcaster(self)
        self.status = []
        self.raw = []          # every message as sent, for the strict-JSON check (Z3)
        self.create_subscription(String, '/preview/alignment', self.on_status, LATCHED)
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.st = dict(lat=NORTH_10M, lon=ORIGIN[1], heading=math.pi / 2, eph=0.3, heading_reset=0, freeze=None)
        self.create_timer(0.05, self.publish)

    def on_status(self, m):
        self.raw.append(m.data)
        self.status.append(json.loads(m.data))

    def px4_now(self):
        ros_us = int(self.get_clock().now().nanoseconds // 1000)
        return BOOT_US if self.st.get('raw_hrt') else ros_us

    def publish(self):
        now = self.get_clock().now()
        t = self.px4_now() if self.st['freeze'] is None else self.st['freeze']
        g = VehicleGlobalPosition(timestamp=t, timestamp_sample=t, lat=self.st['lat'], lon=self.st['lon'],
                                  alt_ellipsoid=ORIGIN[2], lat_lon_valid=True, alt_valid=True,
                                  eph=self.st['eph'], dead_reckoning=False)
        l = VehicleLocalPosition(timestamp=t, timestamp_sample=t, xy_valid=True, heading=self.st['heading'],
                                 heading_var=self.st.get('heading_var', 1e-4), heading_good_for_control=True,
                                 heading_reset_counter=self.st['heading_reset'], ref_timestamp=12345,
                                 dead_reckoning=False)
        ta = self.st['att_freeze'] if self.st.get('att_freeze') is not None else t
        a = VehicleAttitude(timestamp=ta, timestamp_sample=ta, q=[1.0, 0.0, 0.0, 0.0])
        ros_us = int(now.nanoseconds // 1000)
        ts = TimesyncStatus(timestamp=t, estimated_offset=BOOT_US - ros_us, round_trip_time=5000)
        for p, m in ((self.g_pub, g), (self.l_pub, l), (self.a_pub, a), (self.t_pub, ts)):
            if p is self.g_pub and self.st.get('no_global'):
                continue        # real PX4 indoors: no global position at all
            p.publish(m)
        tr = TransformStamped()
        tr.header.stamp = now.to_msg()
        tr.header.frame_id, tr.child_frame_id = 'odom', 'base_link'
        tr.transform.translation.x, tr.transform.translation.y = ODOM[0], ODOM[1]
        tr.transform.rotation.w = 1.0
        trs = [tr]
        if self.st.get('foreign_tf'):        # a second map->odom authority (N7)
            fo = TransformStamped()
            fo.header.stamp = now.to_msg()
            fo.header.frame_id, fo.child_frame_id = 'map', 'odom'
            fo.transform.rotation.w = 1.0
            trs.append(fo)
        self.tfb.sendTransform(trs)

    def spin_for(self, s):
        t0 = time.time()
        while time.time() - t0 < s:
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_status(self, pred, timeout):
        t0 = time.time()
        while time.time() - t0 < timeout:
            rclpy.spin_once(self, timeout_sec=0.02)
            if self.status and pred(self.status[-1]):
                return self.status[-1]
        return self.status[-1] if self.status else None

    def map_odom_age(self):
        """Seconds since the newest map->odom, or None if there is none."""
        try:
            tr = self.buf.lookup_transform('map', 'odom', Time())
        except Exception:
            return None
        return (self.get_clock().now() - Time.from_msg(tr.header.stamp)).nanoseconds * 1e-9

    def map_base(self):
        tr = self.buf.lookup_transform('map', 'base_link', Time())
        q = tr.transform.rotation
        return (tr.transform.translation.x, tr.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


NODE_LOG = os.path.join(os.environ.get('TMPDIR', '/tmp'), 'preview_projection_fixture_node.log')


def node_pids():
    """PIDs whose ARGV is `python -m rover_preview.projection_node ...`. Reads /proc argv, not
    `pgrep -f`, which also matches any shell whose command TEXT mentions the module."""
    out = []
    for d in os.listdir('/proc'):
        if not d.isdigit():
            continue
        try:
            argv = open(f'/proc/{d}/cmdline', 'rb').read().split(b'\0')
        except OSError:
            continue
        if b'python' in os.path.basename(argv[0]) and argv[1:3] == [b'-m', b'rover_preview.projection_node']:
            out.append(int(d))
    return out


def start_node(extra):
    cmd = [sys.executable, '-m', 'rover_preview.projection_node', '--ros-args', *ORIGIN_P, *extra]
    log = open(NODE_LOG, 'a')
    log.write(f'=== {" ".join(extra)}\n'); log.flush()
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop_node(p):
    try:
        os.killpg(p.pid, signal.SIGTERM)
        p.wait(timeout=5)
    except Exception:
        os.killpg(p.pid, signal.SIGKILL)


def main():
    if os.environ.get('ROS_DOMAIN_ID') != '42' or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST':
        print('REFUSED: needs ROS_DOMAIN_ID=42 and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (fake PX4 topics + TF)')
        return 3
    if node_pids():
        print(f'REFUSED: a projection node is already running: {node_pids()}')
        return 3
    open(NODE_LOG, 'w').close()
    rclpy.init()
    f = FakePX4()
    results = []

    def check(name, ok, detail):
        ok = bool(ok)
        results.append(ok)
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)

    def no_fresh_tf():
        # The fixture's TF cache keeps an EARLIER scenario's map->odom for 10 s: the
        # requirement is "nothing fresh", not "nothing ever".
        age = f.map_odom_age()
        return age is None or age > 2.0

    def fmt(s):
        return 'none' if s is None else f"{s['state']}/{s['reason']} epoch {s['epoch']}"

    def scenario(extra, body):
        f.status.clear()
        f.st.update(lat=NORTH_10M, heading=math.pi / 2, eph=0.3, heading_reset=0, freeze=None, raw_hrt=False,
                    heading_var=1e-4, att_freeze=None, foreign_tf=False)
        p = start_node(extra)
        try:
            body()
        finally:
            stop_node(p)
            f.spin_for(1.0)

    def n1():
        s = f.wait_status(lambda s: s['reason'] == 'HEADING_UNTRUSTED', 15)
        f.spin_for(2.0)
        check('N1 default heading_source', s and s['state'] == 'UNALIGNED' and s['reason'] == 'HEADING_UNTRUSTED'
              and f.map_odom_age() is None, f'{fmt(s)}, map->odom {f.map_odom_age()}')
    scenario(LIMITS, n1)

    def n2():
        s = f.wait_status(lambda s: s['reason'] == 'LIMITS_MISSING', 15)
        f.spin_for(2.0)
        check('N2 limits missing', s and s['state'] == 'UNALIGNED' and s['reason'] == 'LIMITS_MISSING'
              and f.map_odom_age() is None,
              f'{fmt(s)}, map->odom {f.map_odom_age()}')
    scenario(['-p', 'heading_source:=fixture'], n2)

    def n3():
        s = f.wait_status(lambda s: s['state'] == 'ALIGNED', 15)
        f.spin_for(1.0)
        ok = s and s['state'] == 'ALIGNED' and s['epoch'] == 1
        try:
            x, y, t = f.map_base()
            err = math.hypot(x - 0.0, y - 10.0)
            det = f'{fmt(s)}; map->base_link ({x:.3f}, {y:.3f}, {math.degrees(t):.1f} deg) vs truth (0, 10, 0): {err*100:.1f} cm'
            ok = ok and err < 0.05 and abs(t) < 0.01
            ss = f.status[-1].get('sample_stamp')
            ok = ok and isinstance(ss, float) and 0.0 <= f.status[-1]['stamp'] - ss < 1.0
            det += f"; sample_stamp {f.status[-1]['stamp'] - ss if isinstance(ss, float) else ss} s before stamp"
        except Exception as e:
            ok, det = False, f'{fmt(s)}; no map->base_link: {e}'
        check('N3a aligns to GPS truth', ok, det)

        # (re-aligns ~0.6 s later: 3 good samples at 5 Hz -- the TF-stops check is in N3d,
        #  where the fault PERSISTS)
        f.st['heading_reset'] = 1
        s = f.wait_status(lambda s: s['state'] == 'INVALIDATED', 5)
        check('N3b heading reset -> invalidate', s and s['reason'] == 'ESTIMATOR_RESET' and s['epoch'] == 2,
              fmt(s))

        s = f.wait_status(lambda s: s['state'] == 'ALIGNED', 10)
        check('N3c realign, new epoch, no false COMPETING_TF', s and s['state'] == 'ALIGNED' and s['epoch'] == 3,
              fmt(s))

        f.st['eph'] = 5.0
        s = f.wait_status(lambda s: s['state'] == 'INVALIDATED', 5)
        f.spin_for(1.5)
        age = f.map_odom_age()
        check('N3d GPS degraded -> invalidate, map->odom STOPS', s and s['reason'] == 'GPS_DEGRADED'
              and s['epoch'] == 4 and f.status[-1]['state'] == 'INVALIDATED' and (age is None or age > 1.0),
              f'{fmt(s)}; newest map->odom {age if age is None else round(age, 2)} s old')

        f.st['eph'] = 0.3
        s = f.wait_status(lambda s: s['state'] == 'ALIGNED', 10)
        f.st['freeze'] = f.px4_now()
        s = f.wait_status(lambda s: s['state'] == 'INVALIDATED', 5)
        f.spin_for(2.0)
        last = f.status[-1]
        check('N3e PX4 time frozen -> stale, latched', s and s['reason'] == 'SENSOR_STALE'
              and last['epoch'] == s['epoch'] and last['state'] == 'INVALIDATED', f'{fmt(s)} -> {fmt(last)}')
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n3)

    def n5():
        f.st['raw_hrt'] = True
        s = f.wait_status(lambda s: s['reason'] == 'SENSOR_STALE', 10)
        f.spin_for(3.0)
        check('N5 raw (unsynced) PX4 timestamps -> never aligns', s and s['reason'] == 'SENSOR_STALE'
              and not any(x['state'] == 'ALIGNED' for x in f.status) and no_fresh_tf(),
              f"{fmt(s)}; ever aligned {any(x['state'] == 'ALIGNED' for x in f.status)}")
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n5)

    def n6():
        f.st['no_global'] = True
        s = f.wait_status(lambda s: s['reason'] == 'GPS_DEGRADED', 10)
        f.spin_for(2.0)
        check('N6 no vehicle_global_position (indoors) -> GPS_DEGRADED', s and s['state'] == 'UNALIGNED'
              and s['reason'] == 'GPS_DEGRADED' and no_fresh_tf(), fmt(s))
        f.st['no_global'] = False
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n6)

    def n7():
        s = f.wait_status(lambda s: s['state'] == 'ALIGNED', 15)
        e0 = s and s['epoch']
        f.st['foreign_tf'] = True
        s = f.wait_status(lambda s: s['reason'] == 'COMPETING_TF', 5)
        f.st['foreign_tf'] = False
        f.spin_for(3.0)
        own = f.map_odom_age()     # the foreign one stopped too: anything fresh = OURS still publishing
        check('N7 competing map->odom AFTER alignment -> invalidate', s and s['state'] == 'INVALIDATED'
              and s['epoch'] == (e0 or 0) + 1 and f.status[-1]['reason'] == 'COMPETING_TF'
              and (own is None or own > 2.0), f'{fmt(s)} (aligned epoch {e0}); newest map->odom {own} s')
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n7)

    def n8():
        f.st['heading_var'] = math.nan
        s = f.wait_status(lambda s: s['reason'] == 'HEADING_UNTRUSTED', 10)
        f.spin_for(3.0)
        check('N8 heading_var NaN -> HEADING_UNTRUSTED', s and s['reason'] == 'HEADING_UNTRUSTED'
              and not any(x['state'] == 'ALIGNED' for x in f.status) and no_fresh_tf(), fmt(s))
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n8)

    def n9():
        s = f.wait_status(lambda s: s['state'] == 'ALIGNED', 15)
        f.st['att_freeze'] = f.px4_now()
        s = f.wait_status(lambda s: s['state'] == 'INVALIDATED', 5)
        check('N9 attitude frozen -> SENSOR_STALE', s and s['reason'] == 'SENSOR_STALE', fmt(s))
    scenario(LIMITS + ['-p', 'heading_source:=fixture'], n9)

    def n4():
        tr = TransformStamped()
        tr.header.frame_id, tr.child_frame_id = 'map', 'odom'
        tr.transform.rotation.w = 1.0
        f.static.sendTransform(tr)
        f.spin_for(1.0)
        p = start_node(LIMITS + ['-p', 'heading_source:=fixture'])
        try:
            s = f.wait_status(lambda s: s['reason'] == 'COMPETING_TF', 15)
            f.spin_for(3.0)
            check('N4 competing map->odom', s and s['reason'] == 'COMPETING_TF'
                  and not any(x['state'] == 'ALIGNED' for x in f.status), f'{fmt(s)}; ever aligned: '
                  f"{any(x['state'] == 'ALIGNED' for x in f.status)}")
        finally:
            stop_node(p)
    f.status.clear()
    n4()

    left = node_pids()
    check('Z  no node left running', not left, left or 'clean')
    bad = [r for r in f.raw if 'NaN' in r or 'Infinity' in r]
    nostamp = [r for r in map(json.loads, f.raw) if 'stamp' not in r or 'sample_stamp' not in r]
    check('Z3 strict JSON, stamp + sample_stamp in every status', f.raw and not bad and not nostamp,
          f'{len(f.raw)} msgs, {len(bad)} with NaN/Infinity, {len(nostamp)} missing a stamp field')
    errs = [l.strip() for l in open(NODE_LOG) if 'Traceback' in l or 'INTERNAL_ERROR' in l]
    check('Z2 node never crashed / never INTERNAL_ERROR', not errs, f'{len(errs)} in {NODE_LOG}')
    print(f'{sum(results)}/{len(results)} passed', flush=True)
    f.destroy_node()
    rclpy.shutdown()
    return 0 if all(results) else 1


if __name__ == '__main__':
    sys.exit(main())
