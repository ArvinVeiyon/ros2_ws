"""map <- odom alignment state machine for the preview. Pure Python, no ROS.

Contract: outbox/2026-12-22_reply_preview_service_design.md (sec. 1-2) and the Codex
design it answers (step 2). Rules, in the order update() applies them:

  * Start UNALIGNED. Missing limits FAIL CLOSED (LIMITS_MISSING) -- set them from replay.
  * heading_source 'none' (the default -- the FC fused yaw is untrusted, sec. 2 blocker)
    never aligns: HEADING_UNTRUSTED. Every preview is then refused POSE_INVALID.
  * Any change in the estimator reset counters or the local reference timestamp =
    ESTIMATOR_RESET. Stale input = SENSOR_STALE. Invalid / dead-reckoned / imprecise GPS =
    GPS_DEGRADED. Heading invalid or too uncertain = HEADING_UNTRUSTED.
  * The EPOCH changes on every transition INTO and OUT OF ALIGNED, never otherwise: one
    transition per fault episode, however long the fault lasts. A preview result carries
    its epoch; any other epoch means it is stale and is dropped.
  * After a fault, `stable_samples` consecutive good samples re-align with a FRESH
    map->odom. That never revives an old preview -- QGC must resubmit.
  * While ALIGNED, map->odom is held FIXED (one authority, no silent re-estimation).
    Each sample predicts map->base through it; disagreement with GPS beyond
    max_jump_m = ALIGNMENT_JUMP. Wheel odom (odom->base) is never reset.
"""

import math
import uuid

from .geo import heading_to_enu_yaw, wrap

LIMIT_KEYS = ('max_eph_m', 'max_heading_err_rad', 'max_age_s', 'max_jump_m', 'stable_samples')
COUNTER_KEYS = ('xy_reset', 'heading_reset', 'lat_lon_reset', 'quat_reset', 'ref_timestamp')
HEADING_SOURCES = ('none', 'fc', 'fixture')   # 'cog' (GPS course over ground) to come


def se2_compose(a, b):
    """a o b for (x, y, yaw)."""
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return ax + c * bx - s * by, ay + s * bx + c * by, wrap(at + bt)


def se2_inverse(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return -c * x - s * y, s * x - c * y, wrap(-t)


class Alignment:
    def __init__(self, origin, limits, heading_source='none', fc_in_base=(0.0, 0.0),
                 session_id=None):
        """origin: geo.LocalCartesian. limits: dict with LIMIT_KEYS (None/missing = fail closed).
        fc_in_base: where PX4's position refers to, in base_link [m] (TBD -- measure)."""
        if heading_source not in HEADING_SOURCES:
            raise ValueError(f'heading_source must be one of {HEADING_SOURCES}')
        self.origin = origin
        self.limits = dict(limits or {})
        self.heading_source = heading_source
        self.fc_in_base = fc_in_base
        self.session_id = session_id or uuid.uuid4().hex[:12]
        self.state, self.reason, self.epoch = 'UNALIGNED', 'STARTUP', 0
        self.map_odom = None
        self._counters = None
        self._good = 0

    # -- public ---------------------------------------------------------------------
    def status(self):
        return {'state': self.state, 'reason': self.reason, 'epoch': self.epoch,
                'session_id': self.session_id, 'origin_id': self.origin.origin_id,
                'map_odom': self.map_odom}

    def update(self, s, odom_base):
        """s: dict sample (see _quality). odom_base: (x, y, yaw) of base_link in odom at the
        SAME sample time. Returns the status dict if the state/epoch changed, else None."""
        before = (self.state, self.reason, self.epoch)
        fault = self._fault(s)
        if fault is None and self.state == 'ALIGNED':
            fault = self._jump(s, odom_base)
        if fault:
            self._good = 0
            if self.state == 'ALIGNED':
                self.epoch += 1
                self.state, self.map_odom = 'INVALIDATED', None
            self.reason = fault
        else:
            self._good += 1
            if self.state != 'ALIGNED' and self._good >= self.limits['stable_samples']:
                map_base = self._map_base(s)
                self.map_odom = se2_compose(map_base, se2_inverse(odom_base))
                self.epoch += 1
                self.state, self.reason = 'ALIGNED', 'OK'
        return self.status() if (self.state, self.reason, self.epoch) != before else None

    def map_base(self, odom_base):
        """Rover pose in map through the held transform (None unless ALIGNED)."""
        return None if self.map_odom is None else se2_compose(self.map_odom, odom_base)

    # -- internals ------------------------------------------------------------------
    def _fault(self, s):
        if any(self.limits.get(k) is None for k in LIMIT_KEYS):
            return 'LIMITS_MISSING'
        counters = tuple(s.get(k) for k in COUNTER_KEYS)
        reset = self._counters is not None and counters != self._counters
        self._counters = counters
        if reset:
            return 'ESTIMATOR_RESET'
        L = self.limits
        if not s.get('timestamp_ok', False) or s.get('age_s', math.inf) > L['max_age_s']:
            return 'SENSOR_STALE'
        if not (s.get('lat_lon_valid') and s.get('xy_valid')) or s.get('dead_reckoning', True) \
                or not math.isfinite(s.get('eph', math.inf)) or s['eph'] > L['max_eph_m']:
            return 'GPS_DEGRADED'
        for k in ('lat', 'lon'):
            if not math.isfinite(s.get(k, math.nan)):
                return 'GPS_DEGRADED'
        if self.heading_source == 'none' or not s.get('heading_valid', False) \
                or not math.isfinite(s.get('heading', math.nan)) \
                or s.get('heading_err', math.inf) > L['max_heading_err_rad']:
            return 'HEADING_UNTRUSTED'
        return None

    def _map_base(self, s):
        e, n, _ = self.origin.forward(s['lat'], s['lon'])
        yaw = heading_to_enu_yaw(s['heading'])
        fx, fy = self.fc_in_base
        c, sn = math.cos(yaw), math.sin(yaw)
        return e - (c * fx - sn * fy), n - (sn * fx + c * fy), yaw

    def _jump(self, s, odom_base):
        px, py, pt = self.map_base(odom_base)
        gx, gy, gt = self._map_base(s)
        if math.hypot(gx - px, gy - py) > self.limits['max_jump_m']:
            return 'ALIGNMENT_JUMP'
        return None
