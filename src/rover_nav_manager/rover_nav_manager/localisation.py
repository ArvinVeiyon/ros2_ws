"""Is the rover localised on the saved map? Pure logic, no ROS (Codex review 2026-12-24, findings 2, 3, 5).

RTAB-Map gives, per processed frame, /info (was a match with the map ACCEPTED?) and /localization_pose with
the SAME header stamp. One accepted match proves little: it can be the wrong place. So:

  acquire  confirm_n matches in a row (a frame without a match does not reset the row), over at least
           confirm_span_s, that ALL agree with each other once carried forward by wheel odometry.
  keep     every later match is compared with the reference carried by odometry. Off by more than jump_m /
           jump_rad => LOST (latched in `losses`), and acquisition starts again from that match. Also LOST:
           /info silent for info_stale_s, or no match for match_max_s. One frame never brings it back.
  wheels   everything above is carried by wheel odometry, so odometry that restarts, steps further than the
           rover can move, or has a gap voids the evidence at once (12-25: a restart moved the shown pose by
           metres while it stayed valid, until the next match).
  use      the map->base_link TF that Nav2 drives on must equal reference + odometry too, so a TF that is
           older or newer than the matches is never trusted.

Poses are compared AT THE ROVER, not as map->odom: a small yaw change there moves a far-away odom origin
by metres. ⚠️ Repeated, consistent matches in a look-alike place still pass: the operator confirms the
marker on the map before the first Start.
"""

import math
from dataclasses import dataclass


@dataclass
class LocLimits:
    confirm_n: int = 3
    confirm_span_s: float = 1.0
    jump_m: float = 0.30
    jump_rad: float = math.radians(15.0)
    info_stale_s: float = 2.5          # silent this long => not localised (longest gap on replayed drives: 1.9 s)
    match_max_s: float = 5.0           # no accepted match this long => all evidence is void
    odom_gap_s: float = 1.0            # wheels silent this long => movement in between is unknown
    odom_max_mps: float = 3.0          # far above what the rover can do: only a restart or a fault is faster
    odom_max_radps: float = 6.0
    odom_slack_m: float = 0.15         # half of jump_m: a smaller step cannot move the pose past the jump rule
    odom_slack_rad: float = math.radians(7.5)


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def carry(ref, odom_ref, odom_now):
    """Map pose `ref`, taken at odometry pose `odom_ref`, carried to `odom_now`."""
    return compose(ref, compose(inverse(odom_ref), odom_now))


def apart(a, b):
    d = a[2] - b[2]
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.atan2(math.sin(d), math.cos(d)))


class LocMonitor:
    def __init__(self, limits=None):
        self.limits = limits or LocLimits()
        self.losses = 0                    # +1 on every loss: the node latches it, however short it was
        self.lost_reason = None
        self.info_t = -math.inf            # monotonic receipt of the last /info
        self.ref_id = self.stamp = None
        self.odom = None                   # (stamp, odom->base_link) last seen
        self._clear()

    def _clear(self):
        self.acquired = False
        self.ref = None                    # (map pose, odometry pose) of the last agreed match
        self.row = []                      # [(stamp, map pose, odometry pose)] while acquiring
        self.fix_t = -math.inf             # monotonic time of the last agreed match
        self.match_stamp = None            # stamp of the last match used: older ones arriving late are dropped

    def reset(self, reason):
        """RTAB-Map restarted, or another one took over: nothing seen so far counts any more."""
        if self.acquired or self.row:
            self.losses += 1
        self.lost_reason = reason
        self.ref_id = self.stamp = None
        self._clear()

    def on_odom(self, stamp, odom):
        """Newest odom->base_link, as often as possible and BEFORE problem(). A step no rover can make => LOST."""
        last, self.odom = self.odom, (stamp, odom)
        if last is None or stamp == last[0]:
            return
        L, dt = self.limits, stamp - last[0]
        d, a = apart(odom, last[1])
        # written so that a NaN counts as a bad step
        if not (0.0 < dt <= L.odom_gap_s and d <= L.odom_max_mps * dt + L.odom_slack_m
                and a <= L.odom_max_radps * dt + L.odom_slack_rad):
            self.reset('odometry_reset')

    def expire(self, now):
        """Evidence does not survive a silence: whatever comes after it starts from zero."""
        if not (self.acquired or self.row):
            return
        if now - self.info_t > self.limits.info_stale_s:
            self.reset('rtabmap_silent')
        elif self.acquired and now - self.fix_t > self.limits.match_max_s:
            self.reset('match_too_old')

    def on_info(self, now, stamp, ref_id):
        """Every /info, before its pose is known. False = drop the frame (duplicate)."""
        self.expire(now)
        if self.stamp is not None:
            if stamp == self.stamp:
                return False
            if stamp < self.stamp or ref_id < self.ref_id:
                self.reset('rtabmap_restarted')
        self.stamp, self.ref_id, self.info_t = stamp, ref_id, now
        return True

    def _agree(self, pose, odom, ref):
        d, a = apart(pose, carry(ref[0], ref[1], odom))
        return d <= self.limits.jump_m and a <= self.limits.jump_rad      # NaN => False

    def on_match(self, taken, stamp, pose, odom):
        """An ACCEPTED match. taken = monotonic time of the frame; odom = odom->base_link AT its stamp."""
        if not all(math.isfinite(v) for v in (*pose, *odom)):
            return
        if self.match_stamp is not None and stamp <= self.match_stamp:
            return
        if self.acquired:
            if self._agree(pose, odom, self.ref):
                self.ref, self.fix_t, self.match_stamp = (pose, odom), taken, stamp
                return
            self.losses += 1
            self.lost_reason = 'position_jump'
            self._clear()
        self.row = [r for r in self.row if stamp - r[0] <= self.limits.match_max_s]     # old evidence is void too
        if not all(self._agree(pose, odom, r[1:]) for r in self.row):
            self.row = []
        self.row.append((stamp, pose, odom))
        self.match_stamp = stamp
        if len(self.row) >= self.limits.confirm_n and stamp - self.row[0][0] >= self.limits.confirm_span_s:
            self.acquired, self.ref, self.fix_t = True, (pose, odom), taken
            self.row, self.lost_reason = [], None

    def problem(self, now, tf_pose, odom_now):
        """None = the pose Nav2 uses is confirmed by the map; else why not. (Match age is core's rule.)"""
        self.expire(now)
        if now - self.info_t > self.limits.info_stale_s:
            return 'rtabmap_silent'
        if not self.acquired:
            return 'confirming' if self.row else (self.lost_reason or 'no_match')
        if tf_pose is None or odom_now is None or not self._agree(tf_pose, odom_now, self.ref):
            return 'tf_mismatch'
        return None
