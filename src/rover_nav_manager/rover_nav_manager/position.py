"""One position for everybody: outdoor GPS or indoor map match, never blended. Pure logic, no ROS.

Purpose (Vinoth, 2026-12-25): the rover's main job is outdoor navigation with GPS; saved maps are the indoor /
no-GPS side of the same thing. So Start, missions, zones and the display ask THIS module, not RTAB-Map or PX4.

  select()   the operator's place decides the source: a saved map -> 'map', an outdoor site -> 'gps'. There is no
             automatic switching: that needs both frames registered to each other first (a later step).
  update()   (after EVERY source update, with a NEW report each time: one report is judged once) takes the source's own verdict (localisation.LocMonitor, rover_preview Alignment) as a Report and
             returns the public position line.

  finding    selected, no confirmed position yet              no pose shown
  valid      confirmed, fresh, error within limits            the ONLY state with drive_valid
  estimated  confirmation went quiet: last confirmed pose     display only, greyed, with its age;
             carried by wheel odometry, for a short while     NEVER drive_valid
  invalid    contradiction (jump, reset, two localisers),     no pose shown until confirmed again
             or the estimate ran out

`epoch` changes whenever poses before and after are not comparable or the right to drive is gained or lost: a
route or marker from another epoch is dropped. Every doubtful value (NaN, None, negative, wrong reference) is
"not valid". ⚠️ The Position limits are provisional: measure them (outdoor GPS error, odometry drift) first.
"""

import math
import random
from dataclasses import dataclass

from .localisation import carry

FRAME = {'map': 'map', 'gps': 'site_enu'}
# Silence, not contradiction: the last pose is still worth showing. Everything else hides it at once, also GPS
# SENSOR_STALE: Alignment reports a sample clock running backwards (FC reboot) under that name too.
QUIET = {'map': ('match_too_old', 'rtabmap_silent', 'pose_stale', 'confirming'), 'gps': ('GPS_DEGRADED', 'HEADING_UNTRUSTED')}


def start_refusal(line, epoch=None, sha256=None):
    """What the operator saw when pressing Start, against the position now: (reason, facts) or None.
    Both are always needed (Codex 12-25, F2); a position that is not there never matches one that was."""
    line = line or {}
    facts = {'epoch': line.get('epoch'), 'sha256': line.get('reference_id')}
    if epoch is None or sha256 is None:
        return 'guard_missing', facts
    if sha256 != facts['sha256']:
        return 'map_changed', facts
    if epoch != facts['epoch']:
        return 'position_changed', facts
    return None


@dataclass
class PositionLimits:
    fix_max_age_s: float = 5.0         # Vinoth 12-24 (map); the same for GPS until measured
    xy_error_max_m: float = 0.5
    yaw_error_max_rad: float = math.radians(10.0)
    estimate_max_s: float = 20.0       # display only
    estimate_max_m: float = 3.0
    report_max_age_s: float = 1.0      # a report replayed or left over proves nothing


@dataclass
class Report:
    """What a source says now. problem None = confirmed. pose = (x, y, yaw) in the source's frame."""
    source: str
    reference_id: str
    problem: str = 'no_report'
    pose: tuple = None
    fix_age_s: float = math.inf
    xy_error_m: float = math.nan
    yaw_error_rad: float = math.nan
    latlon: tuple = None
    at: float = -math.inf              # monotonic time it was made
    token: tuple = (None, 0)           # (session, count of losses): a loss and return between two calls shows here


def finite(vals, n):
    return isinstance(vals, (tuple, list)) and len(vals) == n and all(
        isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in vals)


def within(v, limit):
    return finite((v,), 1) and 0.0 <= v <= limit


class PositionArbiter:
    def __init__(self, limits=None):
        self.limits = limits or PositionLimits()
        self.source = self.reference_id = None
        self.epoch = random.randrange(1, 1 << 30)      # an epoch from before a restart never matches
        self.state, self.reason, self.now = 'invalid', 'nothing_selected', -math.inf
        self.last = None                               # (map pose, odom pose, time of its FIX) of the last VALID line
        self.token = None                              # the source's token at that line
        self.newest = -math.inf                        # `at` of the newest report judged

    def select(self, source, reference_id):
        """The operator opened a map (its image sha256) or a site (its origin id); None, None = closed."""
        if source is not None and (source not in FRAME or not reference_id):
            raise ValueError('source must be map or gps, with a reference_id')
        if (source, reference_id) == (self.source, self.reference_id):
            return
        self.source, self.reference_id, self.last = source, reference_id, None
        self.newest = -math.inf
        self.epoch += 1
        self.state, self.reason = ('finding', 'starting') if source else ('invalid', 'nothing_selected')

    def age(self, r):
        """Age of the fix NOW: its age in the report + the age of the report."""
        return r.fix_age_s + self.now - r.at if finite((r.fix_age_s, r.at), 2) else math.inf

    def _problem(self, r):
        L = self.limits
        if r is None:
            return 'no_report'
        if r.source != self.source or r.reference_id != self.reference_id:
            return 'wrong_reference'
        if not within(self.now - r.at, L.report_max_age_s):
            return 'report_stale'
        if r.at <= self.newest:
            return 'report_out_of_order'           # a contradiction may have been reported since
        self.newest = r.at
        if r.problem is not None:
            return r.problem
        if not finite(r.pose, 3):
            return 'no_pose'
        if not within(self.age(r), L.fix_max_age_s) or not within(r.fix_age_s, L.fix_max_age_s):
            return 'fix_too_old'
        if not within(r.xy_error_m, L.xy_error_max_m):
            return 'xy_error_too_high'
        if not within(r.yaw_error_rad, L.yaw_error_max_rad):
            return 'yaw_error_too_high'
        return None

    def _estimate(self, now, odom):
        """Last confirmed pose carried by the wheels, or None when it is not worth showing any more."""
        if self.last is None or not finite(odom, 3):
            return None
        pose, odom0, t = self.last
        if not 0.0 <= now - t <= self.limits.estimate_max_s or \
                math.hypot(odom[0] - odom0[0], odom[1] - odom0[1]) > self.limits.estimate_max_m:
            return None
        return carry(pose, odom0, odom)

    def update(self, now, stamp, report, odom):
        """now = monotonic s, stamp = wall s for the line, odom = odom->base_link now or None."""
        before, problem, pose, lost_between = self.state, 'nothing_selected', None, False
        self.now = now
        if self.source:
            problem = self._problem(report)
            if problem is None and not finite(odom, 3):
                problem = 'no_odometry'                # the drive itself runs on odom->base_link
            if problem is None:
                pose, self.state = tuple(report.pose), 'valid'
                lost_between = before == 'valid' and report.token != self.token
                self.last, self.token = (pose, tuple(odom), now - self.age(report)), report.token
            else:
                quiet = problem in QUIET[self.source] or problem in ('fix_too_old', 'no_report', 'report_stale')
                # One loss is this silence itself; more, or another session, hides a contradiction.
                if problem in QUIET[self.source] and self.token is not None:
                    quiet = report.token[0] == self.token[0] and report.token[1] - self.token[1] in (0, 1)
                pose = self._estimate(now, odom) if quiet and before in ('valid', 'estimated') else None
                if pose:
                    self.state = 'estimated'
                else:
                    self.state = 'finding' if before == 'finding' else 'invalid'
                    self.last = None
        else:
            self.state = 'invalid'
        self.reason = problem
        if (before == 'valid') != (self.state == 'valid') or (before == 'estimated' and self.state == 'invalid') or \
                lost_between:
            self.epoch += 1
        ok, r = self.state == 'valid', report
        num = lambda v, d: round(v, d) if finite((v,), 1) else None                        # noqa: E731
        age = self.age(r) if ok else now - self.last[2] if pose else None
        return {'source': self.source or 'none', 'state': self.state, 'frame_id': FRAME.get(self.source),
                'reference_id': self.reference_id, 'epoch': self.epoch, 'stamp': num(stamp, 3),
                'x': num(pose[0], 3) if pose else None, 'y': num(pose[1], 3) if pose else None,
                'yaw': num(math.atan2(math.sin(pose[2]), math.cos(pose[2])), 4) if pose else None,
                'lat': r.latlon[0] if ok and finite(r.latlon, 2) else None,
                'lon': r.latlon[1] if ok and finite(r.latlon, 2) else None,
                'fix_age_s': num(age, 1), 'xy_error_m': num(r.xy_error_m, 2) if ok else None,
                'yaw_error_rad': num(r.yaw_error_rad, 3) if ok else None, 'drive_valid': ok, 'reason': self.reason}


def map_report(sha256, loc, now, tf_pose, odom, xy_error_m, yaw_error_rad, problem=None):
    """Report from localisation.LocMonitor; `problem` = the caller's own objection, first. The errors are the measured ones of the map setup, not RTAB-Map's."""
    verdict = loc.problem(now, tf_pose, odom)              # always asked: it may expire the evidence, counting a loss
    problem = problem or verdict
    if problem == 'confirming' and loc.lost_reason not in (None, *QUIET['map']):
        problem = loc.lost_reason                          # confirming again after a contradiction, not after silence
    return Report('map', sha256, problem, tf_pose, now - loc.fix_t, xy_error_m, yaw_error_rad, None, now,
                  (id(loc), loc.losses))


def gps_report(alignment, sample, odom, now, latlon=None):
    """Report from rover_preview Alignment and the PX4 sample it just judged. latlon = the pose itself as lat/lon
    (NOT the PX4 fix, which differs by lever arm and residual), or None."""
    status, s = alignment.status(), sample or {}
    ok = status['state'] == 'ALIGNED'
    pose = alignment.map_base(odom) if ok and finite(odom, 3) else None
    return Report('gps', status['origin_id'], None if ok else status['reason'], pose,
                  s.get('age_s', math.inf), s.get('eph', math.nan), s.get('heading_err', math.nan),
                  latlon, now, (status['session_id'], status['epoch']))
