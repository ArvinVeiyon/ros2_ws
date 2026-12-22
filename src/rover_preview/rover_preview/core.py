"""Core checks for the motion-free route preview. Pure Python: no ROS, no I/O.

Used by tools/preview_fixture_check.py now and by the PREVIEW_ONLY service later,
so the fixture tests exactly the code the service will run. Contract and reasons:
pxlabs_docs/codex/outbox/2026-12-22_reply_preview_service_design.md and the
Windows Codex design it answers (inbox/2026-12-22_preview_service_design.md).

Grid values follow nav_msgs/OccupancyGrid as Nav2 publishes a costmap:
-1 = unknown (NO_INFORMATION), 100 = lethal (also what the keepout filter
writes), 99 = inscribed, 1..98 = inflation, 0 = free. Only 100 blocks the
FOOTPRINT; 99 is a centre-point concept and the footprint test replaces it.

Every check is CONSERVATIVE: a cell counts as touched if any part of it could
lie under the (padded) footprint. Wrong in the safe direction only.
"""

import hashlib
import math
import struct

LETHAL = 100
UNKNOWN = -1

# Same body as every rover_nav2 config: 0.730 x 0.450 m about base_link.
FOOTPRINT = ((0.345, 0.225), (0.345, -0.225), (-0.385, -0.225), (-0.385, 0.225))
MIN_TURN_RADIUS = 0.30      # == autonav_mode mode.hpp kMinTurnRadius. MOVE TOGETHER.
# Float margin ONLY. Smac DUBIN turns at exactly the minimum radius, which re-measures
# as 0.29999.. from the published poses. Codex review 12-22: 2 mm let 0.299 through,
# so it is now 0.1 mm. v1's 10 % slack (which passed 0.27) stays gone.
RADIUS_EPS = 1e-4
PIN_TOLERANCE = 0.30        # [m] final pose to the requested pin (Codex proposal)
# Arrival heading at the pin: TWO 5 deg Smac bins. Codex proposed one (5 deg); at
# 0.10 m cells Smac arrived 7.5-8.1 deg off (fixture 2026-12-21). QGC sends NO
# heading -- the pin yaw is only the START_TO_PIN hint -- and the end-arc check
# below already rejects any arrival the rover cannot drive. Up for Codex review.
# Accepted by Codex 12-22 for the position-only START_TO_PIN hint ONLY.
YAW_TOLERANCE = math.radians(10.0)
# Smac (smoother off) publishes one pose per motion primitive with its exact heading.
# Between two poses the rover drives ONE constant-curvature primitive, whose chord points
# exactly along the mean of its end yaws. Measured on real output (planner fixture
# 2026-12-22, 178 segments): lattice primitives 0.00 deg; the analytic-expansion end, yaws
# rounded to 5 deg bins, <= 5.55 deg; one genuine defect 30 deg (yaw 60 -> 60 moving along
# 30 = crabbing). The review's 0/80/0 deg straight line is 40 deg. Replaces "cos <= 0"
# (90 deg, no sideways margin at all). Up for Codex review.
PRIMITIVE_TOL = math.radians(10.0)
# Smac 1.3.12 yaw encoding (source read 2026-12-23, nav2_preview.yaml 72 bins = 5 deg):
# lattice-primitive poses carry EXACT integer bins; analytic-expansion poses are normalised to
# [0, 2pi) then FLOORED (getAngleFromBin takes unsigned int), so their published yaw is 0..5
# deg BELOW the true one; start/goal are rounded (+-2.5). Hence a segment's published yaw
# CHANGE is off the true one by < one bin, and a published yaw is within one bin of the true.
YAW_BIN = math.radians(5.0)      # == 2 pi / angle_quantization_bins. MOVE TOGETHER.
# Longest gap between consecutive poses we accept: the arc bound in sweep() and the
# 3-point radius both assume dense poses (Smac publishes one per ~0.10 m cell).
MAX_SEGMENT_M = 0.25
# path start vs the rover's REAL pose (one 0.10 m Smac cell).
START_TOL_M = 0.10


def wrap(a):
    """Angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Grid:
    """A frozen copy of a costmap. Axis-aligned (Nav2 costmaps never rotate)."""

    def __init__(self, width, height, resolution, origin_x, origin_y, data):
        if len(data) != width * height:
            raise ValueError(f'data has {len(data)} cells, expected {width * height}')
        self.width, self.height = int(width), int(height)
        self.resolution = float(resolution)
        self.origin_x, self.origin_y = float(origin_x), float(origin_y)
        self.data = tuple(int(v) for v in data)

    @classmethod
    def from_msg(cls, msg):
        i = msg.info
        return cls(i.width, i.height, i.resolution,
                   i.origin.position.x, i.origin.position.y, msg.data)

    @property
    def snapshot_id(self):
        """Stable hash of geometry + every cell. Two equal grids share an ID."""
        h = hashlib.sha256(struct.pack('<IIddd', self.width, self.height, self.resolution,
                                       self.origin_x, self.origin_y))
        h.update(bytes((v & 0xff) for v in self.data))
        return h.hexdigest()[:16]

    def cell(self, x, y):
        """(i, j) of the cell containing (x, y), half-open bounds; None if outside."""
        i = math.floor((x - self.origin_x) / self.resolution)
        j = math.floor((y - self.origin_y) / self.resolution)
        if 0 <= i < self.width and 0 <= j < self.height:
            return i, j
        return None

    def value(self, i, j):
        return self.data[j * self.width + i]

    def value_at(self, x, y):
        c = self.cell(x, y)
        return None if c is None else self.value(*c)


def footprint_polygon(x, y, yaw, pad=0.0, footprint=FOOTPRINT):
    """World-frame corners of the footprint at a pose, grown outward by `pad` m."""
    c, s = math.cos(yaw), math.sin(yaw)
    out = []
    for fx, fy in footprint:
        fx += math.copysign(pad, fx)
        fy += math.copysign(pad, fy)
        out.append((x + c * fx - s * fy, y + s * fx + c * fy))
    return out


def _inside(px, py, poly):
    """Even-odd point-in-polygon."""
    inside = False
    n = len(poly)
    for k in range(n):
        x1, y1 = poly[k]
        x2, y2 = poly[(k + 1) % n]
        if (y1 > py) != (y2 > py):
            if px < x1 + (py - y1) * (x2 - x1) / (y2 - y1):
                inside = not inside
    return inside


def footprint_cells(grid, x, y, yaw, pad=0.0, footprint=FOOTPRINT):
    """Cells the footprint may touch, or None if any part leaves the grid.

    Conservative: the polygon is grown by half a cell diagonal and a cell counts
    if its CENTRE falls inside -- so every cell that overlaps the true polygon
    is included.
    """
    poly = footprint_polygon(x, y, yaw, pad + grid.resolution * math.sqrt(0.5), footprint)
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    lo = grid.cell(min(xs), min(ys))
    hi = grid.cell(max(xs), max(ys))
    if lo is None or hi is None:
        return None
    r = grid.resolution
    cells = []
    for j in range(lo[1], hi[1] + 1):
        cy = grid.origin_y + (j + 0.5) * r
        for i in range(lo[0], hi[0] + 1):
            if _inside(grid.origin_x + (i + 0.5) * r, cy, poly):
                cells.append((i, j))
    return cells


def touched(grid, x, y, yaw, value, pad=0.0, footprint=FOOTPRINT):
    """Centres of footprint cells holding `value` (diagnostics)."""
    r = grid.resolution
    return [(round(grid.origin_x + (i + 0.5) * r, 3), round(grid.origin_y + (j + 0.5) * r, 3))
            for i, j in (footprint_cells(grid, x, y, yaw, pad, footprint) or []) if grid.value(i, j) == value]


def pose_check(grid, x, y, yaw, pad=0.0, footprint=FOOTPRINT):
    """'OUTSIDE' | 'LETHAL' | 'UNKNOWN' | 'OBSERVED' for the footprint at one pose."""
    cells = footprint_cells(grid, x, y, yaw, pad, footprint)
    if cells is None:
        return 'OUTSIDE'
    vals = [grid.value(i, j) for i, j in cells]
    if LETHAL in vals:
        return 'LETHAL'
    if UNKNOWN in vals:
        return 'UNKNOWN'
    return 'OBSERVED'


def goal_precheck(grid, x, y, yaw, pad=0.0, footprint=FOOTPRINT):
    """Before ANY planner call (Smac 1.3.12 never checks the goal itself).

    Returns (reason, nav2_code):
      ('OK', None)                 goal footprint observed free -> strict pass
      ('GOAL_UNKNOWN', None)       touches unknown -> skip strict, permissive only
      ('GOAL_OCCUPIED', 206)       touches lethal (obstacle or keepout) -> REJECT
      ('GOAL_OUTSIDE_MAP', 204)    leaves the rolling window -> PARTIAL, pin only
    """
    c = pose_check(grid, x, y, yaw, pad, footprint)
    return {'OUTSIDE': ('GOAL_OUTSIDE_MAP', 204), 'LETHAL': ('GOAL_OCCUPIED', 206),
            'UNKNOWN': ('GOAL_UNKNOWN', None), 'OBSERVED': ('OK', None)}[c]


def start_precheck(grid, x, y, yaw, pad=0.0, footprint=FOOTPRINT):
    c = pose_check(grid, x, y, yaw, pad, footprint)
    return {'OUTSIDE': ('START_OUTSIDE_MAP', 203), 'LETHAL': ('START_OCCUPIED', 205),
            'UNKNOWN': ('OK', None), 'OBSERVED': ('OK', None)}[c]


def samples(poses, step, pad=0.0, footprint=FOOTPRINT, min_radius=MIN_TURN_RADIUS):
    """Sample poses along a path for a swept-footprint test: yields (k, x, y, yaw, grow).

    Each segment k -> k+1 is subdivided until translation + corner_radius * |dyaw| is at
    most `step`. `grow` makes the samples cover the WHOLE interval, not just the sampled
    instants (Codex review 12-22, item 3): grow the footprint by it and test only samples.
      * substep/2: no body point moves more than one substep between two samples, so
        every point of the motion is within substep/2 of one of them;
      * R - sqrt(R^2 - L^2/4), R = R_min: the rover drives an ARC between published
        poses, not their chord; on a minor arc of radius >= R_min (validate_path) the
        body leaves the chord by at most this sagitta (Codex 12-23: L^2/(8R) is BELOW it);
      * corner * max(e, YAW_BIN): published yaws are within one bin of the true ones
        (Smac encoding, above) -- an endpoint bound INDEPENDENT of the mean error e (the
        chord vs the mean of the end yaws, <= PRIMITIVE_TOL after validate_path); e
        covers a segment off by more than rounding. Rotating the body by an angle moves
        no point more than corner * angle.
    The final pose is sampled on its own.
    """
    corner = max(math.hypot(abs(fx) + pad, abs(fy) + pad) for fx, fy in footprint)
    for k in range(len(poses)):
        x0, y0, a0 = poses[k]
        if k + 1 < len(poses):
            x1, y1, a1 = poses[k + 1]
        else:
            x1, y1, a1 = x0, y0, a0
        L, da = math.hypot(x1 - x0, y1 - y0), wrap(a1 - a0)
        e = abs(primitive_error(poses[k], (x1, y1, a1))) if L > 1e-6 else 0.0
        travel = L + corner * abs(da)
        n = max(1, math.ceil(travel / step))
        sag = min_radius - math.sqrt(max(min_radius ** 2 - L * L / 4.0, 0.0)) if L < 2 * min_radius \
            else min_radius + L / 2.0           # no minor arc: validate_path rejects it anyway
        grow = pad + travel / n / 2.0 + sag + corner * min(max(e, YAW_BIN), math.pi / 2)
        for t in range(n + (1 if k + 1 == len(poses) else 0)):
            f = t / n
            yield k, x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da, grow


def sweep(grid, poses, pad=0.0, footprint=FOOTPRINT):
    """Swept-footprint check along a path, between poses as well as at them (see samples()).

    Returns dict: conflict = index of the first pose whose segment touches
    LETHAL or leaves the grid (None if clean); first_unknown = index of the first
    pose whose segment touches UNKNOWN (None if all observed); samples.
    """
    first_unknown = None
    n = 0
    for k, x, y, a, grow in samples(poses, grid.resolution / 2.0, pad, footprint):
        c = pose_check(grid, x, y, a, grow, footprint)
        n += 1
        if c in ('LETHAL', 'OUTSIDE'):
            return {'conflict': k, 'reason': c, 'first_unknown': first_unknown, 'samples': n}
        if c == 'UNKNOWN' and first_unknown is None:
            first_unknown = k
    return {'conflict': None, 'reason': None, 'first_unknown': first_unknown, 'samples': n}


def dedupe(poses, eps_xy=1e-6, eps_yaw=1e-3):
    """Drop a pose identical (position AND yaw) to the one before it."""
    out = []
    for p in poses:
        if out and math.hypot(p[0] - out[-1][0], p[1] - out[-1][1]) < eps_xy \
                and abs(wrap(p[2] - out[-1][2])) < eps_yaw:
            continue
        out.append(p)
    return out


def primitive_error(p0, p1, start_yaw=None):
    """Chord heading p0 -> p1 minus the mean of its end yaws [rad]: 0 for an exact
    constant-curvature primitive. start_yaw overrides p0's yaw (the rover's real one)."""
    a0 = p0[2] if start_yaw is None else start_yaw
    h = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    return wrap(h - (a0 + wrap(p1[2] - a0) / 2.0))


def validate_path(poses, pin, pin_yaw, min_radius=MIN_TURN_RADIUS,
                  pin_tol=PIN_TOLERANCE, yaw_tol=YAW_TOLERANCE, start_pose=None):
    """Kinematic + endpoint checks on the FINAL path, endpoints included.

    poses: [(x, y, yaw)] in map. start_pose: the rover's REAL (x, y, yaw) when the path
    was requested -- the path must start there, and its yaw is the start heading (else
    poses[0] stands in). pin_yaw = the terminal yaw the planner was asked for.
    Returns (failures, stats); failures = [(reason, detail)], reason in
    INVALID_RESULT | KINEMATIC_LIMIT | ENDPOINT_MISMATCH.

    Identical adjacent poses are dropped first. Smac (smoother off) poses are motion-
    primitive endpoints with EXACT headings, so each segment is checked as the primitive
    it must be (Codex review 12-22, "use the actual primitive"):
      primitive     -- chord within PRIMITIVE_TOL of the mean of its end yaws (pose 0 uses
                       the rover's real heading). x = 0, 0.1, 0.2 with yaws 0/80/0 deg has
                       infinite radii and passes every forward test but fails here by
                       40 deg; reverse and sideways motion fail by >= 90.
                       ⚠️ A circle fit through POSITIONS is NOT a substitute: Smac emits
                       30 deg S-wiggles (yaw 30 -> 60 -> 30, chords 45/45) that look straight.
      gaps          -- no segment longer than MAX_SEGMENT_M.
      segment arc   -- bin-aware NECESSARY radius check per segment (Codex 12-23): a forward
                       circular primitive of chord L and yaw change d has radius
                       L / (2 sin(|d|/2)); with the published d off by < YAW_BIN, a segment
                       is a DEFINITE violation if L < 2 (R_min - eps) sin(max(0, |d| - YAW_BIN)/2).
                       Catches an interior S-turn of two 0.10 m / 30 deg arcs (0.193 m) between
                       straights, which every other ruler passed. Passing it does NOT
                       certify the radius (ambiguous within one bin).
      circle_radius -- three-point circumradius over every position triple (radius
                       ruler: yaws are rounded to 5 deg bins in the analytic-expansion end,
                       which makes a per-primitive radius read 0.27 on a 0.30 m Dubins arc).
      end arcs      -- arc from the start heading into the first segment, and from the
                       last segment into the pin at pin_yaw: L / (2 sin|dev|).
      arrival       -- the last pose's yaw (exact: the primitive's end heading) vs
                       pin_yaw, within yaw_tol.
    The sweep (samples()) grows each segment by its primitive error, so the swept body
    covers the yaw rounding too. Position radii and end arcs are DIAGNOSTICS of the
    planner output; they do not by themselves prove continuous motion (Codex).
    """
    fails = []
    if len(poses) < 2:
        return [('INVALID_RESULT', f'{len(poses)} poses')], {}
    for k, p in enumerate(poses):
        if not all(math.isfinite(v) for v in p):
            return [('INVALID_RESULT', f'non-finite pose {k}')], {}
    if start_pose is not None and not all(math.isfinite(v) for v in start_pose):
        return [('INVALID_RESULT', 'non-finite start pose')], {}
    poses = dedupe(poses)

    # In-place rotations first (zero-length segments with a yaw change): never allowed.
    moving = [poses[0]]
    for k in range(1, len(poses)):
        (x0, y0, a0), (x1, y1, a1) = moving[-1], poses[k]
        if math.hypot(x1 - x0, y1 - y0) < 1e-6:
            fails.append(('KINEMATIC_LIMIT', f'yaw change {math.degrees(wrap(a1 - a0)):.1f} '
                          f'deg in place at pose {k - 1}'))
            continue
        moving.append(poses[k])
    if len(moving) < 2:
        return fails + [('INVALID_RESULT', 'path has no length')], {}
    poses = moving

    start_yaw = poses[0][2] if start_pose is None else start_pose[2]
    if start_pose is not None:
        d0 = math.hypot(poses[0][0] - start_pose[0], poses[0][1] - start_pose[1])
        if d0 > START_TOL_M:
            fails.append(('INVALID_RESULT', f'path starts {d0:.2f} m from the rover (> {START_TOL_M})'))

    segs = []
    worst_prim, prim_at = 0.0, None
    seg_r_fail = None
    for k in range(len(poses) - 1):
        (x0, y0, a0), (x1, y1, a1) = poses[k], poses[k + 1]
        L = math.hypot(x1 - x0, y1 - y0)
        h = math.atan2(y1 - y0, x1 - x0)
        e = abs(primitive_error(poses[k], poses[k + 1], start_yaw if k == 0 else None))
        if e > worst_prim:
            worst_prim, prim_at = e, k
        d = abs(wrap(a1 - (start_yaw if k == 0 else a0)))
        if seg_r_fail is None and \
                L < 2.0 * (min_radius - RADIUS_EPS) * math.sin(max(0.0, d - YAW_BIN) / 2.0):
            seg_r_fail = (k, L, d)
        if L > MAX_SEGMENT_M:
            fails.append(('INVALID_RESULT', f'gap {L:.2f} m between poses {k} and {k + 1} '
                          f'(> {MAX_SEGMENT_M})'))
        segs.append((k, L, h))
    if seg_r_fail is not None:
        k, L, d = seg_r_fail
        fails.append(('KINEMATIC_LIMIT', f'segment {k}: {L:.3f} m chord turning {math.degrees(d):.0f} deg '
                      f'= radius {L / (2 * math.sin(d / 2)):.3f} m < {min_radius} m (even allowing one '
                      f'{math.degrees(YAW_BIN):.0f} deg yaw bin)'))
    if worst_prim > PRIMITIVE_TOL:
        a0 = start_yaw if prim_at == 0 else poses[prim_at][2]
        fails.append(('KINEMATIC_LIMIT', f'reverse/sideways motion at pose {prim_at}: chord '
                      f'{math.degrees(worst_prim):.1f} deg off its primitive (yaw '
                      f'{math.degrees(a0):.0f} -> {math.degrees(poses[prim_at + 1][2]):.0f})'))

    min_circle, circle_at = math.inf, None
    for k in range(len(poses) - 2):
        (ax, ay, _), (bx, by, _), (cx, cy, _) = poses[k], poses[k + 1], poses[k + 2]
        ab, bc, ca = (math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by),
                      math.hypot(ax - cx, ay - cy))
        area2 = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))   # 2 x area
        if area2 < 1e-12:
            continue
        rc = ab * bc * ca / (2.0 * area2)
        if rc < min_circle:
            min_circle, circle_at = rc, k + 1

    def end_arc(L, d):
        return math.inf if abs(math.sin(d)) < 1e-9 else L / (2.0 * abs(math.sin(d)))

    _, L0, h0 = segs[0]
    _, L1, h1 = segs[-1]
    start_dev = wrap(h0 - start_yaw)            # rover heading vs first segment
    end_dev = wrap(pin_yaw - h1)                # last CHORD vs requested yaw
    start_arc, end_arc_r = end_arc(L0, start_dev), end_arc(L1, end_dev)
    arrival_err = wrap(pin_yaw - poses[-1][2])

    if min_circle < min_radius - RADIUS_EPS:
        fails.append(('KINEMATIC_LIMIT', f'3-point radius {min_circle:.4f} m < {min_radius} m '
                      f'at pose {circle_at}'))
    if start_arc < min_radius - RADIUS_EPS:
        fails.append(('KINEMATIC_LIMIT', f'start arc {start_arc:.3f} m: first segment '
                      f'{math.degrees(start_dev):.1f} deg off the rover heading'))
    if end_arc_r < min_radius - RADIUS_EPS:
        fails.append(('KINEMATIC_LIMIT', f'end arc {end_arc_r:.3f} m: arrives '
                      f'{math.degrees(end_dev):.1f} deg off the requested yaw'))

    xe, ye, _ = poses[-1]
    dist = math.hypot(xe - pin[0], ye - pin[1])
    if dist > pin_tol:
        fails.append(('ENDPOINT_MISMATCH', f'end {dist:.2f} m from pin (> {pin_tol})'))
    if abs(arrival_err) > yaw_tol:
        fails.append(('ENDPOINT_MISMATCH', f'arrival heading off by {math.degrees(abs(arrival_err)):.1f} deg'))
    return fails, {'min_circle_radius': min_circle, 'circle_at': circle_at, 'n': len(poses),
                   'start_arc': start_arc, 'end_arc': end_arc_r,
                   'start_dev_deg': math.degrees(start_dev), 'end_dev_deg': math.degrees(arrival_err),
                   'arrival_err_deg': math.degrees(arrival_err),
                   'max_primitive_err_deg': math.degrees(worst_prim), 'end_dist': dist}


def terminal_yaw(start_xy, pin_xy):
    """QGC sends no heading: face along start -> pin (heading_policy START_TO_PIN).
    None if the pin coincides with the start (ALREADY_AT_GOAL)."""
    dx, dy = pin_xy[0] - start_xy[0], pin_xy[1] - start_xy[1]
    if math.hypot(dx, dy) < 1e-3:
        return None
    return math.atan2(dy, dx)
