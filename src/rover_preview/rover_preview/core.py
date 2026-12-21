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
# Float/discretisation margin ONLY. Smac DUBIN turns at exactly the minimum radius,
# which re-measures as 0.29999.. from the published poses. 2 mm, not a tolerance:
# v1's 10 % slack (which passed 0.27) stays gone.
RADIUS_EPS = 0.002
PIN_TOLERANCE = 0.30        # [m] final pose to the requested pin (Codex proposal)
# Arrival heading at the pin: TWO 5 deg Smac bins. Codex proposed one (5 deg); at
# 0.10 m cells Smac arrived 7.5-8.1 deg off (fixture 2026-12-21). QGC sends NO
# heading -- the pin yaw is only the START_TO_PIN hint -- and the end-arc check
# below already rejects any arrival the rover cannot drive. Up for Codex review.
YAW_TOLERANCE = math.radians(10.0)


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


def footprint_cells(grid, x, y, yaw, pad=0.0):
    """Cells the footprint may touch, or None if any part leaves the grid.

    Conservative: the polygon is grown by half a cell diagonal and a cell counts
    if its CENTRE falls inside -- so every cell that overlaps the true polygon
    is included.
    """
    poly = footprint_polygon(x, y, yaw, pad + grid.resolution * math.sqrt(0.5))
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


def touched(grid, x, y, yaw, value, pad=0.0):
    """Centres of footprint cells holding `value` (diagnostics)."""
    r = grid.resolution
    return [(round(grid.origin_x + (i + 0.5) * r, 3), round(grid.origin_y + (j + 0.5) * r, 3))
            for i, j in (footprint_cells(grid, x, y, yaw, pad) or []) if grid.value(i, j) == value]


def pose_check(grid, x, y, yaw, pad=0.0):
    """'OUTSIDE' | 'LETHAL' | 'UNKNOWN' | 'OBSERVED' for the footprint at one pose."""
    cells = footprint_cells(grid, x, y, yaw, pad)
    if cells is None:
        return 'OUTSIDE'
    vals = [grid.value(i, j) for i, j in cells]
    if LETHAL in vals:
        return 'LETHAL'
    if UNKNOWN in vals:
        return 'UNKNOWN'
    return 'OBSERVED'


def goal_precheck(grid, x, y, yaw, pad=0.0):
    """Before ANY planner call (Smac 1.3.12 never checks the goal itself).

    Returns (reason, nav2_code):
      ('OK', None)                 goal footprint observed free -> strict pass
      ('GOAL_UNKNOWN', None)       touches unknown -> skip strict, permissive only
      ('GOAL_OCCUPIED', 206)       touches lethal (obstacle or keepout) -> REJECT
      ('GOAL_OUTSIDE_MAP', 204)    leaves the rolling window -> PARTIAL, pin only
    """
    c = pose_check(grid, x, y, yaw, pad)
    return {'OUTSIDE': ('GOAL_OUTSIDE_MAP', 204), 'LETHAL': ('GOAL_OCCUPIED', 206),
            'UNKNOWN': ('GOAL_UNKNOWN', None), 'OBSERVED': ('OK', None)}[c]


def start_precheck(grid, x, y, yaw, pad=0.0):
    c = pose_check(grid, x, y, yaw, pad)
    return {'OUTSIDE': ('START_OUTSIDE_MAP', 203), 'LETHAL': ('START_OCCUPIED', 205),
            'UNKNOWN': ('OK', None), 'OBSERVED': ('OK', None)}[c]


def sweep(grid, poses, pad=0.0, footprint=FOOTPRINT):
    """Swept-footprint check along a path, between poses as well as at them.

    Each segment is subdivided until translation + corner_radius * |dyaw| is at
    most half a cell, so no cell between samples can be skipped.
    Returns dict: conflict = index of the first pose whose segment touches
    LETHAL or leaves the grid (None if clean); first_unknown = index of the first
    pose whose segment touches UNKNOWN (None if all observed); samples.
    """
    corner = max(math.hypot(abs(fx) + pad, abs(fy) + pad) for fx, fy in footprint)
    step = grid.resolution / 2.0
    first_unknown = None
    samples = 0
    for k in range(len(poses)):
        x0, y0, a0 = poses[k]
        if k + 1 < len(poses):
            x1, y1, a1 = poses[k + 1]
        else:
            x1, y1, a1 = x0, y0, a0
        da = wrap(a1 - a0)
        n = max(1, math.ceil((math.hypot(x1 - x0, y1 - y0) + corner * abs(da)) / step))
        for t in range(n + (1 if k + 1 == len(poses) else 0)):
            f = t / n
            c = pose_check(grid, x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da, pad)
            samples += 1
            if c in ('LETHAL', 'OUTSIDE'):
                return {'conflict': k, 'reason': c, 'first_unknown': first_unknown,
                        'samples': samples}
            if c == 'UNKNOWN' and first_unknown is None:
                first_unknown = k
    return {'conflict': None, 'reason': None, 'first_unknown': first_unknown,
            'samples': samples}


def validate_path(poses, pin, pin_yaw, min_radius=MIN_TURN_RADIUS,
                  pin_tol=PIN_TOLERANCE, yaw_tol=YAW_TOLERANCE):
    """Kinematic + endpoint checks on the FINAL (smoothed) path, endpoints included.

    poses: [(x, y, yaw)] in map; poses[0] = start (its yaw is the rover's real
    heading), pin_yaw = the terminal yaw the planner was asked for.
    Returns (failures, stats); failures = [(reason, detail)], reason in
    INVALID_RESULT | KINEMATIC_LIMIT | ENDPOINT_MISMATCH.

    Radius is measured from POSITIONS, never from the published yaws: after Smac
    smoothing the interior orientations are re-estimated and off by several
    degrees (fixture 2026-12-21: yaw steps of 15 deg read as a 0.27 m radius on a
    path whose positions hold 0.30 m). Two rulers:
      circle_radius -- three-point circumradius over every position triple.
      end arcs      -- the tangent arc from the START pose (its yaw) to the
                       second point, and from the second-to-last point into the
                       pin at pin_yaw: L / (2 sin|bearing - yaw|). This is where a
                       smoother breaks the requested headings.
    Published yaws are still used for direction: a segment pointing backwards
    against its pose yaw is reverse/sideways motion.
    """
    fails = []
    if len(poses) < 2:
        return [('INVALID_RESULT', f'{len(poses)} poses')], {}
    for k, p in enumerate(poses):
        if not all(math.isfinite(v) for v in p):
            return [('INVALID_RESULT', f'non-finite pose {k}')], {}

    segs = []   # (k, length, heading) of every non-degenerate segment
    for k in range(len(poses) - 1):
        (x0, y0, a0), (x1, y1, a1) = poses[k], poses[k + 1]
        L = math.hypot(x1 - x0, y1 - y0)
        if L < 1e-6:
            if abs(wrap(a1 - a0)) > 1e-3:
                fails.append(('KINEMATIC_LIMIT', f'yaw change {math.degrees(wrap(a1 - a0)):.1f} '
                              f'deg in place at pose {k}'))
            continue
        h = math.atan2(y1 - y0, x1 - x0)
        if math.cos(wrap(h - a0)) <= 0.0 or math.cos(wrap(h - a1)) <= 0.0:
            fails.append(('KINEMATIC_LIMIT', f'reverse/sideways motion at pose {k}'))
        segs.append((k, L, h))
    if not segs:
        return fails + [('INVALID_RESULT', 'path has no length')], {}

    min_circle, circle_at = math.inf, None
    for k in range(len(poses) - 2):
        (ax, ay, _), (bx, by, _), (cx, cy, _) = poses[k], poses[k + 1], poses[k + 2]
        ab, bc, ca = (math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by),
                      math.hypot(ax - cx, ay - cy))
        area2 = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))   # 2 x area
        if ab < 1e-6 or bc < 1e-6 or area2 < 1e-12:
            continue
        rc = ab * bc * ca / (2.0 * area2)
        if rc < min_circle:
            min_circle, circle_at = rc, k + 1

    def end_arc(L, d):
        return math.inf if abs(math.sin(d)) < 1e-9 else L / (2.0 * abs(math.sin(d)))

    _, L0, h0 = segs[0]
    _, L1, h1 = segs[-1]
    start_dev = wrap(h0 - poses[0][2])          # rover heading vs first segment
    end_dev = wrap(pin_yaw - h1)                # last CHORD vs requested yaw
    start_arc, end_arc_r = end_arc(L0, start_dev), end_arc(L1, end_dev)
    # Arrival TANGENT, not chord: on an arc a chord points half its turn behind
    # the tangent (7 cm on a 0.30 m arc = 6.7 deg -- that read as a 5-7 deg
    # "mismatch" on every correct path, fixture 2026-12-21). Extrapolate the last
    # two chords: exact for a constant-curvature end.
    arrival = h1 + (wrap(h1 - segs[-2][2]) / 2.0 if len(segs) > 1 else 0.0)
    arrival_err = wrap(pin_yaw - arrival)

    if min_circle < min_radius - RADIUS_EPS:
        fails.append(('KINEMATIC_LIMIT', f'3-point radius {min_circle:.3f} m < {min_radius} m '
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
                   'end_dist': dist}


def terminal_yaw(start_xy, pin_xy):
    """QGC sends no heading: face along start -> pin (heading_policy START_TO_PIN).
    None if the pin coincides with the start (ALREADY_AT_GOAL)."""
    dx, dy = pin_xy[0] - start_xy[0], pin_xy[1] - start_xy[1]
    if math.hypot(dx, dy) < 1e-3:
        return None
    return math.atan2(dy, dx)
