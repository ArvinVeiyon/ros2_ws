"""Unit tests for rover_preview.core -- synthetic grids, no ROS.  pytest -q"""

import math

import pytest

from rover_preview import core

R = 0.05


def grid(fill=0, w=200, h=200, ox=-5.0, oy=-5.0):
    return core.Grid(w, h, R, ox, oy, [fill] * (w * h))


def paint(g, x0, y0, x1, y1, v):
    data = list(g.data)
    for j in range(g.height):
        for i in range(g.width):
            cx, cy = g.origin_x + (i + 0.5) * R, g.origin_y + (j + 0.5) * R
            if x0 <= cx <= x1 and y0 <= cy <= y1:
                data[j * g.width + i] = v
    return core.Grid(g.width, g.height, R, g.origin_x, g.origin_y, data)


def arc(radius, sweep_rad, n=60, x0=0.0, y0=0.0):
    """Left-turning arc from (x0, y0) heading +x."""
    out = []
    for k in range(n + 1):
        t = sweep_rad * k / n
        out.append((x0 + radius * math.sin(t), y0 + radius * (1 - math.cos(t)), t))
    return out


def test_cell_half_open_and_outside():
    g = grid()
    assert g.cell(-5.0, -5.0) == (0, 0)
    assert g.cell(4.999, 4.999) == (199, 199)
    assert g.cell(5.0, 0.0) is None


def test_snapshot_id_changes_with_one_cell():
    a = grid()
    b = paint(a, 1.0, 1.0, 1.05, 1.05, 100)      # exactly one cell centre (1.025, 1.025)
    assert a.snapshot_id == grid().snapshot_id
    assert a.snapshot_id != b.snapshot_id


def test_goal_precheck_classes():
    g = paint(grid(), 2.9, -1.0, 3.1, 1.0, core.LETHAL)       # wall
    g = paint(g, 3.1, -1.0, 5.0, 1.0, core.UNKNOWN)            # its shadow
    assert core.goal_precheck(g, 0.0, 0.0, 0.0) == ('OK', None)
    assert core.goal_precheck(g, 3.0, 0.0, 0.0) == ('GOAL_OCCUPIED', 206)
    assert core.goal_precheck(g, 4.2, 0.0, 0.0) == ('GOAL_UNKNOWN', None)
    assert core.goal_precheck(g, 4.9, -4.9, 0.0) == ('GOAL_OUTSIDE_MAP', 204)
    # nose 1 cm short of the wall face still touches it (conservative half-cell grow)
    assert core.goal_precheck(g, 2.9 - 0.345 - 0.01, 0.0, 0.0)[0] == 'GOAL_OCCUPIED'
    assert core.goal_precheck(g, 2.9 - 0.345 - 0.10, 0.0, 0.0)[0] == 'OK'


def test_sweep_catches_obstacle_between_poses():
    # Two poses 2 m apart straddling a 10 cm post: neither pose touches it, the sweep must.
    g = paint(grid(), 0.95, -0.05, 1.05, 0.05, core.LETHAL)
    assert core.LETHAL in g.data
    poses = [(0.0, 0.0, 0.0), (2.0, 0.0, 0.0)]
    assert core.pose_check(g, *poses[0]) == 'OBSERVED'
    assert core.pose_check(g, *poses[1]) == 'OBSERVED'
    r = core.sweep(g, poses)
    assert r['conflict'] == 0 and r['reason'] == 'LETHAL'


def test_sweep_unknown_split():
    g = paint(grid(), 2.0, -5.0, 5.0, 5.0, core.UNKNOWN)
    poses = [(x / 10.0, 0.0, 0.0) for x in range(0, 31)]
    r = core.sweep(g, poses)
    assert r['conflict'] is None
    # nose (0.345 m) + half-cell grow reaches x = 2.0 a little before base_link does
    assert 14 <= r['first_unknown'] <= 17


def test_validate_good_arc():
    p = arc(0.40, math.pi / 2)
    fails, st = core.validate_path(p, (p[-1][0], p[-1][1]), p[-1][2])
    assert fails == [], fails
    assert abs(st['min_circle_radius'] - 0.40) < 0.01
    assert abs(st['start_arc'] - 0.40) < 0.01 and abs(st['end_arc'] - 0.40) < 0.01


def test_validate_tight_arc_and_no_tolerance():
    p = arc(0.27, math.pi / 2)          # 0.27 passed v1's 10 % slack -- must fail now
    fails, _ = core.validate_path(p, (p[-1][0], p[-1][1]), p[-1][2])
    assert any(f[0] == 'KINEMATIC_LIMIT' for f in fails)


def test_validate_pivot_reverse_endpoint():
    pivot = [(0, 0, 0), (0, 0, 1.0), (1, 0, 1.0)]
    assert any('in place' in f[1] for f in core.validate_path(pivot, (1, 0), 1.0)[0])
    rev = [(1, 0, 0), (0, 0, 0)]
    assert any('reverse' in f[1] for f in core.validate_path(rev, (0, 0), 0)[0])
    line = [(x / 10.0, 0, 0) for x in range(11)]
    fails, _ = core.validate_path(line, (1.5, 0), 0)
    assert any(f[0] == 'ENDPOINT_MISMATCH' for f in fails)
    fails, _ = core.validate_path(line, (1.0, 0), math.radians(12))
    assert any('arrival heading' in f[1] for f in fails)


def test_floored_yaws_on_a_minimum_radius_arc_pass():
    """Smac 1.3.12 analytic expansion publishes yaws FLOORED to 5 deg bins (source, 12-23):
    an exact 0.30 m arc with such yaws is a real path and must pass every check."""
    p = arc(0.30, math.pi / 2, n=12)
    fl = [(x, y, math.floor(a / core.YAW_BIN + 1e-9) * core.YAW_BIN) for x, y, a in p]
    fl[0] = p[0]
    fails, st = core.validate_path(fl, p[-1][:2], p[-1][2])
    assert fails == [], fails


def test_end_heading_break_is_caught():
    # Straight line that arrives 18 deg off the requested yaw over its last 7 cm (fixture A, 12-21).
    line = [(x / 10.0, 0, 0) for x in range(10)] + [(0.967, -0.022, 0.0)]
    fails, st = core.validate_path(line, (0.967, -0.022), 0.0)
    assert any(f[0] == 'KINEMATIC_LIMIT' and 'end arc' in f[1] for f in fails)
    # its last chord is 18 deg off its own (yaw 0 -> 0) primitive: the published end yaw
    # cannot be trusted for the arrival check, and the primitive check says so
    assert any(f[0] == 'KINEMATIC_LIMIT' and 'sideways' in f[1] for f in fails)
    assert abs(st['max_primitive_err_deg'] - 18.0) < 1.0


def test_terminal_yaw():
    assert core.terminal_yaw((0, 0), (0, 0)) is None
    assert abs(core.terminal_yaw((1, 1), (1, 3)) - math.pi / 2) < 1e-12


def test_radius_eps_is_numeric_only():
    exact = arc(0.30, math.pi / 2)
    assert core.validate_path(exact, exact[-1][:2], exact[-1][2])[0] == []
    tight = arc(0.295, math.pi / 2)
    assert any(f[0] == 'KINEMATIC_LIMIT' for f in core.validate_path(tight, tight[-1][:2], tight[-1][2])[0])


# ---------------------------------------------------------------- Codex planner v2 review 12-22
def reasons(fails):
    return [f[0] for f in fails]


def test_straight_line_with_yaw_excursion_is_rejected():
    """Item 4: x = 0, 0.1, 0.2, yaws 0/80/0 -- infinite radii, forward dots pass, but the
    body would sweep 80 deg and back."""
    p = [(0.0, 0.0, 0.0), (0.1, 0.0, math.radians(80)), (0.2, 0.0, 0.0)]
    fails, st = core.validate_path(p, (0.2, 0.0), 0.0)
    assert 'KINEMATIC_LIMIT' in reasons(fails) and abs(st['max_primitive_err_deg'] - 40.0) < 1e-6


def test_smac_s_wiggle_accepted_and_crab_rejected():
    """Real Smac output (planner fixture 12-22): a left 30 deg then right 30 deg primitive
    (yaw 30 -> 60 -> 30, chords 45/45 -- positions look straight) is drivable; yaw 60 -> 60
    while moving along 30 deg is crabbing."""
    wig = [(0.0, 0.0, 0.0), (0.150, 0.040, math.radians(30)), (0.260, 0.150, math.radians(60)),
           (0.370, 0.260, math.radians(30)), (0.504, 0.337, math.radians(30))]
    fails, st = core.validate_path(wig, wig[-1][:2], math.radians(30))
    assert not any('sideways' in f[1] for f in fails), fails
    assert st['max_primitive_err_deg'] < 1.0
    crab = [(1.171, 0.228, math.radians(60)), (1.248, 0.362, math.radians(60)),
            (1.383, 0.440, math.radians(60)), (1.493, 0.550, math.radians(30))]
    fails, st = core.validate_path(crab, crab[-1][:2], math.radians(30))
    assert any('sideways' in f[1] for f in fails) and abs(st['max_primitive_err_deg'] - 30.0) < 0.5


def test_identical_adjacent_poses_removed():
    p = [(x / 10.0, 0.0, 0.0) for x in range(11)]
    dup = p[:5] + [p[4], p[4]] + p[5:]
    fails, st = core.validate_path(dup, (1.0, 0.0), 0.0)
    assert fails == [] and st['n'] == 11


def test_start_checked_against_real_rover_pose():
    p = [(x / 10.0, 0.0, 0.0) for x in range(11)]
    assert core.validate_path(p, (1.0, 0.0), 0.0, start_pose=(0.0, 0.0, 0.0))[0] == []
    fails, _ = core.validate_path(p, (1.0, 0.0), 0.0, start_pose=(0.0, 0.2, 0.0))
    assert any('from the rover' in f[1] for f in fails)
    # path starts where the rover is, but the rover faces 50 deg off the path: sideways
    fails, _ = core.validate_path(p, (1.0, 0.0), 0.0, start_pose=(0.0, 0.0, math.radians(50)))
    assert any('sideways' in f[1] for f in fails)


def test_gap_between_poses_rejected():
    p = [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.4, 0.0, 0.0), (0.5, 0.0, 0.0)]
    fails, _ = core.validate_path(p, (0.5, 0.0), 0.0)
    assert any('gap' in f[1] for f in fails)


def test_radius_eps_rejects_0_299():
    """Item 4: RADIUS_EPS 0.002 let 0.299 through."""
    p = arc(0.299, math.pi / 2)
    assert any(f[0] == 'KINEMATIC_LIMIT' for f in core.validate_path(p, p[-1][:2], p[-1][2])[0])


def _heading_line(h, n=11, step=0.1):
    return [(k * step * math.cos(h), k * step * math.sin(h), h) for k in range(n)]


def test_arrival_yaw_tolerance_with_wrap():
    """Item 1: +-10 deg accepted, just outside rejected, across the +-pi wrap."""
    p = _heading_line(math.pi - 1e-9)                    # driving west
    end = p[-1][:2]
    for off, ok in ((math.radians(9.9), True), (-math.radians(9.9), True),
                    (math.radians(10.2), False), (-math.radians(10.2), False)):
        fails, st = core.validate_path(p, end, core.wrap(math.pi + off))
        arrival_bad = any('arrival heading' in f[1] for f in fails)
        assert arrival_bad != ok, (off, fails, st['arrival_err_deg'])


def test_arrival_exact_for_unequal_chords():
    """Item 1: a 0.40 m arc sampled at UNEQUAL angular steps: arrival is the primitive's
    own end heading, exact; the old last-two-chord half-angle was off on it."""
    r, ts = 0.40, [0.0, 0.1, 0.3, 0.35, 0.6, 0.65, 0.9, 1.2, 1.25, math.pi / 2]
    p = [(r * math.sin(t), r * (1 - math.cos(t)), t) for t in ts]
    fails, st = core.validate_path(p, p[-1][:2], math.pi / 2)
    assert fails == [], fails
    assert abs(st['arrival_err_deg']) < 1e-6 and st['max_primitive_err_deg'] < 1e-6
    h1 = math.atan2(p[-1][1] - p[-2][1], p[-1][0] - p[-2][0])
    h0 = math.atan2(p[-2][1] - p[-3][1], p[-2][0] - p[-3][0])
    old = h1 + core.wrap(h1 - h0) / 2.0
    assert abs(math.degrees(core.wrap(math.pi / 2 - old))) > 1.0    # what the old formula got


def test_arrival_single_chord_and_straight_to_arc():
    fails, st = core.validate_path([(0.0, 0.0, 0.0), (0.1, 0.0, 0.0)], (0.1, 0.0), 0.0)
    assert fails == [] and abs(st['arrival_err_deg']) < 1e-9
    straight = [(k * 0.1 - 1.0, 0.0, 0.0) for k in range(10)]
    a = arc(0.40, math.pi / 2, n=20)
    p = straight + a
    fails, st = core.validate_path(p, a[-1][:2], math.pi / 2)
    assert fails == [], fails
    assert abs(st['arrival_err_deg']) < 1e-6


def test_sweep_grows_by_yaw_uncertainty_and_primitive_error():
    """Codex 12-23: published yaws are within one bin of the true ones -- an INDEPENDENT bound,
    applied even to an exact segment; a segment off by more than a bin grows by its error."""
    corner = max(math.hypot(abs(fx), abs(fy)) for fx, fy in core.FOOTPRINT)
    L = 0.1
    sag = 0.30 - math.sqrt(0.09 - L * L / 4)
    exact = [(0.0, 0.0, 0.0), (L, 0.0, 0.0)]
    g = next(core.samples(exact, 0.05))[4]
    n = math.ceil(L / 0.05)
    assert abs(g - (L / n / 2 + sag + corner * core.YAW_BIN)) < 1e-12
    off = [(0.0, 0.0, math.radians(8)), (L, 0.0, math.radians(8))]
    g8 = next(core.samples(off, 0.05))[4]
    assert abs((g8 - g) - corner * (math.radians(8) - core.YAW_BIN)) < 1e-9


def test_exact_sagitta_not_the_approximation():
    """Codex 12-23: L^2/(8R) underestimates a circular sagitta."""
    L, R = 0.25, core.MIN_TURN_RADIUS
    g = next(core.samples([(0.0, 0.0, 0.0), (L, 0.0, 0.0)], 1.0))[4]
    corner = max(math.hypot(abs(fx), abs(fy)) for fx, fy in core.FOOTPRINT)
    exact = R - math.sqrt(R * R - L * L / 4)
    assert exact > L * L / (8 * R)
    assert abs(g - (L / 2 + exact + corner * core.YAW_BIN)) < 1e-12


# ---------------------------------------------------------------- Codex reply 12-23
def _s_turn(mid_yaw_deg=30):
    """Codex counterexample: chords 0.20, 0.10, 0.10, 0.20 m, bearings 0, 15, 15, 0 deg,
    yaws 0, 0, 30, 0, 0 -- two 0.10 m / 30 deg arcs = radius 0.193 m between straights."""
    p = [(0.0, 0.0, 0.0)]
    for L, b, yaw in ((0.20, 0, 0), (0.10, 15, mid_yaw_deg), (0.10, 15, 0), (0.20, 0, 0)):
        x, y, _ = p[-1]
        p.append((x + L * math.cos(math.radians(b)), y + L * math.sin(math.radians(b)), math.radians(yaw)))
    return p


def test_interior_s_turn_below_min_radius_rejected():
    p = _s_turn()
    fails, st = core.validate_path(p, p[-1][:2], 0.0, start_pose=p[0])
    assert st['max_primitive_err_deg'] < 1e-9 and st['min_circle_radius'] > 0.5   # every old ruler passed
    assert any(f[0] == 'KINEMATIC_LIMIT' and 'segment' in f[1] and '0.193' in f[1] for f in fails), fails


def test_segment_radius_allowance_is_one_bin():
    """0.155 m chord turning 30 deg (a real Smac lattice primitive at R = 0.30) passes only
    because of the one-bin allowance; 0.10 m turning 30 deg fails even with it."""
    ok = [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0)]
    x, y, _ = ok[-1]
    ok += [(x + 0.155 * math.cos(math.radians(15)), y + 0.155 * math.sin(math.radians(15)), math.radians(30))]
    fails, _ = core.validate_path(ok, ok[-1][:2], math.radians(30))
    assert not any('segment' in f[1] for f in fails), fails


@pytest.mark.parametrize('err_deg,ok', [(9.99, True), (10.01, False), (-9.99, True), (-10.01, False)])
def test_primitive_tol_edges(err_deg, ok):
    p = [(x / 10.0, 0.0, 0.0) for x in range(6)]
    a = math.radians(err_deg)
    p[3] = (p[3][0], p[3][1], 2 * a)          # chord 0, mean of (0, 2a) = a: error exactly -a
    p[4] = (p[4][0], p[4][1], 0.0)
    fails, st = core.validate_path(p, p[-1][:2], 0.0)
    assert any('sideways' in f[1] for f in fails) != ok, (err_deg, fails, st['max_primitive_err_deg'])


def test_primitive_error_wraps_and_opposite_endpoint_errors():
    # heading west across +-pi: yaws +179 and -179, chord 180 -> error 0, not 358
    assert abs(core.primitive_error((0, 0, math.radians(179)), (-0.1, 0, math.radians(-179)))) < 1e-9
    # opposite endpoint errors cancel in the mean (+4 / -4 on a straight chord) -- the yaw
    # bound in samples() must not rely on that: it grows by YAW_BIN regardless
    assert abs(core.primitive_error((0, 0, math.radians(4)), (0.1, 0, math.radians(-4)))) < 1e-9
    g = next(core.samples([(0, 0, math.radians(4)), (0.1, 0, math.radians(-4))], 0.05))[4]
    corner = max(math.hypot(abs(fx), abs(fy)) for fx, fy in core.FOOTPRINT)
    assert g >= corner * core.YAW_BIN


def test_short_segment_and_start_offset():
    # 1 cm segment turning 20 deg: radius 0.029 m -- definite violation
    p = [(0.0, 0.0, 0.0), (0.2, 0.0, 0.0), (0.21, 0.0017, math.radians(20)), (0.4, 0.07, math.radians(20))]
    fails, _ = core.validate_path(p, p[-1][:2], math.radians(20))
    assert any(f[0] == 'KINEMATIC_LIMIT' for f in fails)
    # start 5 cm off the rover (inside START_TOL) with the rover yawed 3 deg: accepted, and the
    # first segment's primitive is judged from the REAL rover yaw
    line = [(x / 10.0, 0.0, 0.0) for x in range(11)]
    fails, st = core.validate_path(line, (1.0, 0.0), 0.0, start_pose=(0.0, 0.05, math.radians(3)))
    assert fails == [] and abs(st['max_primitive_err_deg'] - 1.5) < 1e-6



def test_sweep_catches_arc_bulge_between_poses():
    """Item 3: two poses on a 0.30 m arc, 45 deg apart. The rover drives the ARC; its
    outer-rear corner (farthest from the turn centre, 0.651 m) bulges past every
    chord-interpolated sample. A lethal cell 3 mm inside that corner at mid-arc (outside
    every chord sample, even grown by half a cell) must be caught by the motion bound."""
    res, r, th = 0.01, 0.30, math.radians(45)
    g = core.Grid(300, 300, res, -1.5, -1.5, [0] * 90000)
    poses = [(0.0, 0.0, 0.0), (r * math.sin(th), r * (1 - math.cos(th)), th)]
    # true mid-arc pose; its rear-right corner pulled 3 mm into the body
    tm = th / 2
    mx, my = r * math.sin(tm), r * (1 - math.cos(tm))
    bx, by = -0.385 + 0.003, -0.225 + 0.003
    px, py = mx + math.cos(tm) * bx - math.sin(tm) * by, my + math.sin(tm) * bx + math.cos(tm) * by
    i, j = g.cell(px, py)
    data = list(g.data)
    data[j * g.width + i] = core.LETHAL
    g = core.Grid(g.width, g.height, res, g.origin_x, g.origin_y, data)
    # the old sweep (no motion bound) misses it: chord samples, grown by half a cell only
    missed = all(core.pose_check(g, x, y, a) != 'LETHAL'
                 for _, x, y, a, _ in core.samples(poses, res / 2.0))
    assert missed
    assert core.sweep(g, poses)['reason'] == 'LETHAL'


def test_sweep_uses_the_given_footprint():
    """Item 3: a custom footprint used to change only the step count."""
    g = paint(grid(), 0.95, 0.40, 1.05, 0.45, core.LETHAL)      # 0.40 m to the left of the line
    poses = [(x / 10.0, 0.0, 0.0) for x in range(21)]
    assert core.sweep(g, poses)['conflict'] is None
    big = ((0.5, 0.5), (0.5, -0.5), (-0.5, -0.5), (-0.5, 0.5))
    assert core.sweep(g, poses, footprint=big)['reason'] == 'LETHAL'
    assert core.goal_precheck(g, 1.0, 0.0, 0.0, footprint=big) == ('GOAL_OCCUPIED', 206)
