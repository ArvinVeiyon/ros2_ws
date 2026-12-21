"""Unit tests for rover_preview.core -- synthetic grids, no ROS.  pytest -q"""

import math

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


def test_published_yaw_noise_is_not_a_radius_failure():
    # Exact 0.30 m arc positions, yaws jittered +-6 deg (what the Smac smoother publishes).
    p = arc(0.30, math.pi / 2)
    noisy = [(x, y, a + math.radians(6 if k % 2 else -6)) for k, (x, y, a) in enumerate(p)]
    noisy[0] = p[0]
    fails, _ = core.validate_path(noisy, p[-1][:2], p[-1][2])
    assert fails == [], fails


def test_end_heading_break_is_caught():
    # Straight line that arrives 18 deg off the requested yaw over its last 7 cm (fixture A, 12-21).
    line = [(x / 10.0, 0, 0) for x in range(10)] + [(0.967, -0.022, 0.0)]
    fails, st = core.validate_path(line, (0.967, -0.022), 0.0)
    assert any(f[0] == 'KINEMATIC_LIMIT' and 'end arc' in f[1] for f in fails)
    assert any(f[0] == 'ENDPOINT_MISMATCH' for f in fails)


def test_terminal_yaw():
    assert core.terminal_yaw((0, 0), (0, 0)) is None
    assert abs(core.terminal_yaw((1, 1), (1, 3)) - math.pi / 2) < 1e-12


def test_radius_eps_is_numeric_only():
    exact = arc(0.30, math.pi / 2)
    assert core.validate_path(exact, exact[-1][:2], exact[-1][2])[0] == []
    tight = arc(0.295, math.pi / 2)
    assert any(f[0] == 'KINEMATIC_LIMIT' for f in core.validate_path(tight, tight[-1][:2], tight[-1][2])[0])
