import math

import numpy as np
import map_clean as C

O = [-2.0, -2.0, 0.0]


def world(*spots):
    a = np.full((80, 80), 254, np.uint8)
    for x, y in spots:
        a[79 - int((y + 2) / .05), int((x + 2) / .05)] = 0
    return a


def line(x0, x1, y=0.0, yaw=0.0, dt=1.0):
    return [(i * dt, x, y, yaw) for i, x in enumerate(np.arange(x0, x1, 0.2))]


def test_speck_under_the_body_goes_wall_beside_it_stays():
    a = world((0.02, 0.02), (0.02, 0.17), (0.02, 0.30), (1.8, 0.02))    # centre, brushed edge, wall, never reached
    b, cells = C.clean(a, .05, O, line(-1, 1))
    assert cells == [[0.025, 0.025]] and (b != a).sum() == 1 and b[b != a][0] == 254


def test_unknown_and_free_cells_are_not_touched():
    a = world(); a[:] = 205
    b, cells = C.clean(a, .05, O, line(-1, 1))
    assert cells == [] and (a == b).all()


def test_gaps_in_the_drive_clear_nothing():
    a = world((0.02, 0.02))
    assert C.clean(a, .05, O, [(0, -1, 0, 0), (1, 1, 0, 0)])[1] == []        # 2 m jump
    assert C.clean(a, .05, O, [(0, 0, 0, 0), (9, 0, 0, 0)])[1] == []         # 9 s apart
    assert C.clean(a, .05, O, [(0, 0, 0, 0), (1, 0, 0, 1.0)])[1] == []       # turned 57 deg between


def test_heading_and_map_edge():
    a = world((0.02, 0.22), (0.22, 0.02))
    up = [(t, 0, 0, math.pi / 2) for t in (0, 1)]
    assert C.clean(a, .05, O, up)[1] == [[0.025, 0.225]]
    C.clean(a, .05, O, [(0, -2, -2, 0.3), (1, -1.9, -2, 0.3), (2, 5, 5, 0), (3, 5, 5, 0)])
