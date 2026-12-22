"""mask.py -- pytest -q"""

from rover_preview import core, mask

SQ = [(-5, -5), (5, -5), (5, 5), (-5, 5)]


def cell(data, w, ox, oy, r, x, y):
    return data[int((y - oy) / r) * w + int((x - ox) / r)]


def test_never_zero_and_inside_is_no_opinion():
    ox, oy, w, h = mask.window_around(0, 0, 7, 0.1)
    d = mask.rasterize(SQ, [], ox, oy, 0.1, w, h, pad=0.0)
    assert 0 not in d and set(d) <= {-1, 100}
    assert cell(d, w, ox, oy, .1, 0.05, 0.05) == -1          # inside boundary
    assert cell(d, w, ox, oy, .1, 6.05, 0.05) == 100         # outside
    assert cell(d, w, ox, oy, .1, 4.95, 0.05) == 100         # touches the edge cell
    assert cell(d, w, ox, oy, .1, 4.85, 0.05) == -1          # one cell in: clear


def test_exclusion_marked_with_edge_cells():
    ex = [(1, 1), (2, 1), (2, 2), (1, 2)]
    ox, oy, w, h = mask.window_around(0, 0, 7, 0.1)
    d = mask.rasterize(SQ, [ex], ox, oy, 0.1, w, h, pad=0.0)
    assert cell(d, w, ox, oy, .1, 1.55, 1.55) == 100
    assert cell(d, w, ox, oy, .1, 0.95, 1.55) == 100         # edge cell
    assert cell(d, w, ox, oy, .1, 0.85, 1.55) == -1


def test_window_snapped():
    ox, oy, w, h = mask.window_around(0.37, -0.21, 12.5, 0.1)
    assert abs(ox / 0.1 - round(ox / 0.1)) < 1e-9 and abs(oy / 0.1 - round(oy / 0.1)) < 1e-9


def test_pad_grows_keepout_both_ways():
    ex = [(1, 1), (2, 1), (2, 2), (1, 2)]
    ox, oy, w, h = mask.window_around(0, 0, 7, 0.1)
    d = mask.rasterize(SQ, [ex], ox, oy, 0.1, w, h, pad=0.15)
    assert cell(d, w, ox, oy, .1, 0.85, 1.55) == 100             # 0.15 m outside the exclusion
    assert cell(d, w, ox, oy, .1, 0.65, 1.55) == -1
    assert cell(d, w, ox, oy, .1, 4.85, 0.05) == 100             # 0.15 m inside the boundary
    assert cell(d, w, ox, oy, .1, 4.65, 0.05) == -1


# ---------------------------------------------------------------- generation + sanity check
EX = [(1, 1), (2, 1), (2, 2), (1, 2)]


def test_generation_id_binds_request_epoch_session_polygons():
    base = mask.generation_id('r1', 3, 's1', SQ, [EX])
    for other in (('r2', 3, 's1', SQ, [EX]), ('r1', 4, 's1', SQ, [EX]), ('r1', 3, 's2', SQ, [EX]),
                  ('r1', 3, 's1', SQ, [])):
        assert mask.generation_id(*other) != base
    assert mask.generation_id('r1', 3, 's1', SQ, [EX]) == base


def test_applied_sanity_check():
    """Every keep-out cell inside the costmap must read 100; cells outside it don't count."""
    ox, oy, w, h = mask.window_around(0, 0, 7, 0.1)
    d = mask.rasterize(SQ, [EX], ox, oy, 0.1, w, h, pad=0.0)
    full = core.Grid(w, h, 0.1, ox, oy, [100 if v == mask.KEEP_OUT else -1 for v in d])
    assert mask.applied(full, ox, oy, 0.1, w, d)
    hole = list(full.data)
    k = next(k for k, v in enumerate(d) if v == mask.KEEP_OUT)
    hole[k] = 99
    assert not mask.applied(core.Grid(w, h, 0.1, ox, oy, hole), ox, oy, 0.1, w, d)
    small = core.Grid(10, 10, 0.1, -0.5, -0.5, [0] * 100)   # inside the boundary only: nothing to show
    assert mask.applied(small, ox, oy, 0.1, w, d)
