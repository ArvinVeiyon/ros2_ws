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


def test_window_snapped_and_probes():
    ox, oy, w, h = mask.window_around(0.37, -0.21, 12.5, 0.1)
    assert abs(ox / 0.1 - round(ox / 0.1)) < 1e-9 and abs(oy / 0.1 - round(oy / 0.1)) < 1e-9
    d = mask.rasterize(SQ, [], ox, oy, 0.1, w, h)
    pr = mask.probe_cells(d, ox, oy, 0.1, w)
    assert 0 < len(pr) <= 20
    big = [(-50, -50), (50, -50), (50, 50), (-50, 50)]       # nothing kept out in the window
    d2 = mask.rasterize(big, [], ox, oy, 0.1, w, h)
    assert mask.probe_cells(d2, ox, oy, 0.1, w) == []


def test_pad_grows_keepout_both_ways():
    ex = [(1, 1), (2, 1), (2, 2), (1, 2)]
    ox, oy, w, h = mask.window_around(0, 0, 7, 0.1)
    d = mask.rasterize(SQ, [ex], ox, oy, 0.1, w, h, pad=0.15)
    assert cell(d, w, ox, oy, .1, 0.85, 1.55) == 100             # 0.15 m outside the exclusion
    assert cell(d, w, ox, oy, .1, 0.65, 1.55) == -1
    assert cell(d, w, ox, oy, .1, 4.85, 0.05) == 100             # 0.15 m inside the boundary
    assert cell(d, w, ox, oy, .1, 4.65, 0.05) == -1


# ---------------------------------------------------------------- generation marker (review item 2)
EX = [(1, 1), (2, 1), (2, 2), (1, 2)]


def window():
    return mask.window_around(0, 0, 7, 0.1)


def costmap_of(data, w, h, ox, oy, base=0, obstacles=()):
    """What the costmap shows with `data` applied: keep-out -> 100, a marker hole (non-
    keep-out surrounded by keep-out) -> 99 (inflation), else base; obstacles -> 100."""
    out = []
    for j in range(h):
        for i in range(w):
            v = data[j * w + i]
            if v == mask.KEEP_OUT or (i, j) in obstacles:
                out.append(100)
            else:
                ring = [data[(j + dj) * w + i + di] for di in (-1, 0, 1) for dj in (-1, 0, 1)
                        if (di or dj) and 0 <= i + di < w and 0 <= j + dj < h]
                out.append(99 if ring and all(x == mask.KEEP_OUT for x in ring) else base)
    return core.Grid(w, h, 0.1, ox, oy, out)


def marked(boundary, exclusions, gen, before=None):
    ox, oy, w, h = window()
    d = mask.rasterize(boundary, exclusions, ox, oy, 0.1, w, h, pad=0.0)

    def usable(i, j):
        if before is None:
            return True
        x, y = ox + (i + 0.5) * 0.1, oy + (j + 0.5) * 0.1
        return not mask.looks_like_hole(before, x, y)
    d, holes = mask.add_marker(d, w, h, gen, usable)
    return d, holes, (ox, oy, w, h)


def test_generation_id_binds_request_epoch_session_polygons():
    base = mask.generation_id('r1', 3, 's1', SQ, [EX])
    for other in (('r2', 3, 's1', SQ, [EX]), ('r1', 4, 's1', SQ, [EX]), ('r1', 3, 's2', SQ, [EX]),
                  ('r1', 3, 's1', SQ, [])):
        assert mask.generation_id(*other) != base
    assert mask.generation_id('r1', 3, 's1', SQ, [EX]) == base


def test_holes_are_sealed_and_spread():
    d, holes, (ox, oy, w, h) = marked(SQ, [EX], 'g1')
    assert len(holes) == mask.MARKER_N
    for i, j in holes:
        assert d[j * w + i] == mask.NO_OPINION
        assert all(d[(j + dj) * w + i + di] == mask.KEEP_OUT
                   for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)
    assert all(max(abs(a - c), abs(b - e)) >= 3 for k, (a, b) in enumerate(holes) for c, e in holes[k + 1:])


def test_a_to_empty_and_a_to_subset_not_confirmed_on_stale_costmap():
    """A (with an exclusion) -> B (none): every B keep-out cell is ALREADY lethal in A's
    costmap; the old probe check passed here. The marker must not."""
    ox, oy, w, h = g = window()
    plain_a = mask.rasterize(SQ, [EX], ox, oy, 0.1, w, h, pad=0.0)     # A without a marker
    stale = costmap_of(plain_a, w, h, ox, oy)
    db, hb, _ = marked(SQ, [], 'gB', before=stale)
    assert mask.applied(stale, ox, oy, 0.1, w, db, []) is True       # keep-out alone: fooled
    assert mask.applied(stale, ox, oy, 0.1, w, db, hb) is False      # marker: not fooled
    fresh = costmap_of(db, w, h, ox, oy)
    assert mask.applied(fresh, ox, oy, 0.1, w, db, hb) is True
    # A WITH a marker: its holes already break B's keep-out check
    da, _, _ = marked(SQ, [EX], 'gA')
    stale2 = costmap_of(da, w, h, ox, oy)
    db2, hb2, _ = marked(SQ, [], 'gB', before=stale2)
    assert mask.applied(stale2, ox, oy, 0.1, w, db2, hb2) is False


def test_a_to_different_exclusion_fails_on_keepout():
    da, _, g = marked(SQ, [EX], 'gA')
    stale = costmap_of(da, g[2], g[3], g[0], g[1])
    db, hb, _ = marked(SQ, [[(-3, -3), (-2, -3), (-2, -2), (-3, -2)]], 'gB', before=stale)
    assert mask.applied(stale, g[0], g[1], 0.1, g[2], db, hb) is False


def test_old_holes_are_never_reused():
    """Without the veto, a new hole placed on an OLD hole reads open in the stale costmap."""
    da, ha, g = marked(SQ, [EX], 'gA')
    stale = costmap_of(da, g[2], g[3], g[0], g[1])
    db, hb, _ = marked(SQ, [], 'gB', before=stale)
    assert not set(ha) & set(hb)
    db_forced = list(mask.rasterize(SQ, [], g[0], g[1], 0.1, g[2], g[3], pad=0.0))
    for i, j in ha:
        db_forced[j * g[2] + i] = mask.NO_OPINION
    assert mask.applied(stale, g[0], g[1], 0.1, g[2], db_forced, ha) is True   # why the veto exists


def test_obstacles_on_holes():
    d, holes, g = marked(SQ, [], 'g1')
    five = costmap_of(d, g[2], g[3], g[0], g[1], obstacles=set(holes[:-1]))
    assert mask.applied(five, g[0], g[1], 0.1, g[2], d, holes) is True        # one open is proof
    allc = costmap_of(d, g[2], g[3], g[0], g[1], obstacles=set(holes))
    assert mask.applied(allc, g[0], g[1], 0.1, g[2], d, holes) is False       # fails closed


def test_unknown_inside_stays_unknown_and_no_interior_means_no_marker():
    d, holes, g = marked(SQ, [], 'g1')
    cm = costmap_of(d, g[2], g[3], g[0], g[1], base=-1)
    assert cm.value_at(0.05, 0.05) == -1 and mask.applied(cm, g[0], g[1], 0.1, g[2], d, holes)
    big = [(-50, -50), (50, -50), (50, 50), (-50, 50)]       # boundary beyond the window
    d2, holes2, _ = marked(big, [], 'g2')
    assert holes2 == [] and d2 == mask.rasterize(big, [], g[0], g[1], 0.1, g[2], g[3], pad=0.0)


def test_known_limit_obstacles_can_fake_a_marker():
    """Codex 12-23 counterexample, kept as a documented LIMIT (not a guarantee): in an old OPEN
    area, obstacles on every new keep-out cell except one hole (and its ring) make a stale
    costmap pass mask.applied. The marker is evidence; generation stays UNVERIFIED until the
    costmap producer reports it."""
    ox, oy, w, h = window()
    old = [mask.NO_OPINION] * (w * h)                              # old mask: nothing kept out
    db, hb, _ = marked(SQ, [], 'gB', before=costmap_of(old, w, h, ox, oy))
    assert hb
    keep = {(k % w, k // w) for k, v in enumerate(db) if v == mask.KEEP_OUT}
    stale = costmap_of(old, w, h, ox, oy, obstacles=keep)          # obstacles only ADD lethal
    assert mask.applied(stale, ox, oy, 0.1, w, db, hb) is True     # fooled: hence UNVERIFIED
