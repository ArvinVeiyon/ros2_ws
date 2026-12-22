"""Boundary + exclusion polygons (map metres) -> exclusion mask cells. Pure Python.

The mask feeds nav2_preview.yaml's `exclusion_layer` (StaticLayer, use_maximum, BEFORE
inflation). Values: 100 = keep out, -1 = no opinion. ⛔ NEVER 0: a 0 written over an
unknown costmap cell turns never-seen ground into "free" (found 2026-12-21).

A cell is keep-out if its centre is outside the boundary, inside an exclusion, or within
PAD + half a cell diagonal of any polygon edge.

PAD (default 0.15 m) is a planner-side margin: Smac checks the footprint OUTLINE against
cells, and only AT path poses, while the service's exact check (polygons, continuous,
between poses) uses the TRUE polygons -- the pad keeps the two from disagreeing at the
edge. (12-22: an exclusion clip in the e2e fixture was first blamed on a missing pad; the
real cause was a stale-mask check in ros_ports.py. With that fixed, 0.15 passes.)

GENERATION MARKER (Codex planner review 12-22, item 2): a probe that a mask's keep-out
cells read lethal cannot tell THIS mask from an older, stricter one (A -> B with B inside
A, or A -> empty: every new keep-out cell is already lethal). Each mask therefore punches
MARKER_N single-cell HOLES (-1), chosen from its generation ID, deep inside keep-out (all
8 neighbours keep-out, so no footprint can pass). The mask counts as applied when every
keep-out cell in view reads lethal AND at least one hole does not.
⚠️ EVIDENCE, NOT PROOF (Codex 12-23, counterexample in test_mask): I argued a stale costmap
can show a non-lethal cell inside a lethal ring only at an OLD hole. False: in an old OPEN
area, obstacles alone can build that ring (and fill every other new keep-out cell) while
the old mask is still active. Rare, but the receiver cannot rule it out. Real proof needs
the layer producing the final grid to report the generation it applied, bound to the same
update (open item, a costmap-side change). Until then the generation is UNVERIFIED; the
service's independent continuous polygon + footprint checks stay the guard against a route
through an exclusion. Fewer than MARKER_N usable holes or no keep-out interior in view =
no marker at all.
"""

PAD_M = 0.15
MARKER_N = 6

import hashlib
import json
import math

from . import polygons

KEEP_OUT = 100
NO_OPINION = -1


def _seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def rasterize(boundary, exclusions, origin_x, origin_y, resolution, width, height, pad=PAD_M):
    """-> list[int] (row-major, len width*height)."""
    half_diag = resolution * math.sqrt(0.5) + pad
    all_edges = polygons.edges(boundary) + [e for r in exclusions for e in polygons.edges(r)]
    data = [NO_OPINION] * (width * height)
    for j in range(height):
        cy = origin_y + (j + 0.5) * resolution
        for i in range(width):
            c = (origin_x + (i + 0.5) * resolution, cy)
            out = not polygons.point_in_ring(c, boundary) or \
                any(polygons.point_in_ring(c, r) for r in exclusions)
            if not out:
                # near an edge? (cheap reject first)
                for a, b in all_edges:
                    if min(a[0], b[0]) - half_diag <= c[0] <= max(a[0], b[0]) + half_diag and \
                            min(a[1], b[1]) - half_diag <= c[1] <= max(a[1], b[1]) + half_diag and \
                            _seg_dist(c, a, b) <= half_diag:
                        out = True
                        break
            if out:
                data[j * width + i] = KEEP_OUT
    return data


def window_around(x, y, half_m, resolution):
    """Grid geometry (origin_x, origin_y, width, height) of a square window, snapped to the
    resolution so mask cells line up with costmap cells."""
    n = int(math.ceil(2 * half_m / resolution))
    ox = math.floor((x - half_m) / resolution) * resolution
    oy = math.floor((y - half_m) / resolution) * resolution
    return ox, oy, n, n


def probe_cells(data, origin_x, origin_y, resolution, width, max_n=20):
    """Up to max_n keep-out cell centres, spread through the mask, to confirm the costmap
    has applied it. [] if nothing is kept out inside this window."""
    idx = [k for k, v in enumerate(data) if v == KEEP_OUT]
    if not idx:
        return []
    step = max(1, len(idx) // max_n)
    return [(origin_x + (k % width + 0.5) * resolution, origin_y + (k // width + 0.5) * resolution)
            for k in idx[::step][:max_n]]


def generation_id(request_id, epoch, session_id, boundary, exclusions):
    """Stable ID of one mask: request + alignment epoch/session + the polygons themselves."""
    blob = json.dumps([request_id, epoch, session_id,
                       [[round(c, 4) for c in p] for p in boundary],
                       [[[round(c, 4) for c in p] for p in r] for r in exclusions]])
    return hashlib.sha256(blob.encode()).hexdigest()[:16]


def add_marker(data, width, height, gen_id, usable=lambda i, j: True, n=MARKER_N):
    """-> (new data, holes [(i, j)]). Holes are keep-out cells whose 8 neighbours are all
    keep-out, at least 3 cells apart, picked in an order fixed by gen_id; usable(i, j)
    can veto a cell (outside the costmap, or lethal there already). ([], unchanged data)
    if fewer than n qualify: then there is no marker."""
    def ko(i, j):
        return 0 <= i < width and 0 <= j < height and data[j * width + i] == KEEP_OUT
    cand = [(i, j) for j in range(1, height - 1) for i in range(1, width - 1)
            if ko(i, j) and all(ko(i + di, j + dj) for di in (-1, 0, 1) for dj in (-1, 0, 1))]
    cand.sort(key=lambda c: hashlib.sha256(f'{gen_id}:{c[0]}:{c[1]}'.encode()).digest())
    holes = []
    for i, j in cand:
        if all(max(abs(i - a), abs(j - b)) >= 3 for a, b in holes) and usable(i, j):
            holes.append((i, j))
            if len(holes) == n:
                break
    if len(holes) < n:
        return list(data), []
    out = list(data)
    for i, j in holes:
        out[j * width + i] = NO_OPINION
    return out, holes


def looks_like_hole(grid, x, y):
    """Is the cell at (x, y) non-lethal with all 8 neighbours lethal in `grid` -- possibly an
    older mask's marker hole? Such a cell must never become a new hole (see above)."""
    r = grid.resolution
    v = grid.value_at(x, y)
    if v is None or v == 100:
        return False
    return all(grid.value_at(x + di * r, y + dj * r) == 100
               for di in (-1, 0, 1) for dj in (-1, 0, 1) if di or dj)


def applied(grid, origin_x, origin_y, resolution, width, data, holes):
    """Has `grid` (core.Grid, the costmap) applied THIS mask? Every keep-out cell inside the
    costmap reads 100 and, if there is a marker, at least one hole reads something else."""
    for k, v in enumerate(data):
        if v != KEEP_OUT:
            continue
        val = grid.value_at(origin_x + (k % width + 0.5) * resolution,
                            origin_y + (k // width + 0.5) * resolution)
        if val is not None and val != 100:
            return False
    if not holes:
        return True
    return any(grid.value_at(origin_x + (i + 0.5) * resolution, origin_y + (j + 0.5) * resolution)
               not in (None, 100) for i, j in holes)
