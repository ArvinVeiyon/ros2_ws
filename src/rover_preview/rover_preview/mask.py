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
"""

PAD_M = 0.15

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
