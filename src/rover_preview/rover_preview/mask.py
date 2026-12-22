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

GENERATION (Codex reviews 12-22/23): a mask carries generation_id(); the costmap's
rover_preview_layers/GenerationMaskLayer records which generation it wrote, and CertifyLayer
publishes every final grid WITH that generation (/preview/certified_costmap). The receiver
therefore never infers the generation from the cells. (12-22 to 12-23 a cell "marker" of
holes stood in for this; Codex showed obstacles can fake it -- replaced, removed.)
applied() below is only a sanity check on top: every keep-out cell in view reads lethal.
"""

PAD_M = 0.15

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


def generation_id(request_id, epoch, session_id, boundary, exclusions):
    """Stable ID of one mask: request + alignment epoch/session + the polygons themselves."""
    blob = json.dumps([request_id, epoch, session_id,
                       [[round(c, 4) for c in p] for p in boundary],
                       [[[round(c, 4) for c in p] for p in r] for r in exclusions]])
    return hashlib.sha256(blob.encode()).hexdigest()[:16]


def applied(grid, origin_x, origin_y, resolution, width, data):
    """Sanity check: does `grid` (core.Grid, a certified costmap) show every keep-out cell
    of this mask that lies inside it as lethal (100)?"""
    for k, v in enumerate(data):
        if v != KEEP_OUT:
            continue
        val = grid.value_at(origin_x + (k % width + 0.5) * resolution,
                            origin_y + (k // width + 0.5) * resolution)
        if val is not None and val != 100:
            return False
    return True
