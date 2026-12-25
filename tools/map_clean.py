#!/usr/bin/env python3
"""Remove false obstacle specks from an exported map: a cell the rover's own BODY drove over cannot be an obstacle.

    tools/map_clean.py <map.png> <map.yaml> <poses.txt>     prints the cells, writes nothing (map_job.py writes)

poses.txt = `rtabmap-export --poses --poses_format 11`: the map's OPTIMISED drive (never Node.pose, indoor_mapping_slam §18).
The body is shrunk by SHRINK on every side, so a wall the rover only brushed stays. Measured 12-25 on Indoor_House:
one pass, 8 cm: 14 cells cleared, none hit again by the lidar in two later recordings."""
import math
import sys

import numpy as np
import yaml
from PIL import Image, ImageDraw

BODY = (0.345, -0.385, 0.225)              # front, rear, half width in base_link (Nav2 footprint)
SHRINK = 0.08
STEP_S, STEP_M, STEP_YAW = 2.5, 0.45, math.radians(25)     # further apart: what lies between is not known
SS = 4                                     # sub-cells per cell side: only cells WHOLLY under the body count
OCC, FREE = 89, 254                        # occupied: pixel below OCC (occupied_thresh 0.65)


def load_poses(path):
    out = []
    for line in open(path):
        if line.strip() and not line.startswith('#'):
            t, x, y, _, qx, qy, qz, qw = map(float, line.split()[:8])
            out.append((t, x, y, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))))
    return sorted(out)


def swept(shape, res, origin, poses):
    """Cells wholly under the shrunk body somewhere on the drive."""
    h, w = shape
    f, b, s = BODY[0] - SHRINK, BODY[1] + SHRINK, BODY[2] - SHRINK
    done = np.zeros(shape, bool)
    for p, n in zip(poses, poses[1:]):
        da = math.remainder(n[3] - p[3], math.tau)
        d = math.hypot(n[1] - p[1], n[2] - p[2])
        if n[0] - p[0] > STEP_S or d > STEP_M or abs(da) > STEP_YAW:
            continue
        for k in np.linspace(0, 1, 2 + int(max(d / 0.03, abs(da) / 0.05))):
            x, y, a = p[1] + k * (n[1] - p[1]), p[2] + k * (n[2] - p[2]), p[3] + k * da
            c, q = math.cos(a), math.sin(a)
            pts = [((x + c * u - q * v - origin[0]) / res, h - (y + q * u + c * v - origin[1]) / res)
                   for u, v in ((f, s), (f, -s), (b, -s), (b, s))]
            i0, i1 = max(0, int(min(i for i, _ in pts))), min(w, int(max(i for i, _ in pts)) + 1)
            j0, j1 = max(0, int(min(j for _, j in pts))), min(h, int(max(j for _, j in pts)) + 1)
            if i1 <= i0 or j1 <= j0:
                continue
            m = Image.new('1', ((i1 - i0) * SS, (j1 - j0) * SS))
            # -0.5: PIL paints a sub-cell by its centre index
            ImageDraw.Draw(m).polygon([((i - i0) * SS - .5, (j - j0) * SS - .5) for i, j in pts], fill=1)
            done[j0:j1, i0:i1] |= np.array(m).reshape(j1 - j0, SS, i1 - i0, SS).all(axis=(1, 3))
    return done


def clean(img, res, origin, poses):
    """-> (cleaned image, [[x, y], ...] centres of the cleared cells in map metres)."""
    if abs(origin[2]) > 1e-9:
        raise ValueError('rotated maps are not supported')
    clear = (img < OCC) & swept(img.shape, res, origin, poses)
    out = img.copy()
    out[clear] = FREE
    h = img.shape[0]
    return out, [[round(origin[0] + (i + .5) * res, 3), round(origin[1] + (h - 1 - j + .5) * res, 3)]
                 for j, i in zip(*np.nonzero(clear))]


if __name__ == '__main__':
    y = yaml.safe_load(open(sys.argv[2]))
    a = np.array(Image.open(sys.argv[1]).convert('L'))
    _, cells = clean(a, y['resolution'], y['origin'], load_poses(sys.argv[3]))
    print(f'{len(cells)} of {(a < OCC).sum()} obstacle cells were driven over:', cells)
