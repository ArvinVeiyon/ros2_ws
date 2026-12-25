#!/usr/bin/env python3
"""nogo.json -> nogo_mask.png + nogo_mask.yaml beside it (the mask Nav2's KeepoutFilter loads).

    tools/nogo_mask.py <map export dir>          e.g. ~/map_export/Indoor_House_nocrop

Refuses zones drawn on another image of the map. G-Control's zones-put (map_zones.py) makes the mask with the same code."""
import hashlib
import math
import os
import sys

import yaml
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.join(os.path.dirname(os.path.realpath(__file__)), '../src/rover_nav_manager'))
from rover_nav_manager.nogo import Zones, inside  # noqa: E402


class Refused(Exception):
    pass


def make(d, z):
    """-> (mask image, its yaml as a dict, blocked cells per zone id)."""
    m = yaml.safe_load(open(f'{d}/{z.map}.yaml'))
    img = os.path.join(d, m['image'])
    if hashlib.sha256(open(img, 'rb').read()).hexdigest() != z.sha:
        raise Refused('nogo.json was drawn on another image of this map')
    r, (ox, oy, yaw) = m['resolution'], m['origin']
    if abs(yaw) > 1e-9:
        raise Refused('rotated maps are not supported')
    w, h = Image.open(img).size
    # 205 with free_thresh 0.10 = unknown = "nothing to say here". With 255 (free) the KeepoutFilter opened every never-mapped cell for the planner.
    mask, count = Image.new('L', (w, h), 205), {}
    for i_, poly in z.zones:
        one = Image.new('L', (w, h), 255)     # outline included: a touched cell is blocked
        ImageDraw.Draw(one).polygon([(math.floor((x - ox) / r), h - 1 - math.floor((y - oy) / r)) for x, y in poly],
                                    fill=0, outline=0)
        px, xs, ys = one.load(), [p[0] for p in poly], [p[1] for p in poly]
        for j in range(max(0, int((min(ys) - oy) / r) - 1), min(h, int((max(ys) - oy) / r) + 2)):
            for i in range(max(0, int((min(xs) - ox) / r) - 1), min(w, int((max(xs) - ox) / r) + 2)):
                # and every cell whose centre is inside, whatever the rounding
                if px[i, h - 1 - j] and inside((ox + (i + 0.5) * r, oy + (j + 0.5) * r), poly):
                    px[i, h - 1 - j] = 0
        count[i_] = one.histogram()[0]
        mask.paste(0, mask=one.point(lambda v: 255 - v))
    return mask, {'image': 'nogo_mask.png', 'resolution': r, 'origin': [ox, oy, 0.0], 'negate': 0, 'mode': 'trinary',
                  'occupied_thresh': 0.65, 'free_thresh': 0.10}, count


def save(d, mask, meta):
    """Each file complete or not there."""
    mask.save(f'{d}/.nogo_mask.png.tmp', format='PNG')
    os.replace(f'{d}/.nogo_mask.png.tmp', f'{d}/nogo_mask.png')
    with open(f'{d}/.nogo_mask.yaml.tmp', 'w') as f:
        yaml.safe_dump(meta, f)
    os.replace(f'{d}/.nogo_mask.yaml.tmp', f'{d}/nogo_mask.yaml')


if __name__ == '__main__':
    d = os.path.abspath(os.path.expanduser(sys.argv[1]))
    try:
        z = Zones.load(f'{d}/nogo.json')
        mask, meta, _ = make(d, z)
    except Refused as e:
        sys.exit(str(e))
    save(d, mask, meta)
    print(f'{len(z.zones)} zones, {mask.histogram()[0]} cells blocked -> {d}/nogo_mask.yaml')
