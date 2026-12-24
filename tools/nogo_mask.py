#!/usr/bin/env python3
"""nogo.json -> nogo_mask.png + nogo_mask.yaml beside it (the mask Nav2's KeepoutFilter loads).

    tools/nogo_mask.py <map export dir>          e.g. ~/map_export/Indoor_House_nocrop

Refuses zones drawn on another image of the map."""
import hashlib
import math
import os
import sys

import yaml
from PIL import Image, ImageDraw

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../src/rover_nav_manager'))
from rover_nav_manager.nogo import Zones, inside  # noqa: E402

d = os.path.abspath(os.path.expanduser(sys.argv[1]))
z = Zones.load(f'{d}/nogo.json')
m = yaml.safe_load(open(f'{d}/{z.map}.yaml'))
img = os.path.join(d, m['image'])
if hashlib.sha256(open(img, 'rb').read()).hexdigest() != z.sha:
    sys.exit('nogo.json was drawn on another image of this map')
r, (ox, oy, yaw) = m['resolution'], m['origin']
if abs(yaw) > 1e-9:
    sys.exit('rotated maps are not supported')
w, h = Image.open(img).size
mask = Image.new('L', (w, h), 255)
px = mask.load()
draw = ImageDraw.Draw(mask)
for _, poly in z.zones:                       # outline included: a touched cell is blocked
    draw.polygon([(math.floor((x - ox) / r), h - 1 - math.floor((y - oy) / r)) for x, y in poly], fill=0, outline=0)
for j in range(h):                            # and every cell whose centre is inside, whatever the rounding
    for i in range(w):
        if px[i, h - 1 - j] and any(inside((ox + (i + 0.5) * r, oy + (j + 0.5) * r), poly) for _, poly in z.zones):
            px[i, h - 1 - j] = 0
mask.save(f'{d}/nogo_mask.png')
yaml.safe_dump({'image': 'nogo_mask.png', 'resolution': r, 'origin': [ox, oy, 0.0], 'negate': 0, 'mode': 'trinary',
                'occupied_thresh': 0.65, 'free_thresh': 0.25}, open(f'{d}/nogo_mask.yaml', 'w'))
print(f'{len(z.zones)} zones, {sum(1 for v in mask.getdata() if v == 0)} cells blocked -> {d}/nogo_mask.yaml')
