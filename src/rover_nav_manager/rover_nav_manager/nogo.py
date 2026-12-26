"""No-go zones of a saved map: pure geometry, no ROS (2026-12-25, operator-approved zones, glass balcony door).

File nogo.json beside the map export (made by the operator's approval, `zones: []` = none needed):
  {"map": name, "map_sha256": sha256 of the map image, "zones": [{"id", "name", "polygon": [[x, y], ...]}]}

Nav2 keeps the rover out with a KeepoutFilter (mask made by tools/nogo_mask.py). This module lets
rover_nav_manager prove that it does, refuse goals at a zone, and stop if the body touches one anyway.
"""

import json
import math

BODY = ((0.370, 0.225), (0.370, -0.225), (-0.385, -0.225), (-0.385, 0.225))    # = the Nav2 footprint. Front = the nudge bar: 75 cm long (operator's tape 2026-12-26)
GOAL_CLEAR_M = 0.46                # body corner to centre: a goal this far away is clear at any heading
LETHAL = 100


def inside(p, poly):
    x, y = p
    hit = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            hit = not hit
    return hit


def seg_dist(p, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    n = dx * dx + dy * dy
    t = max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / n)) if n else 0.0
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def distance(p, poly):
    """0 inside, else metres to the edge."""
    return 0.0 if inside(p, poly) else min(seg_dist(p, a, b) for a, b in zip(poly, poly[1:] + poly[:1]))


def _cross(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    # Boxes first: without them two edges on ONE line count as crossing however far apart they are.
    return all(max(min(a[k], b[k]), min(c[k], d[k])) <= min(max(a[k], b[k]), max(c[k], d[k])) for k in (0, 1)) and \
        side(a, b, c) * side(a, b, d) <= 0 and side(c, d, a) * side(c, d, b) <= 0


def overlap(a, b):
    return inside(a[0], b) or inside(b[0], a) or any(
        _cross(p, q, r, s) for p, q in zip(a, a[1:] + a[:1]) for r, s in zip(b, b[1:] + b[:1]))


class Zones:
    def __init__(self, doc):
        """Raises on anything malformed: a zone file that cannot be read protects nothing."""
        self.map, self.sha = doc['map'], doc['map_sha256']
        self.zones = []
        for z in doc['zones']:
            poly = [(float(x), float(y)) for x, y in z['polygon']]
            if len(poly) < 3 or not all(math.isfinite(v) for p in poly for v in p):
                raise ValueError(f"zone {z.get('id')}: bad polygon")
            self.zones.append((str(z['id']), poly))
        if not isinstance(self.map, str) or not isinstance(self.sha, str):
            raise ValueError('map and map_sha256 must be text')

    @classmethod
    def load(cls, path):
        with open(path) as f:
            return cls(json.load(f))

    def body_in(self, pose):
        """Id of the zone the rover's body touches, or None."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        body = [(pose[0] + c * u - s * v, pose[1] + s * u + c * v) for u, v in BODY]
        return next((i for i, poly in self.zones if overlap(body, poly)), None)

    def near(self, x, y, clear=GOAL_CLEAR_M):
        return next((i for i, poly in self.zones if distance((x, y), poly) < clear), None)

    def active_in(self, info, data):
        """Does this costmap (nav_msgs/OccupancyGrid info + data) block every zone? Every cell whose
        centre lies in a zone must be lethal, edge and unknown cells included. A zone with no cell in the costmap is out of the planner's reach."""
        r, ox, oy, w, h = info.resolution, info.origin.position.x, info.origin.position.y, info.width, info.height
        for _, poly in self.zones:
            xs, ys = [p[0] for p in poly], [p[1] for p in poly]
            for j in range(max(0, int((min(ys) - oy) / r)), min(h, int((max(ys) - oy) / r) + 1)):
                for i in range(max(0, int((min(xs) - ox) / r)), min(w, int((max(xs) - ox) / r) + 1)):
                    c = (ox + (i + 0.5) * r, oy + (j + 0.5) * r)
                    if data[j * w + i] != LETHAL and inside(c, poly):
                        return False
        return True
