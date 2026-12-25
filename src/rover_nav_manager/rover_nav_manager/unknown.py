"""Never-mapped space must be closed for the planner: proof from its own costmap. No ROS (2026-12-25, found by the WSL side).

The export draws unknown cells with 205. With free_thresh 0.25 in the map YAML Nav2 read them as FREE (p = 0.196), so a route could leave through a
gap in a wall into space nobody has seen, although the planner was told to stay out of unknown space. The export now writes 0.10; this check proves the result.
"""
import io

import numpy as np
import yaml
from PIL import Image

CLOSED = 99                        # OccupancyGrid value of a cell the body's centre may not enter (99 inscribed, 100 lethal); -1 = unknown


class Unknown:
    def __init__(self, yaml_text, png):
        """The map as map_server gets it. Raises on anything unreadable."""
        m = yaml.safe_load(yaml_text)
        a = np.array(Image.open(io.BytesIO(png)).convert('L'))
        self.res, (self.x, self.y, yaw) = float(m['resolution']), (float(v) for v in m['origin'])
        if m.get('negate') or abs(yaw) > 1e-9:
            raise ValueError('negated or rotated map')
        self.cells = np.flipud((a > 89) & (a < 250))                    # neither wall (0) nor floor (254); row 0 = lowest y, as in the costmap

    def passable(self, info, data):
        """How many never-mapped cells the planner could enter; None = this costmap is not on the grid of this map."""
        h, w = self.cells.shape
        o = info.origin.position
        if (info.width, info.height) != (w, h) or abs(info.resolution - self.res) > 1e-6 or max(abs(o.x - self.x), abs(o.y - self.y)) > 1e-3:
            return None
        c = np.asarray(data, dtype=np.int16).reshape(h, w)
        return int((self.cells & (c >= 0) & (c < CLOSED)).sum())
