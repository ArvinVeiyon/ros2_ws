"""TESTS ONLY: what the Gemini 336L on Terra's front edge would see. Exact rays against a floor with holes, boxes and ramps; no picture, no light.

  World(things, wall)   things: dicts in world metres, all along the axes
    hole  x0 y0 x1 y1 d            floor missing, bottom d below
    box   x0 y0 x1 y1 z0 z1        anything standing or hanging: step, kerb, cable, low box, table top
    ramp  x0 y0 x1 y1 h            rises along x from 0 to h
  wall(x, y, angles) -> distance to the next wall per angle (optional)
Not in here: dark, shiny or wet floors, grass, sunlight. Those only the real Gemini can answer."""
import numpy as np

CAM, PITCH = (0.331, 0.0475, 0.332), 0.0315          # launch/depth_to_scan.launch.py, live since 12-19
W, H, FOV_H, FOV_V = 283, 160, 90.0, 65.0            # 848 x 480 with point cloud decimation 3
NEAR, FAR = 0.31, 5.0


def rays():
    u = np.tan(np.radians(FOV_H / 2)) * np.linspace(1, -1, W)             # left positive
    v = np.tan(np.radians(FOV_V / 2)) * np.linspace(1, -1, H)             # up positive
    U, V = [a.ravel() for a in np.meshgrid(u, v)]
    c, s = np.cos(PITCH), np.sin(PITCH)
    d = np.c_[c + V * s, U, V * c - s]                                    # base_link: x forward, y left, z up
    return d                                                              # length along the optical axis = 1, so t = depth


D = rays()


def look(things, pose, wall=None, rng=None, tilt=(0.0, 0.0)):
    """-> points in base_link (NaN = nothing came back). tilt: pitch, roll of the real floor against base_link [rad], small."""
    rng = rng or np.random.default_rng(0)
    x, y, yaw = pose
    co, si = np.cos(yaw), np.sin(yaw)
    o = np.array([x + co * CAM[0] - si * CAM[1], y + si * CAM[0] + co * CAM[1], CAM[2]])
    dz = D[:, 2] + tilt[0] * D[:, 0] + tilt[1] * D[:, 1]
    oz = o[2] + tilt[0] * CAM[0] + tilt[1] * CAM[1]
    d = np.c_[co * D[:, 0] - si * D[:, 1], si * D[:, 0] + co * D[:, 1], dz]
    t = np.full(len(d), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        tf = np.where(d[:, 2] < 0, -oz / d[:, 2], np.inf)
        px, py = o[0] + tf * d[:, 0], o[1] + tf * d[:, 1]
        floor = np.where(np.isfinite(tf), tf, np.inf)
        for q in things:
            inside = (px > q['x0']) & (px < q['x1']) & (py > q['y0']) & (py < q['y1']) & np.isfinite(tf)
            if q['kind'] == 'hole':
                out = np.minimum(np.where(d[:, 0] > 0, (q['x1'] - o[0]) / d[:, 0], (q['x0'] - o[0]) / d[:, 0]),
                                 np.where(d[:, 1] > 0, (q['y1'] - o[1]) / d[:, 1], (q['y0'] - o[1]) / d[:, 1]))
                floor = np.where(inside, np.minimum(out, (-q['d'] - oz) / d[:, 2]), floor)
            elif q['kind'] == 'ramp':
                k = q['h'] / (q['x1'] - q['x0'])
                tr = (oz - k * (o[0] - q['x0'])) / (k * d[:, 0] - d[:, 2])
                rx, ry = o[0] + tr * d[:, 0], o[1] + tr * d[:, 1]
                t = np.where((tr > 0) & (rx >= q['x0']) & (rx <= q['x1']) & (ry > q['y0']) & (ry < q['y1']), np.minimum(t, tr), t)
            else:
                a = [np.sort(np.stack([(q[l] - p) / v, (q[u] - p) / v]), 0) for l, u, p, v in
                     (('x0', 'x1', o[0], d[:, 0]), ('y0', 'y1', o[1], d[:, 1]), ('z0', 'z1', oz, d[:, 2]))]
                near, far = np.max([s[0] for s in a], 0), np.min([s[1] for s in a], 0)
                t = np.where((near <= far) & (near > 0), np.minimum(t, near), t)
    t = np.minimum(t, floor)
    if wall is not None:
        a = np.linspace(-0.9, 0.9, 241)
        r = wall(o[0], o[1], a + yaw)
        t = np.minimum(t, np.interp(np.arctan2(D[:, 1], D[:, 0]), a, r) / np.hypot(D[:, 0], D[:, 1]))
    t = t + rng.normal(0.0, 1.0, len(t)) * (0.0015 + 0.0025 * np.minimum(t, FAR) ** 2)      # stereo: grows with the square, 1 cm at 2 m
    t[(t < NEAR) | (t > FAR) | (rng.random(len(t)) < 0.02)] = np.nan
    return np.array(CAM) + D * t[:, None]
