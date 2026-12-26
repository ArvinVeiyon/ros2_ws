"""Is the ground ahead safe to drive on? Pure calculation, no ROS: points of the Gemini in, a remembered map of hazards out.

  update(points in base_link, (x, y, yaw) of the rover in odom)      one depth picture
  lethal     step, low or high obstacle, hole, slope: the body stays off
  rough      uneven, dearer but allowed
  missing    the floor should be visible here and returns nothing: a drop, or a dark / shiny floor. Reported, not blocked (no way to tell them apart)

HOLE    A ray that ends below the floor passed the floor's height earlier. Between that place and its end there is no floor: all of it is marked,
        because from 0.33 m height mostly the far wall of a hole is visible, and its near half never is.
STEP    A jump against the neighbours, not a height above the rover's plane: a ramp within slope_deg is ground, a 4 cm kerb is not. Ground is what
        hangs together with the floor the rover stands on.
MEMORY  Kept in odom: the Gemini first sees the floor about 0.55 m before the front edge and nothing beside or behind. A place changes only when it is seen again.
"""
from dataclasses import dataclass

import numpy as np

LETHAL, ROUGH, FREE, UNKNOWN = 100, 60, 0, -1


@dataclass
class Config:
    cell: float = 0.05
    grid_size: float = 10.0
    recentre_dist: float = 2.0
    cam: tuple = (0.331, 0.0475, 0.332)      # depth lens in base_link (launch/depth_to_scan.launch.py)
    x_min: float = 0.40                      # past the front edge 0.345 and the nudge bar 0.369
    x_max: float = 2.0                       # further out the picture's rows are > 8 cm apart on the floor
    y_max: float = 1.4
    floor_fit_x: tuple = (0.85, 2.0)
    floor_fit_band: float = 0.10
    floor_fit_tol: float = 0.015
    floor_fit_min_pts: int = 200
    floor_fit_max_tilt_deg: float = 6.0
    step_height: float = 0.03
    hole_depth: float = 0.03
    overhead_height: float = 1.0
    slope_deg: float = 12.0
    noise: float = 0.012                     # what two neighbours may differ by noise alone
    rough_std: float = 0.010
    min_pts_cell: int = 3
    hits_to_mark: int = 2
    evidence_cap: int = 4
    missing_max_dist: float = 1.3            # base_link x; the rows are close enough together up to here
    missing_hits: int = 5


class HazardMap:
    def __init__(self, cfg=None, seed=None):
        self.c = c = cfg or Config()
        self.n = int(round(c.grid_size / c.cell))
        z = lambda t: np.zeros((self.n, self.n), t)      # noqa: E731
        self.ev, self.ev_r, self.ev_m = z(np.int8), z(np.int8), z(np.int8)
        self.lethal, self.rough, self.missing, self.seen = z(bool), z(bool), z(bool), z(bool)
        self.origin, self.floor_ok, self.rng = None, False, np.random.default_rng(seed)

    # ------------------------------------------------ the floor the rover stands on
    def fit_floor(self, b):
        c = self.c
        p = b[(np.abs(b[:, 2]) < c.floor_fit_band) & (b[:, 0] > c.floor_fit_x[0]) & (b[:, 0] < c.floor_fit_x[1])]
        if len(p) < c.floor_fit_min_pts:
            return None
        if len(p) > 3000:
            p = p[self.rng.choice(len(p), 3000, replace=False)]
        A = np.c_[p[:, :2], np.ones(len(p))]
        lim, best, n = np.tan(np.radians(c.floor_fit_max_tilt_deg)), None, 0
        for _ in range(40):
            i = self.rng.choice(len(p), 3, replace=False)
            try:
                k = np.linalg.solve(A[i], p[i, 2])
            except np.linalg.LinAlgError:
                continue
            if np.hypot(k[0], k[1]) > lim or abs(k[2]) > 0.03:      # the rover stands on it: near 0 under base_link
                continue
            m = np.abs(A @ k - p[:, 2]) < c.floor_fit_tol
            if m.sum() > n:
                best, n = m, m.sum()
        if best is None or n < max(c.floor_fit_min_pts // 2, 0.3 * len(p)):
            return None
        k = np.linalg.lstsq(A[best], p[best, 2], rcond=None)[0]
        return k if np.hypot(k[0], k[1]) <= lim and abs(k[2]) <= 0.03 else None

    # ------------------------------------------------ one picture, in a grid fixed to the rover
    def judge(self, b):
        """points in base_link -> per cell of the rover's own grid: seen, lethal, rough, missing + the cells' centres"""
        c = self.c
        k = self.fit_floor(b)
        self.floor_ok = k is not None
        k = np.zeros(3) if k is None else k
        nx, ny = int(round((c.x_max - c.x_min) / c.cell)), int(round(2 * c.y_max / c.cell))
        N = nx * ny
        h = b[:, 2] - (b[:, :2] @ k[:2] + k[2])
        cam_h = c.cam[2] - (c.cam[0] * k[0] + c.cam[1] * k[1] + k[2])

        def index(x, y):
            i, j = np.floor((x - c.x_min) / c.cell).astype(int), np.floor((y + c.y_max) / c.cell).astype(int)
            return i * ny + j, (i >= 0) & (i < nx) & (j >= 0) & (j < ny)

        lethal = np.zeros(N, bool)
        # holes: from the place where the ray passed the floor's height to the place where it ended
        low = np.flatnonzero((h < -c.hole_depth) & (h > -3.0) & (b[:, 0] > c.x_min))
        if len(low):
            q, f = b[low, :2], cam_h / (cam_h - h[low])
            cam = np.array(c.cam[:2])
            p0 = cam + (q - cam) * f[:, None]
            hit = np.zeros(N, int)
            for s in np.linspace(0.0, 1.0, 9):
                p = p0 + (q - p0) * s
                far = np.hypot(*(p - p0).T) <= 0.6           # a drop: only its edge, the rest is no floor anyway
                idx, ok = index(p[:, 0], p[:, 1])
                hit += np.bincount(idx[ok & far], minlength=N)
            lethal |= hit >= c.min_pts_cell

        up = h < c.overhead_height
        idx, ok = index(b[:, 0], b[:, 1])
        ok &= up
        idx, hh = idx[ok], h[ok]
        cnt = np.bincount(idx, minlength=N)
        obs = cnt >= c.min_pts_cell
        s1, s2 = np.bincount(idx, hh, N), np.bincount(idx, hh * hh, N)
        with np.errstate(invalid='ignore', divide='ignore'):
            mean = np.where(cnt > 0, s1 / cnt, np.nan)
            std = np.sqrt(np.maximum(s2 / cnt - mean ** 2, 0.0))
        # clearly higher than the cell's own lowest points, or high in the air: an upright face or something above the floor
        lo, hi = np.full(N, np.inf), np.full(N, -np.inf)
        np.minimum.at(lo, idx, hh)
        np.maximum.at(hi, idx, hh)
        tall = np.bincount(idx, hh > lo[idx] + c.step_height + c.noise, N) >= c.min_pts_cell

        # ground: grows from the floor over neighbours without a jump. Rows lie up to 8 cm apart, so also over one empty cell.
        M, O = mean.reshape(nx, ny), (obs & ~tall).reshape(nx, ny)
        tan = np.tan(np.radians(c.slope_deg))
        ground = O & (np.abs(M) < min(c.step_height, c.hole_depth) * 0.6)
        steps = [(dx, dy) for dx in range(-2, 3) for dy in range(-1, 2) if (dx, dy) != (0, 0)]
        for _ in range(nx + ny):
            new = np.zeros_like(ground)
            for dx, dy in steps:
                g, m = np.roll(ground, (dx, dy), (0, 1)), np.roll(M, (dx, dy), (0, 1))
                if dx > 0: g[:dx] = False
                if dx < 0: g[dx:] = False
                if dy > 0: g[:, :dy] = False
                if dy < 0: g[:, dy:] = False
                with np.errstate(invalid='ignore'):
                    new |= g & (np.abs(M - m) <= tan * c.cell * np.hypot(dx, dy) + c.noise * 0.75)
            new &= O & ~ground
            if not new.any():
                break
            ground |= new
        # small things: single points against the ground AROUND their cell. The cell's own mean hides a 4 cm wide object.
        around = np.full((24, nx, ny), np.nan)
        for n, (dx, dy) in enumerate((a, b) for a in range(-2, 3) for b in range(-2, 3) if (a, b) != (0, 0)):
            sx, dxs = (slice(0, nx - dx), slice(dx, nx)) if dx >= 0 else (slice(-dx, nx), slice(0, nx + dx))
            sy, dys = (slice(0, ny - dy), slice(dy, ny)) if dy >= 0 else (slice(-dy, ny), slice(0, ny + dy))
            around[n][dxs, dys] = np.where(ground, M, np.nan)[sx, sy]
        known = np.isfinite(around).sum(0) >= 5
        local = np.full((nx, ny), np.nan)
        local[known] = np.nanmedian(around[:, known], 0)
        far = np.hypot(b[ok, 0] - c.cam[0], b[ok, 1] - c.cam[1])
        with np.errstate(invalid='ignore'):
            above = hh - local.ravel()[idx] > c.step_height - 0.005 + 0.0045 * far ** 2      # 2 sigma of the depth noise
        small = np.bincount(idx, above, N) >= c.min_pts_cell
        ground = ground.ravel()
        with np.errstate(invalid='ignore'):
            off = obs & ~ground & (np.abs(mean) > min(c.step_height, c.hole_depth))
        slope = self.slopes(M, O & ground.reshape(nx, ny), tan).ravel()
        lethal |= tall | off | slope | small
        rough = obs & ~lethal & (std > c.rough_std + 0.3 * tan * c.cell)

        # floor expected, nothing there: inside the view, near enough, nothing standing before it
        gx, gy = c.x_min + (np.arange(nx) + 0.5) * c.cell, -c.y_max + (np.arange(ny) + 0.5) * c.cell
        X, Y = [a.ravel() for a in np.meshgrid(gx, gy, indexing='ij')]
        dx, dy = X - c.cam[0], Y - c.cam[1]
        dist, az = np.hypot(dx, dy), np.arctan2(dy, dx)
        view = (dist > c.cam[2] / np.tan(np.radians(30.0))) & (np.abs(az) < np.radians(40.0)) & (X < c.missing_max_dist)
        sect = np.floor((az + np.pi) / np.radians(3.0)).astype(int)
        block = np.full(sect.max() + 2, np.inf)
        np.minimum.at(block, sect[lethal | tall], dist[lethal | tall])
        missing = view & (cnt == 0) & (dist < block[sect]) & self.floor_ok
        return obs, lethal, rough, missing, X, Y

    def slopes(self, M, G, tan):
        """Ground that hangs together but is too steep: the height difference over 0.20 m."""
        out = np.zeros_like(G)
        for ax in (0, 1):
            a, b = np.roll(M, 2, ax), np.roll(M, -2, ax)
            ok = np.roll(G, 2, ax) & np.roll(G, -2, ax)
            s = [slice(None)] * 2
            for e in (slice(0, 2), slice(-2, None)):
                s[ax] = e
                ok[tuple(s)] = False
            with np.errstate(invalid='ignore'):
                out |= G & ok & (np.abs(a - b) > tan * 4 * self.c.cell + self.c.noise * 0.5)
        return out

    # ------------------------------------------------ memory
    def recentre(self, x, y):
        half = self.c.grid_size / 2
        if self.origin is None:
            self.origin = np.array([x - half, y - half])
            return
        d = np.array([x, y]) - self.origin - half
        if np.hypot(*d) < self.c.recentre_dist:
            return
        dx, dy = np.round(d / self.c.cell).astype(int)
        for g in (self.ev, self.ev_r, self.ev_m, self.lethal, self.rough, self.missing, self.seen):
            g[:] = np.roll(g, (-dy, -dx), (0, 1))
            if dy: g[slice(-dy, None) if dy > 0 else slice(0, -dy)] = 0
            if dx: g[:, slice(-dx, None) if dx > 0 else slice(0, -dx)] = 0
        self.origin += np.array([dx, dy]) * self.c.cell

    def _update(self, ev, mark, obs, hit, need):
        ev[obs & hit] = np.minimum(ev[obs & hit] + 1, max(self.c.evidence_cap, need))
        ev[obs & ~hit] = np.maximum(ev[obs & ~hit] - 1, 0)
        mark[ev >= need] = True
        mark[ev == 0] = False

    def update(self, b, pose):
        x, y, yaw = pose
        self.recentre(x, y)
        b = b[np.isfinite(b).all(1)]
        b = b[(b[:, 0] > self.c.x_min) & (np.abs(b[:, 1]) < 3.0) & (b[:, 0] < 5.0)]
        obs, lethal, rough, missing, X, Y = self.judge(b)
        co, si, N = np.cos(yaw), np.sin(yaw), self.n * self.n
        # every odom cell takes the verdict of the rover cell under its centre: no gaps from the turning of one grid against the other
        rows, cols = np.mgrid[0:self.n, 0:self.n]
        px, py = self.origin[0] + (cols + 0.5) * self.c.cell - x, self.origin[1] + (rows + 0.5) * self.c.cell - y
        bx, by = co * px + si * py, -si * px + co * py
        nx, ny = int(round((self.c.x_max - self.c.x_min) / self.c.cell)), int(round(2 * self.c.y_max / self.c.cell))
        i, j = np.floor((bx - self.c.x_min) / self.c.cell).astype(int), np.floor((by + self.c.y_max) / self.c.cell).astype(int)
        ok = (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
        take = lambda a: np.where(ok, a[np.clip(i * ny + j, 0, nx * ny - 1)], False)      # noqa: E731
        O, L, R, F = take(obs), take(lethal), take(rough), take(missing)
        self._update(self.ev, self.lethal, O | L, L, self.c.hits_to_mark)
        self._update(self.ev_r, self.rough, O, R, self.c.hits_to_mark)
        self._update(self.ev_m, self.missing, O | F, F, self.c.missing_hits)
        self.seen |= O

    def grid(self):
        d = np.full((self.n, self.n), UNKNOWN, np.int8)
        d[self.seen], d[self.rough], d[self.lethal] = FREE, ROUGH, LETHAL
        return d

    def at(self, x, y, what='lethal'):
        i, j = int((y - self.origin[1]) / self.c.cell), int((x - self.origin[0]) / self.c.cell)
        return bool(getattr(self, what)[i, j])
