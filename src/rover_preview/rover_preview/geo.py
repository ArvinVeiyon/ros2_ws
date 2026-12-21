"""WGS84 <-> local ENU, and PX4 NED <-> ROS ENU. Pure Python, double precision.

LocalCartesian about a FIXED surveyed origin (lat0, lon0, h0), via ECEF, as agreed with
Codex (inbox/2026-12-22_preview_service_design.md, step 2):
  * h0 is ELLIPSOID height. Never substitute MSL (PX4 `alt` is AMSL; `alt_ellipsoid`
    on vehicle_global_position is the one to use).
  * 2D preview vertices are projected at the origin height and planned at z = 0.
  * Extent is limited (MAX_EXTENT_M): a preview site is metres to a few km, and a
    tangent plane further out is not what the planner thinks it is.

Frames:  ENU  x = east,  y = north, z = up       (ROS map / odom)
         NED  x = north, y = east,  z = down     (PX4 local position)
Heading: PX4 yaw / heading = clockwise from TRUE north  ->  ENU yaw = pi/2 - heading.
"""

import math

A = 6378137.0                       # WGS84 semi-major axis [m]
F = 1.0 / 298.257223563             # WGS84 flattening
E2 = F * (2.0 - F)                  # first eccentricity squared
B = A * (1.0 - F)
EP2 = (A * A - B * B) / (B * B)     # second eccentricity squared
MAX_EXTENT_M = 10000.0              # refuse points further than this from the origin


def wrap(a):
    """Angle to [-pi, pi)."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def geodetic_to_ecef(lat_deg, lon_deg, h):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    s, c = math.sin(lat), math.cos(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    return ((n + h) * c * math.cos(lon), (n + h) * c * math.sin(lon), (n * (1.0 - E2) + h) * s)


def ecef_to_geodetic(x, y, z):
    """Bowring's method with two refinements: sub-millimetre at any terrestrial height."""
    lon = math.atan2(y, x)
    p = math.hypot(x, y)
    th = math.atan2(z * A, p * B)
    lat = math.atan2(z + EP2 * B * math.sin(th) ** 3, p - E2 * A * math.cos(th) ** 3)
    for _ in range(2):
        s = math.sin(lat)
        n = A / math.sqrt(1.0 - E2 * s * s)
        h = p / math.cos(lat) - n if abs(lat) < math.radians(80) else z / s - n * (1.0 - E2)
        lat = math.atan2(z, p * (1.0 - E2 * n / (n + h)))
    s = math.sin(lat)
    n = A / math.sqrt(1.0 - E2 * s * s)
    h = p / math.cos(lat) - n if abs(lat) < math.radians(80) else z / s - n * (1.0 - E2)
    return math.degrees(lat), math.degrees(lon), h


class LocalCartesian:
    """Fixed-origin tangent plane. The origin never moves: a new origin is a new origin_id."""

    def __init__(self, lat0_deg, lon0_deg, h0_m, origin_id):
        for v in (lat0_deg, lon0_deg, h0_m):
            if not math.isfinite(v):
                raise ValueError('non-finite origin')
        if not (-90.0 < lat0_deg < 90.0 and -180.0 <= lon0_deg <= 180.0):
            raise ValueError(f'origin out of range: {lat0_deg}, {lon0_deg}')
        if abs(lat0_deg) > 80.0:
            raise ValueError('polar origin not supported')
        if not origin_id:
            raise ValueError('origin_id required')
        self.lat0, self.lon0, self.h0, self.origin_id = lat0_deg, lon0_deg, h0_m, origin_id
        self.x0, self.y0, self.z0 = geodetic_to_ecef(lat0_deg, lon0_deg, h0_m)
        la, lo = math.radians(lat0_deg), math.radians(lon0_deg)
        sl, cl, so, co = math.sin(la), math.cos(la), math.sin(lo), math.cos(lo)
        # rows: east, north, up (ECEF -> ENU rotation)
        self.R = ((-so, co, 0.0), (-sl * co, -sl * so, cl), (cl * co, cl * so, sl))

    def forward(self, lat_deg, lon_deg, h_m=None):
        """WGS84 -> ENU (e, n, u). h_m None = project at the origin height (2D preview)."""
        if not (math.isfinite(lat_deg) and math.isfinite(lon_deg)):
            raise ValueError('non-finite coordinate')
        if not (-90.0 <= lat_deg <= 90.0 and -180.0 <= lon_deg <= 180.0):
            raise ValueError(f'coordinate out of range: {lat_deg}, {lon_deg}')
        if abs(wrap(math.radians(lon_deg - self.lon0))) > math.radians(1.0) or \
                abs(lat_deg - self.lat0) > 1.0:
            raise ValueError('coordinate too far from origin (or across the antimeridian)')
        x, y, z = geodetic_to_ecef(lat_deg, lon_deg, self.h0 if h_m is None else h_m)
        d = (x - self.x0, y - self.y0, z - self.z0)
        e, n, u = (sum(r[i] * d[i] for i in range(3)) for r in self.R)
        if math.hypot(e, n) > MAX_EXTENT_M:
            raise ValueError(f'{math.hypot(e, n):.0f} m from origin > {MAX_EXTENT_M:.0f} m')
        return e, n, u

    def reverse(self, e, n, u=0.0):
        """ENU -> WGS84 (lat, lon, h)."""
        if math.hypot(e, n) > MAX_EXTENT_M:
            raise ValueError('point too far from origin')
        R = self.R
        x = self.x0 + R[0][0] * e + R[1][0] * n + R[2][0] * u
        y = self.y0 + R[0][1] * e + R[1][1] * n + R[2][1] * u
        z = self.z0 + R[0][2] * e + R[1][2] * n + R[2][2] * u
        return ecef_to_geodetic(x, y, z)


def ned_to_enu(x_n, y_e, z_d):
    """PX4 local NED position -> ENU."""
    return y_e, x_n, -z_d


def heading_to_enu_yaw(heading_rad):
    """PX4 yaw/heading (clockwise from true north) -> ENU yaw (counter-clockwise from east)."""
    return wrap(math.pi / 2.0 - heading_rad)


def enu_yaw_to_heading(yaw_rad):
    return wrap(math.pi / 2.0 - yaw_rad)


def quat_frd_ned_to_enu_yaw(qw, qx, qy, qz):
    """PX4 vehicle_attitude q (body FRD -> world NED) -> yaw of body FLU in ENU.

    Yaw of FRD in NED is the PX4 heading; converting both world (NED->ENU) and body
    (FRD->FLU) leaves yaw_enu = pi/2 - heading (roll/pitch do not change it)."""
    heading = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return heading_to_enu_yaw(heading)
