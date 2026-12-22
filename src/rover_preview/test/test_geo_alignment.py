"""geo + alignment unit tests -- no ROS.  pytest -q"""

import itertools
import math
import random

import pytest

from rover_preview import alignment as al
from rover_preview import geo

# Reference arc lengths of 1e-4 deg on WGS84 (from the standard 1-degree values:
# lat @45 = 111132.954 m, lon @45 = 78846.806 m, lon @equator = 111319.4908 m).
REF = [((45.0, 0.0), (1e-4, 0.0), (0.0, 11.1132954)),
       ((45.0, 0.0), (0.0, 1e-4), (7.8846806, 0.0)),
       ((0.0, 0.0), (0.0, 1e-4), (11.13194908, 0.0))]


@pytest.mark.parametrize('origin,delta,expect', REF)
def test_forward_matches_reference_arcs(origin, delta, expect):
    lc = geo.LocalCartesian(origin[0], origin[1], 0.0, 'ref')
    e, n, u = lc.forward(origin[0] + delta[0], origin[1] + delta[1])
    assert abs(e - expect[0]) < 1e-3 and abs(n - expect[1]) < 1e-3, (e, n)
    assert abs(u) < 1e-3


def test_round_trip_5km():
    lc = geo.LocalCartesian(12.90045, 80.2012, -80.0, 'field')   # the 12-20 test spot, ellipsoid h
    rnd = random.Random(7)
    for _ in range(200):
        e, n = rnd.uniform(-5000, 5000), rnd.uniform(-5000, 5000)
        lat, lon, h = lc.reverse(e, n, 0.0)
        e2, n2, u2 = lc.forward(lat, lon, h)
        assert math.hypot(e2 - e, n2 - n) < 1e-6 and abs(u2) < 1e-6


def test_origin_is_zero_and_2d_projects_at_origin_height():
    lc = geo.LocalCartesian(12.90045, 80.2012, -80.0, 'field')
    assert max(abs(v) for v in lc.forward(12.90045, 80.2012)) < 1e-9
    lat, lon, h = lc.reverse(30.0, 40.0)
    assert abs(lc.forward(lat, lon)[0] - 30.0) < 1e-6        # h ignored when None


def test_rejections():
    lc = geo.LocalCartesian(12.9, 80.2, 0.0, 'f')
    for bad in [(math.nan, 80.2), (12.9, math.inf), (91.0, 80.2), (12.9, 181.0), (14.5, 80.2)]:
        with pytest.raises(ValueError):
            lc.forward(*bad)
    with pytest.raises(ValueError):
        lc.forward(12.9, 80.2 + 0.2)          # ~21.7 km > MAX_EXTENT_M
    with pytest.raises(ValueError):
        geo.LocalCartesian(12.9, 80.2, 0.0, '')
    # Across the antimeridian: 179.9999 E -> 179.99999 W is 0.00011 deg = 12.245 m EAST, not 40,000 km west.
    edge = geo.LocalCartesian(0.0, 179.9999, 0.0, 'am')
    assert abs(edge.forward(0.0, -179.99999)[0] - 0.00011 * 111319.4908) < 1e-3


def test_heading_and_ned():
    assert abs(geo.heading_to_enu_yaw(0.0) - math.pi / 2) < 1e-12          # north
    assert abs(geo.heading_to_enu_yaw(math.pi / 2)) < 1e-12               # east
    assert abs(geo.wrap(geo.heading_to_enu_yaw(math.pi) + math.pi / 2)) < 1e-12   # south
    h = math.radians(30)
    q = (math.cos(h / 2), 0.0, 0.0, math.sin(h / 2))                       # FRD->NED, yaw 30 deg
    assert abs(geo.quat_frd_ned_to_enu_yaw(*q) - math.radians(60)) < 1e-12
    assert geo.ned_to_enu(1.0, 2.0, 3.0) == (2.0, 1.0, -3.0)


# ---------------------------------------------------------------- alignment
LIM = {'max_eph_m': 1.0, 'max_heading_err_rad': math.radians(5), 'max_age_s': 0.5,
       'max_jump_m': 1.0, 'max_yaw_resid_rad': math.radians(10), 'stable_samples': 3}
ORIGIN = (12.90045, 80.2012, -80.0)
_SAMPLE = itertools.count(1_000_000, 200_000)      # PX4 timestamp_sample [us], 5 Hz


def good(lat=ORIGIN[0], lon=ORIGIN[1], heading=0.0, **kw):
    s = dict(lat=lat, lon=lon, lat_lon_valid=True, xy_valid=True, dead_reckoning=False, eph=0.3,
             heading=heading, heading_valid=True, heading_err=0.01, timestamp_ok=True, age_s=0.05,
             xy_reset=0, heading_reset=0, lat_lon_reset=0, quat_reset=0, ref_timestamp=100,
             sample_us=next(_SAMPLE))
    s.update(kw)
    return s


def mk(src='fixture', limits=LIM):
    return al.Alignment(geo.LocalCartesian(*ORIGIN, 'field'), limits, heading_source=src)


def feed(a, s, odom=(0.0, 0.0, 0.0), n=1):
    """n DISTINCT samples (fresh sample_us each), otherwise identical to s."""
    ev = None
    for _ in range(n):
        ev = a.update(dict(s, sample_us=next(_SAMPLE)), odom) or ev
    return ev


def test_default_heading_source_never_aligns():
    a = mk('none')
    feed(a, good(), n=20)
    assert a.state == 'UNALIGNED' and a.reason == 'HEADING_UNTRUSTED' and a.epoch == 0


def test_missing_limits_fail_closed():
    lim = dict(LIM)
    lim['max_jump_m'] = None
    a = mk(limits=lim)
    feed(a, good(), n=20)
    assert a.state == 'UNALIGNED' and a.reason == 'LIMITS_MISSING'


def test_align_and_map_odom():
    a = mk()
    # rover 10 m north of the origin, heading EAST; odom says base at (2, 1) facing +x
    lat = ORIGIN[0] + 10.0 / 110575.0
    odom = (2.0, 1.0, 0.0)
    feed(a, good(lat=lat, heading=math.pi / 2), odom, n=2)
    assert a.state == 'UNALIGNED'
    feed(a, good(lat=lat, heading=math.pi / 2), odom)
    assert a.state == 'ALIGNED' and a.epoch == 1
    x, y, t = a.map_base(odom)
    assert abs(x) < 0.01 and abs(y - 10.0) < 0.05 and abs(t) < 1e-9
    # wheel odom moves 3 m forward: map moves 3 m east
    x2, y2, _ = a.map_base((5.0, 1.0, 0.0))
    assert abs(x2 - 3.0) < 0.01 and abs(y2 - y) < 1e-9


def test_reset_invalidates_once_then_realigns_with_new_epoch():
    a = mk()
    feed(a, good(), n=3)
    assert (a.state, a.epoch) == ('ALIGNED', 1)
    ev = a.update(good(heading_reset=1), (0, 0, 0))
    assert ev['state'] == 'INVALIDATED' and ev['reason'] == 'ESTIMATOR_RESET' and ev['epoch'] == 2
    assert a.map_odom is None
    feed(a, good(heading_reset=1, eph=5.0), n=10)            # long degraded episode
    assert a.epoch == 2 and a.reason == 'GPS_DEGRADED'        # ONE transition per episode
    feed(a, good(heading_reset=1), n=3)
    assert (a.state, a.epoch) == ('ALIGNED', 3)


@pytest.mark.parametrize('kw,reason', [
    ({'eph': 3.0}, 'GPS_DEGRADED'), ({'lat_lon_valid': False}, 'GPS_DEGRADED'),
    ({'dead_reckoning': True}, 'GPS_DEGRADED'), ({'lat': math.nan}, 'GPS_DEGRADED'),
    ({'age_s': 2.0}, 'SENSOR_STALE'), ({'timestamp_ok': False}, 'SENSOR_STALE'),
    ({'heading_err': 0.5}, 'HEADING_UNTRUSTED'), ({'heading_valid': False}, 'HEADING_UNTRUSTED'),
    ({'ref_timestamp': 101}, 'ESTIMATOR_RESET'), ({'lat_lon_reset': 4}, 'ESTIMATOR_RESET'),
])
def test_each_fault_invalidates(kw, reason):
    a = mk()
    feed(a, good(), n=3)
    ev = a.update(good(**kw), (0, 0, 0))
    assert ev and ev['state'] == 'INVALIDATED' and ev['reason'] == reason and ev['epoch'] == 2


def test_jump_detected_but_consistent_motion_is_not():
    a = mk()
    feed(a, good(), n=3)
    north2m = ORIGIN[0] + 2.0 / 110575.0
    # odom agrees with GPS (2 m north while facing north = +x odom): stays aligned
    assert a.update(good(lat=north2m), (2.0, 0.0, 0.0)) is None and a.state == 'ALIGNED'
    # GPS says 2 m north, odom says stationary: jump
    ev = a.update(good(lat=north2m), (0.0, 0.0, 0.0))
    assert ev['reason'] == 'ALIGNMENT_JUMP'


def test_fault_before_alignment_does_not_bump_epoch():
    a = mk()
    feed(a, good(eph=9.0), n=5)
    feed(a, good(xy_reset=3), n=1)
    assert a.state == 'UNALIGNED' and a.epoch == 0


# ---------------------------------------------------------------- Codex projection review 12-22
def test_stationary_yaw_jump_is_caught():
    """Item 1: a 90 deg yaw disagreement with ZERO position error used to stay ALIGNED."""
    a = mk()
    feed(a, good(), n=3)
    ev = a.update(good(heading=math.pi / 2), (0.0, 0.0, 0.0))
    assert ev and ev['reason'] == 'ALIGNMENT_JUMP' and ev['epoch'] == 2


@pytest.mark.parametrize('h0', [math.pi - 0.02, -math.pi + 0.02])
def test_yaw_residual_wraps_at_pi(h0):
    """Item 1: +179 deg vs -179 deg is 2 deg apart, not 358."""
    a = mk()
    feed(a, good(heading=h0), n=3)
    assert a.update(good(heading=-h0), (0.0, 0.0, 0.0)) is None and a.state == 'ALIGNED'


@pytest.mark.parametrize('kw,reason', [
    ({'heading_err': math.nan}, 'HEADING_UNTRUSTED'), ({'heading_err': -0.01}, 'HEADING_UNTRUSTED'),
    ({'heading_err': math.inf}, 'HEADING_UNTRUSTED'), ({'heading_err': None}, 'HEADING_UNTRUSTED'),
    ({'eph': math.nan}, 'GPS_DEGRADED'), ({'eph': -0.1}, 'GPS_DEGRADED'),
    ({'age_s': math.nan}, 'SENSOR_STALE'), ({'age_s': -0.2}, 'SENSOR_STALE'),
    ({'sample_us': None}, 'SENSOR_STALE'), ({'sample_us': 1.5}, 'SENSOR_STALE'),
])
def test_nonfinite_or_negative_inputs_never_align(kw, reason):
    """Item 2: NaN > limit is False -- every such value must FAIL, before and after alignment."""
    a = mk()
    for _ in range(10):        # not feed(): it would overwrite a bad sample_us
        a.update(dict(good(), **kw), (0.0, 0.0, 0.0))
    assert a.state == 'UNALIGNED' and a.reason == reason and a.epoch == 0
    b = mk()
    feed(b, good(), n=3)
    ev = b.update(good(**kw), (0.0, 0.0, 0.0))
    assert ev and ev['state'] == 'INVALIDATED' and ev['reason'] == reason


@pytest.mark.parametrize('odom', [(math.nan, 0.0, 0.0), (0.0, math.inf, 0.0), (0.0, 0.0, math.nan)])
def test_invalid_odometry_rejected(odom):
    a = mk()
    feed(a, good(), odom, n=10)
    assert a.state == 'UNALIGNED' and a.reason == 'SENSOR_STALE'


@pytest.mark.parametrize('key,bad', [
    ('max_eph_m', math.nan), ('max_eph_m', -1.0), ('max_age_s', 0.0), ('max_jump_m', math.inf),
    ('max_yaw_resid_rad', None), ('stable_samples', 0), ('stable_samples', 2.5), ('stable_samples', True),
])
def test_invalid_limits_fail_closed(key, bad):
    a = mk(limits=dict(LIM, **{key: bad}))
    feed(a, good(), n=10)
    assert a.state == 'UNALIGNED' and a.reason == 'LIMITS_MISSING'


def test_repeated_sample_does_not_count_toward_alignment():
    """Item 2: timer ticks re-reading ONE sample must never reach stable_samples."""
    a = mk()
    s = good()
    for _ in range(20):
        a.update(s, (0.0, 0.0, 0.0))
    assert a.state == 'UNALIGNED'
    feed(a, good(), n=2)                    # 1 (the repeated one) + 2 new = 3 distinct
    assert a.state == 'ALIGNED'


def test_repeated_sample_still_checked_for_staleness():
    """Item 2: the same sample re-read later must still go stale on every tick."""
    a = mk()
    feed(a, good(), n=3)
    s = good()
    assert a.update(s, (0.0, 0.0, 0.0)) is None
    ev = a.update(dict(s, age_s=2.0), (0.0, 0.0, 0.0))
    assert ev and ev['reason'] == 'SENSOR_STALE'


def test_time_going_backwards_faults_then_requalifies():
    a = mk()
    feed(a, good(), n=3)
    ev = a.update(good(sample_us=5), (0.0, 0.0, 0.0))
    assert ev and ev['reason'] == 'SENSOR_STALE' and ev['epoch'] == 2
    for k in (6, 7):
        a.update(good(sample_us=k), (0.0, 0.0, 0.0))
    assert a.state == 'INVALIDATED'          # 6 and 7 = 2 good, the backwards one did not count
    a.update(good(sample_us=8), (0.0, 0.0, 0.0))
    assert (a.state, a.epoch) == ('ALIGNED', 3)


def test_invalidate_moves_epoch_once():
    """Item 3: a node fatal error must invalidate the epoch BEFORE reporting unavailable."""
    a = mk()
    feed(a, good(), n=3)
    ev = a.invalidate('COMPETING_TF')
    assert ev == a.status() and ev['state'] == 'INVALIDATED' and ev['epoch'] == 2 and a.map_odom is None
    assert a.invalidate('COMPETING_TF') is None and a.epoch == 2
    b = mk()
    b.invalidate('INTERNAL_ERROR')
    assert (b.state, b.epoch, b.reason) == ('UNALIGNED', 0, 'INTERNAL_ERROR')
