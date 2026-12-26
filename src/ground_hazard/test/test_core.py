import numpy as np
import pytest
from ground_hazard.core import Config, HazardMap
from ground_hazard.fake_gemini import look


def thing(kind, x0, y0, x1, y1, a, b=None):
    return dict(kind=kind, x0=x0, y0=y0, x1=x1, y1=y1, **({'d': a} if kind == 'hole' else {'h': a} if kind == 'ramp' else {'z0': a, 'z1': b}))


def drive(things, to=0.6, start=0.0, yaw=0.0, tilt=(0, 0), seed=1, v=0.15, hz=5):
    """Straight ahead from x = start to x = to at 0.15 m/s, 5 pictures per second."""
    m, r = HazardMap(seed=seed), np.random.default_rng(seed)
    for x in np.arange(start, to + 1e-6, v / hz):
        m.update(look(things, (x, 0.0, yaw), rng=r, tilt=tilt), (x, 0.0, yaw))
    return m


def share(m, x0, y0, x1, y1, what='lethal'):
    X, Y = np.meshgrid(np.arange(x0 + .025, x1, .05), np.arange(y0 + .025, y1, .05))
    return np.mean([m.at(x, y, what) for x, y in zip(X.ravel(), Y.ravel())])


@pytest.mark.parametrize('tilt', [(0, 0), (0.03, 0), (-0.03, 0.02), (0.0, -0.03)])
def test_flat_floor_gives_no_alarm(tilt):
    for seed in range(4):
        m = drive([], tilt=tilt, seed=seed)
        assert m.lethal.sum() == 0 and m.floor_ok and m.seen.sum() > 500 and m.missing.sum() <= 3 and m.rough.sum() < 0.03 * m.seen.sum()


HAZ = {'pothole 20 cm, 5 deep': thing('hole', 1.4, -.10, 1.6, .10, .05), 'pothole 30 cm, 10 deep': thing('hole', 1.4, -.15, 1.7, .15, .10),
       'edge of stairs': thing('hole', 1.5, -2, 6, 2, .18), 'deep drop': thing('hole', 1.5, -2, 9, 2, 2.0),
       'step up 4 cm': thing('box', 1.5, -2, 4, 2, 0, .04), 'cable duct 5 cm': thing('box', 1.5, -1, 1.55, 1, 0, .05),
       'low box 6 cm': thing('box', 1.5, -.1, 1.7, .1, 0, .06), 'low box 10 cm': thing('box', 1.5, -.1, 1.7, .1, 0, .10),
       'table top': thing('box', 1.4, -.4, 2.2, .4, .70, .73), 'shelf at 0.5 m': thing('box', 1.4, -.4, 2.2, .4, .48, .52), 'chair leg': thing('box', 1.5, -.02, 1.54, .02, 0, .45)}


@pytest.mark.parametrize('name', HAZ)
def test_seen_before_the_rover_is_there(name):
    """Front edge 0.345 m, stop within 0.30 m: found when the edge is still 0.35 m away."""
    q = HAZ[name]
    m = drive([q], to=q['x0'] - .345 - .35)
    y = max(-.2, q['y0']), min(.2, q['y1'])
    first = [m.at(x, v) for x in (q['x0'] - .02, q['x0'] + .03, q['x0'] + .08) for v in np.linspace(y[0] + .01, y[1] - .01, 5)]
    assert np.sum(first) >= 3, name
    away = m.lethal.copy()                                        # nothing far from it
    r, c = np.nonzero(away)
    X, Y = m.origin[0] + (c + .5) * .05, m.origin[1] + (r + .5) * .05
    assert (X > q['x0'] - .13).all(), (name, X.min())


def test_the_whole_hole_is_marked_not_only_its_far_wall():
    m = drive([thing('hole', 1.4, -.15, 1.7, .15, .10)], to=.7)
    assert share(m, 1.4, -.15, 1.7, .15) > 0.9


@pytest.mark.parametrize('h,w', [(.04, .04), (.04, .15), (.05, .04), (.05, .08), (.06, .15)])
def test_small_things_that_would_hit_the_link_rod(h, w):
    """The rod between the wheels hangs 6 cm above the ground, everything over 5 cm hits it (operator 2026-12-26). Found 0.30 m before the front."""
    q = thing('box', 1.4, -w / 2, 1.4 + w, w / 2, 0, h)
    for seed in range(5):
        m = drive([q], start=.2, to=1.4 - .37 - .30, seed=seed)
        assert any(m.at(x, y) for x in np.linspace(1.37, 1.43 + w, 6) for y in np.linspace(-w / 2 - .02, w / 2 + .02, 5)), (h, w, seed)


def test_something_hanging_is_found_by_its_points_alone():
    p = np.array([[1.21 + a, .01 + b, .6 + c] for a in (0, .01) for b in (0, .01) for c in (0, .2)])          # only two heights in the air, no floor below
    m = HazardMap(seed=1)
    for _ in range(3): m.update(p, (0.0, 0.0, 0.0))
    assert m.at(1.22, 0.02)


def test_small_unevenness_is_no_obstacle():
    for q in (thing('box', 1.4, -1, 3, 1, 0, .015), thing('hole', 1.4, -.2, 1.8, .2, .015)):
        assert drive([q]).lethal.sum() <= 1


def test_a_gentle_ramp_is_ground_a_steep_one_is_not():
    ok = drive([thing('ramp', 1.2, -2, 3.2, 2, 2 * np.tan(np.radians(6)))])
    assert ok.lethal.sum() <= 0.03 * ok.seen.sum()
    bad = drive([thing('ramp', 1.2, -2, 2.2, 2, np.tan(np.radians(20)))])
    assert share(bad, 1.35, -.3, 1.7, .3) > 0.6


def test_it_remembers_beside_and_behind():
    q = thing('hole', 1.4, .30, 1.7, .60, .10)
    m, r = HazardMap(seed=2), np.random.default_rng(2)
    for x in np.arange(0, 2.0, .03):
        m.update(look([q], (x, 0, 0), rng=r), (x, 0.0, 0.0))
    n = share(m, 1.4, .30, 1.7, .60)
    for a in np.linspace(0, -3.0, 40):                             # turns away on the spot
        m.update(look([q], (2.0, 0, a), rng=r), (2.0, 0.0, a))
    assert n > 0.8 and share(m, 1.4, .30, 1.7, .60) == n


def test_taken_away_it_is_forgotten_when_seen_again():
    q = thing('box', 1.5, -.1, 1.7, .1, 0, .10)
    m, r = HazardMap(seed=3), np.random.default_rng(3)
    for k in range(16):
        m.update(look([q] if k < 8 else [], (.5, 0, 0), rng=r), (.5, 0.0, 0.0))
        if k == 7: assert m.lethal.any()
    assert not m.lethal.any()


def test_a_floor_that_returns_nothing_is_reported_not_blocked():
    m, r = HazardMap(seed=4), np.random.default_rng(4)
    for k in range(10):
        p = look([], (0, 0, 0), rng=r)
        p[(p[:, 0] > 1.0) & (p[:, 0] < 1.25) & (np.abs(p[:, 1]) < .15)] = np.nan
        m.update(p, (0.0, 0.0, 0.0))
    assert share(m, 1.05, -.1, 1.2, .1, 'missing') > .8 and not m.lethal.any()


def test_the_grid_moves_with_the_rover():
    q = thing('box', 1.5, -.1, 1.7, .1, 0, .10)
    m = drive([q], to=.7)
    for x in np.arange(.7, 4.0, .1):
        m.update(np.full((10, 3), np.nan), (x, 0.0, 0.0))
    assert m.at(1.53, 0.0) and m.origin[0] > -5 + 1.9
