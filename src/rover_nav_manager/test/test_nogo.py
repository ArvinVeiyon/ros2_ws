import math
from types import SimpleNamespace as NS

import pytest

from rover_nav_manager.nogo import Zones, distance, inside, overlap

SQ = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]


def zones(*polys):
    return Zones({'map': 'm', 'map_sha256': 's', 'zones': [{'id': str(i), 'polygon': p} for i, p in enumerate(polys)]})


def test_geometry():
    assert inside((1, 1), SQ) and not inside((3, 1), SQ)
    assert distance((1, 1), SQ) == 0.0 and distance((3, 1), SQ) == 1.0
    assert overlap(SQ, [(1, -1), (1.5, -1), (1.5, 3), (1, 3)])            # crosses, no corner inside either
    assert not overlap(SQ, [(3, 3), (4, 3), (4, 4)])


def test_edges_on_one_line_do_not_cross():                            # Codex 12-25: false stop 1 m from zone A
    assert not overlap(SQ, [(3, 0), (4, 0), (4, 1), (3, 1)])
    z = zones([(1.35, 3.6), (4.9, 3.6), (4.9, -0.65), (1.35, -0.65)])
    assert z.body_in((0.0, -0.875, 0.0)) is None


def test_body_not_only_centre():
    z = zones(SQ)
    assert z.body_in((2.3, 1.0, math.pi)) == '0'                          # nose in, centre 0.30 m outside
    assert z.body_in((2.3, 1.0, math.pi / 2)) is None                     # sideways it is clear
    assert z.body_in((2.4, 1.0, 0.0)) is None and z.body_in((2.3, 1.0, 0.0)) == '0'     # tail


def test_goal_needs_room_at_any_heading():
    z = zones(SQ)
    assert z.near(1, 1) and z.near(2.4, 1) and z.near(2.5, 1) is None


def test_no_zones_is_explicit():
    z = zones()
    assert z.body_in((0, 0, 0)) is None and z.near(0, 0) is None


@pytest.mark.parametrize('doc', [
    {}, {'map': 'm', 'zones': []}, {'map': 'm', 'map_sha256': 's'},
    {'map': 'm', 'map_sha256': 's', 'zones': [{'id': 1, 'polygon': [[0, 0], [1, 1]]}]},
    {'map': 'm', 'map_sha256': 's', 'zones': [{'id': 1, 'polygon': [[0, 0], [1, 1], [float('nan'), 2]]}]}])
def test_malformed_raises(doc):
    with pytest.raises(Exception):
        Zones(doc)


def test_active_in_costmap():
    z, w, h, r = zones(SQ), 60, 60, 0.1
    info = NS(resolution=r, width=w, height=h, origin=NS(position=NS(x=-2.0, y=-2.0)))
    data = [100 if 0 <= -2 + (i + .5) * r <= 2 and 0 <= -2 + (j + .5) * r <= 2 else 0 for j in range(h) for i in range(w)]
    assert z.active_in(info, data)
    data[30 * w + 30] = 99                                                # one inflated, not lethal cell
    assert not z.active_in(info, data)
    data[30 * w + 30] = -1                                                # unknown is no proof
    assert not z.active_in(info, data)
    data[30 * w + 30] = 100
    data[30 * w + 20] = 0                                                 # first cell inside the edge
    assert not z.active_in(info, data)
    assert not z.active_in(info, [0] * (w * h))
