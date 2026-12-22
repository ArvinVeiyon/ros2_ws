"""PREVIEW_ONLY service logic with fake ports -- no ROS.  pytest -q

Includes the per-Nav2-error-code table (moved here from the step 1 fixture: it tests the
service's mapping, which did not exist then)."""

import json
import math

import pytest

from rover_preview import core, geo, polygons, wire
from rover_preview.service import PreviewService

ORIGIN = geo.LocalCartesian(12.90045, 80.2012, -80.0, 'site1')
NOW = 1_800_000_000.0


def ll(x, y):
    lat, lon, _ = ORIGIN.reverse(x, y, 0.0)
    return {'lat': lat, 'lon': lon}


def grid(unknown_beyond_x=None, lethal=()):
    w = h = 240
    data = [0] * (w * h)
    for j in range(h):
        for i in range(w):
            cx, cy = -12 + (i + .5) * .1, -12 + (j + .5) * .1
            if unknown_beyond_x is not None and cx > unknown_beyond_x:
                data[j * w + i] = -1
            for x0, y0, x1, y1 in lethal:
                if x0 <= cx <= x1 and y0 <= cy <= y1:
                    data[j * w + i] = 100
    return core.Grid(w, h, 0.1, -12.0, -12.0, data)


def line_path(start, goal, n=40):
    yaw = math.atan2(goal[1] - start[1], goal[0] - start[0])
    return [(start[0] + (goal[0] - start[0]) * k / n, start[1] + (goal[1] - start[1]) * k / n, yaw)
            for k in range(n + 1)]


class Ports:
    def __init__(self, g=None, codes=None, path=None):
        self.g = g or grid()
        self.codes = codes or {}            # planner_id -> code
        self.path = path                    # override path
        self.calls = []
        self.align = {'state': 'ALIGNED', 'reason': 'OK', 'epoch': 3, 'session_id': 's1',
                      'origin_id': 'site1', 'eph': 0.4, 'stamp': NOW}
        self.align_after_plan = None
        self.pose = (0.0, 0.0, 0.0)
        self.mask = None

    def alignment(self):
        if self.calls and self.align_after_plan:
            return self.align_after_plan
        return self.align

    def base_map(self):
        return self.pose

    def set_mask(self, b, e, key):
        self.mask, self.mask_key = (b, e), key
        return 'gen-' + str(key[0])

    def snapshot(self, gen):
        return self.g if gen == 'gen-' + str(self.mask_key[0]) else None

    def plan(self, pid, start, goal):
        self.calls.append(pid)
        code = self.codes.get(pid, 0)
        if code != 0:
            return None, code
        return (self.path or line_path(start, goal)), 0

    def now_utc(self):
        return NOW


BOUNDARY = [ll(-10, -10), ll(10, -10), ll(10, 10), ll(-10, 10)]


def req(goal=(5.0, 0.0), boundary=None, exclusions=(), rid='p1', **over):
    r = {'version': 1, 'operation': 'PREVIEW_ONLY', 'request_id': rid,
         'timestamp_utc': wire.utc_iso(NOW), 'frame': 'WGS84', 'goal': ll(*goal),
         'boundary': boundary or BOUNDARY, 'exclusions': [list(e) for e in exclusions]}
    r.update(over)
    return json.dumps(r)


def run(ports, line, svc=None):
    svc = svc or PreviewService(ORIGIN, ports)
    return [json.loads(e) for e in svc.run(line)]


def last(evs):
    return evs[-1]['status'], evs[-1]['reason']


# ------------------------------------------------------------------ wire / preflight
@pytest.mark.parametrize('line,reason', [
    ('not json', 'INVALID_REQUEST'),
    ('{"version":1,"version":1}', 'INVALID_REQUEST'),
    (req(extra=1), 'INVALID_REQUEST'),
    (req(version=2), 'UNSUPPORTED_VERSION'),
    (req(operation='GOTO'), 'INVALID_REQUEST'),
    (req(frame='UTM'), 'INVALID_REQUEST'),
    (req(timestamp_utc=wire.utc_iso(NOW - 120)), 'STALE_REQUEST'),
    (req().replace('"lat":', '"lat":NaN,"x":', 1), 'INVALID_REQUEST'),
    (req(boundary=[ll(0, 0)] * 600), 'INVALID_REQUEST'),
    ('{' + ' ' * 70000 + '}', 'INVALID_REQUEST'),
])
def test_rejected_before_ack(line, reason):
    p = Ports()
    evs = run(p, line)
    assert len(evs) == 1 and last(evs) == ('REJECTED', reason), evs[-1]
    assert p.calls == []


def test_duplicate_id():
    p = Ports()
    svc = PreviewService(ORIGIN, p)
    run(p, req(), svc)
    assert last(run(p, req(), svc)) == ('REJECTED', 'DUPLICATE_ID')


@pytest.mark.parametrize('align,reason', [
    ({'state': 'UNALIGNED', 'reason': 'HEADING_UNTRUSTED'}, 'HEADING_UNTRUSTED'),
    ({'state': 'INVALIDATED', 'reason': 'GPS_DEGRADED'}, 'GPS_DEGRADED'),
    ({'state': 'UNALIGNED', 'reason': 'LIMITS_MISSING'}, 'POSE_INVALID'),
    ({'stamp': NOW - 5}, 'POSE_INVALID'),                 # stale heartbeat
    ({'stamp': NOW + 5}, 'POSE_INVALID'),                 # future heartbeat (clock step)
    ({'stamp': math.nan}, 'POSE_INVALID'),
    ({'stamp': None}, 'POSE_INVALID'),
    ({'state': 'UNALIGNED', 'reason': 'COMPETING_TF'}, 'POSE_INVALID'),
    ({'origin_id': 'other'}, 'POSE_INVALID'),
])
def test_alignment_gates(align, reason):
    p = Ports()
    p.align.update(align)
    evs = run(p, req())
    assert last(evs) == ('REJECTED', reason) and p.calls == []


def test_polygon_rules():
    bow = [ll(-10, -10), ll(10, 10), ll(10, -10), ll(-10, 10)]           # self-intersecting
    assert last(run(Ports(), req(boundary=bow))) == ('REJECTED', 'INVALID_POLYGON')
    touching = [ll(5, 9), ll(9, 9), ll(9, 10), ll(5, 10)]               # shares the boundary edge
    assert last(run(Ports(), req(exclusions=[touching]))) == ('REJECTED', 'INVALID_POLYGON')
    e1 = [ll(5, 5), ll(7, 5), ll(7, 7), ll(5, 7)]
    e2 = [ll(6, 6), ll(8, 6), ll(8, 8), ll(6, 8)]
    assert last(run(Ports(), req(exclusions=[e1, e2], rid='x'))) == ('REJECTED', 'INVALID_POLYGON')
    assert last(run(Ports(), req(goal=(11, 0)))) == ('REJECTED', 'OUTSIDE_BOUNDARY')
    ex = [ll(4, -1), ll(6, -1), ll(6, 1), ll(4, 1)]
    assert last(run(Ports(), req(exclusions=[ex]))) == ('REJECTED', 'EXCLUSION')
    for d, rid in ((0.001, 'a'), (0.25, 'b')):          # within PIN_TOLERANCE 0.30 m
        p = Ports()
        p.pose = (d, 0.0, 0.0)
        assert last(run(p, req(goal=(0.0, 0.0), rid=rid))) == ('REJECTED', 'ALREADY_AT_GOAL')
        assert p.calls == []
    p = Ports()                                          # just outside: planned
    p.pose = (-0.35, 0.0, 0.0)
    assert run(p, req(goal=(0.0, 0.0), rid='c'))[0]['status'] == 'ACK'


def test_goal_occupied_precheck_zero_calls():
    p = Ports(grid(lethal=[(4.5, -0.5, 5.5, 0.5)]))
    evs = run(p, req())
    assert last(evs) == ('REJECTED', 'GOAL_OCCUPIED')
    assert evs[-1]['nav2_code'] == 206 and evs[-1]['source'] == 'PRECHECK' and p.calls == []


def test_start_occupied_precheck():
    p = Ports(grid(lethal=[(-0.2, -0.2, 0.2, 0.2)]))
    evs = run(p, req())
    assert last(evs) == ('REJECTED', 'START_OCCUPIED') and evs[-1]['nav2_code'] == 205 and p.calls == []


def test_goal_outside_window_partial_pin_only():
    # the goal footprint leaves the 24 m window (+-12 m) beyond ~11.6 m -> 11.8
    evs = run(Ports(), req(goal=(11.8, 0.0), rid='w', boundary=[ll(-20, -20), ll(20, -20), ll(20, 20), ll(-20, 20)]))
    assert [e['status'] for e in evs] == ['ACK', 'PLANNING', 'PARTIAL']
    assert evs[-1]['reason'] == 'GOAL_OUTSIDE_MAP' and evs[-1]['route']['verified'] == []
    assert len(evs[-1]['route']['provisional']) == 1


# ------------------------------------------------------------------ planning results
def test_observed_strict_route_is_partial_terrain_unassessed():
    p = Ports()
    evs = run(p, req())
    assert [e['status'] for e in evs] == ['ACK', 'PLANNING', 'PARTIAL']
    e = evs[-1]
    assert e['reason'] == 'TERRAIN_UNASSESSED' and p.calls == ['PreviewStrict']
    assert e['coverage'] == {'lidar': 'LIDAR_OBSERVED', 'terrain': 'UNASSESSED', 'oldest_age_ms': None}
    assert e['route']['verified'] == [] and len(e['route']['provisional']) == 41     # never solid
    end = e['route']['provisional'][-1]
    x, y, _ = ORIGIN.forward(end['lat'], end['lon'])
    assert math.hypot(x - 5, y) < 0.02
    assert e['epoch'] == '3' and e['ttl_ms'] == 2000 and e['snapshot_id']


def test_unknown_goal_goes_permissive_only():
    p = Ports(grid(unknown_beyond_x=4.0))
    evs = run(p, req())
    assert last(evs) == ('PARTIAL', 'UNKNOWN_COVERAGE') and p.calls == ['PreviewPermissive']
    assert evs[-1]['coverage']['lidar'] == 'MIXED'


def test_strict_208_then_permissive():
    p = Ports(codes={'PreviewStrict': 208})
    evs = run(p, req())
    assert p.calls == ['PreviewStrict', 'PreviewPermissive'] and evs[-1]['status'] == 'PARTIAL'


NAV2_TABLE = [
    (208, 208, ('BLOCKED', 'NO_VALID_PATH')),
    (200, None, ('INVALIDATED', 'UNKNOWN')),
    (201, None, ('INVALIDATED', 'INVALID_PLANNER')),
    (202, None, ('INVALIDATED', 'TF_ERROR')),
    (203, None, ('INVALIDATED', 'START_OUTSIDE_MAP')),
    (204, None, ('INVALIDATED', 'MAP_CHANGED')),
    (205, None, ('BLOCKED', 'START_OCCUPIED')),
    (206, None, ('BLOCKED', 'GOAL_OCCUPIED')),
    (207, None, ('INVALIDATED', 'TIMEOUT')),             # NEVER inferred as an obstruction
    ('ACTION_REJECTED', None, ('INVALIDATED', 'ACTION_REJECTED')),
    ('DEADLINE', None, ('INVALIDATED', 'TIMEOUT')),
    (999, None, ('INVALIDATED', 'UNMAPPED_NAV2_ERROR')),
]


@pytest.mark.parametrize('strict,permissive,expect', NAV2_TABLE)
def test_every_nav2_code(strict, permissive, expect):
    codes = {'PreviewStrict': strict}
    if permissive is not None:
        codes['PreviewPermissive'] = permissive
    p = Ports(codes=codes)
    evs = run(p, req())
    assert last(evs) == expect, (strict, evs[-1])
    assert [e['status'] for e in evs][:2] == ['ACK', 'PLANNING']
    if isinstance(strict, int):
        assert evs[-1]['nav2_code'] == strict and evs[-1]['source'] == 'NAV2'
    assert evs[-1]['route'] == {'verified': [], 'provisional': []}


def test_bad_kinematics_invalidated():
    # Dense, yaw-consistent, but turns on a 0.20 m radius (< 0.30): KINEMATIC_LIMIT.
    tight = [(0.2 * math.sin(t), 0.2 * (1 - math.cos(t)), t) for t in (k * math.pi / 40 for k in range(21))]
    tight += [(tight[-1][0], tight[-1][1] + 0.1 * k, math.pi / 2) for k in range(1, 50)]
    p = Ports(path=tight)
    assert last(run(p, req(goal=(0.2, 5.0)))) == ('INVALIDATED', 'KINEMATIC_LIMIT')


def test_zigzag_with_gap_invalid_result():
    zig = [(0, 0, 0), (0.1, 0.0, 0), (0.15, 0.08, 0), (5, 0, 0)]
    p = Ports(path=zig)
    assert last(run(p, req())) == ('INVALIDATED', 'INVALID_RESULT')


def test_path_through_exclusion_blocked_even_if_grid_is_clear():
    ex = [ll(2, -0.1), ll(3, -0.1), ll(3, 0.1), ll(2, 0.1)]   # thin strip across a straight path
    p = Ports()                                               # fake grid ignores the mask
    evs = run(p, req(exclusions=[ex]))
    assert last(evs) == ('BLOCKED', 'FOOTPRINT_CONFLICT') and 'exclusion' in evs[-1]['detail']


def test_grid_obstacle_on_route_blocked():
    p = Ports(grid(lethal=[(2.45, -0.05, 2.55, 0.05)]))
    assert last(run(p, req())) == ('BLOCKED', 'FOOTPRINT_CONFLICT')


def test_sparse_path_rejected_before_sweep():
    """A 5 m gap between two poses: no motion bound holds -- INVALID_RESULT, not swept."""
    p = Ports(path=[(0, 0, 0), (5, 0, 0)])
    assert last(run(p, req())) == ('INVALIDATED', 'INVALID_RESULT')


def test_alignment_epoch_change_during_planning():
    p = Ports()
    p.align_after_plan = dict(p.align, epoch=4, state='INVALIDATED', reason='ESTIMATOR_RESET')
    assert last(run(p, req())) == ('INVALIDATED', 'ESTIMATOR_RESET')


@pytest.mark.parametrize('after', [
    {'session_id': 's2'},          # projection node restarted: new session, SAME epoch number
    {'origin_id': 'other'},
    {'stamp': NOW - 5},            # status went stale while planning
])
def test_alignment_session_or_freshness_change_during_planning(after):
    """Codex projection review item 3/5: same epoch is not enough."""
    p = Ports()
    p.align_after_plan = dict(p.align, **after)
    assert last(run(p, req()))[0] == 'INVALIDATED'


def test_reentry_after_reset_carries_new_epoch_and_session():
    """Item 5: after an invalidation the next request is judged ONLY on the new status."""
    p = Ports()
    svc = PreviewService(ORIGIN, p)
    first = run(p, req(rid='a'), svc)
    assert first[-1]['status'] == 'PARTIAL' and first[-1]['epoch'] == '3'      # wire: epoch is a string
    p.align = dict(p.align, state='INVALIDATED', reason='ESTIMATOR_RESET', epoch=4)
    assert last(run(p, req(rid='b'), svc)) == ('REJECTED', 'POSE_INVALID')
    p.align = dict(p.align, state='ALIGNED', reason='OK', epoch=0, session_id='s2')   # node restarted
    ev = run(p, req(rid='c'), svc)[-1]
    assert ev['status'] == 'PARTIAL' and (ev['epoch'], ev['session_id']) == ('0', 's2')


def test_envelope_identical_and_seq_increasing():
    for line in (req(), 'garbage', req(rid='z', goal=(11.8, 0))):
        evs = run(Ports(), line)
        keys = {tuple(sorted(e)) for e in evs}
        assert len(keys) == 1
        assert [e['seq'] for e in evs] == list(range(1, len(evs) + 1))
        for e in evs:
            assert e['version'] == 1 and e['heading_policy'] == 'START_TO_PIN'
            assert e['epoch'] is None or isinstance(e['epoch'], str)


def test_polygons_unit():
    sq = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert polygons.simple_ring_problem(sq) is None
    assert polygons.point_in_ring((0.5, 0.5), sq) and not polygons.point_in_ring((1, 0.5), sq)
    assert polygons.ring_inside([(0.2, 0.2), (0.8, 0.2), (0.8, 0.8)], sq)
    assert not polygons.ring_inside([(0, 0.2), (0.8, 0.2), (0.8, 0.8)], sq)     # touches
    assert polygons.rings_intersect(sq, [(1, 1), (2, 1), (2, 2)])                # corner touch


def test_mask_bound_to_request_epoch_and_session():
    """Planner review item 2: the mask generation carries request + epoch + session, and the
    snapshot is only taken for THAT generation; the snapshot_id names both."""
    p = Ports()
    ev = run(p, req(rid='m1'))[-1]
    assert p.mask_key == ('m1', 3, 's1')
    cells, gen = ev['snapshot_id'].split('-', 1)
    assert cells == p.g.snapshot_id and gen == 'gen-m1'[:8]


def test_no_snapshot_for_the_generation_rejects():
    p = Ports()
    p.snapshot = lambda gen: None
    assert last(run(p, req())) == ('REJECTED', 'PLANNER_UNAVAILABLE')
