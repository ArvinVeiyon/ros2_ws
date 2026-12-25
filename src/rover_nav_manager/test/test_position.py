"""Pure rules of position.py, with the REAL map monitor and the REAL GPS alignment behind it."""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', 'rover_preview'))
from rover_nav_manager.localisation import LocMonitor                                          # noqa: E402
from rover_nav_manager.position import PositionArbiter, Report, gps_report, map_report, start_refusal  # noqa: E402
from rover_preview.alignment import Alignment                                                  # noqa: E402
from rover_preview.geo import LocalCartesian                                                   # noqa: E402

O = (0.0, 0.0, 0.0)


def rep(**kw):
    d = dict(source='map', reference_id='m1', problem=None, pose=(1.0, 2.0, 0.0), fix_age_s=0.5, xy_error_m=0.1,
             yaw_error_rad=0.02, at=None, token=('s', 0))
    d.update(kw)
    return Report(**d)


class Arb(PositionArbiter):
    def update(self, now, stamp, report, odom):
        if report is not None and report.at is None:
            report.at = now
        return super().update(now, stamp, report, odom)


def arb(source='map', ref='m1'):
    a = Arb()
    a.select(source, ref)
    return a


def test_valid_line_is_json_and_drivable():
    line = arb().update(0, 100.0, rep(), O)
    assert line['state'] == 'valid' and line['drive_valid'] and (line['x'], line['y']) == (1.0, 2.0)
    json.dumps(line, allow_nan=False)


@pytest.mark.parametrize('bad', [
    dict(problem='no_match'), dict(pose=None), dict(pose=(math.nan, 0, 0)), dict(fix_age_s=5.1),
    dict(fix_age_s=math.nan), dict(fix_age_s=-1), dict(xy_error_m=0.6), dict(xy_error_m=math.nan), dict(xy_error_m=None),
    dict(yaw_error_rad=0.2), dict(yaw_error_rad=math.nan), dict(reference_id='m2'), dict(source='gps')])
def test_any_doubt_is_not_drivable_and_shows_no_pose_first(bad):
    line = arb().update(0, 0, rep(**bad), O)
    assert not line['drive_valid'] and line['x'] is None and line['state'] == 'finding'
    json.dumps(line, allow_nan=False)


def test_nothing_selected_or_no_odometry():
    assert not Arb().update(0, 0, rep(), O)['drive_valid']
    assert arb().update(0, 0, rep(), None)['reason'] == 'no_odometry'


def test_silence_is_estimated_by_the_wheels_never_drivable_then_hidden():
    a = arb()
    e0 = a.update(0, 0, rep(), O)['epoch']
    line = a.update(8, 0, rep(problem='match_too_old'), (1.0, 0.0, 0.0))
    assert line['state'] == 'estimated' and line['x'] == 2.0 and line['fix_age_s'] == 8.5
    assert not line['drive_valid'] and line['epoch'] != e0
    line = a.update(21, 0, rep(problem='match_too_old'), (1.0, 0.0, 0.0))
    assert line['state'] == 'invalid' and line['x'] is None
    assert a.update(22, 0, rep(problem='match_too_old'), O)['x'] is None                       # never comes back by itself


def test_estimate_ends_by_distance_too():
    a = arb()
    a.update(0, 0, rep(), O)
    assert a.update(2, 0, rep(problem='rtabmap_silent'), (3.1, 0, 0))['state'] == 'invalid'


@pytest.mark.parametrize('why', ['position_jump', 'tf_mismatch', 'rtabmap_restarted', 'two_localisers', 'anything_new'])
def test_contradiction_hides_the_pose_at_once(why):
    a = arb()
    e0 = a.update(0, 0, rep(), O)['epoch']
    line = a.update(0.1, 0, rep(problem=why), O)
    assert line['state'] == 'invalid' and line['x'] is None and line['epoch'] != e0


def test_map_change_needs_a_new_fix_and_a_new_epoch():
    a = arb()
    e0 = a.update(0, 0, rep(), O)['epoch']
    a.select('map', 'm2')
    line = a.update(0.1, 0, rep(), O)                                                           # still the old map's report
    assert line['state'] == 'finding' and line['x'] is None and line['epoch'] != e0
    a.select('gps', 'site')
    assert a.update(0.2, 0, rep(reference_id='site'), O)['reason'] == 'wrong_reference'         # map is no stand-in for GPS


def test_epoch_steady_while_valid():
    a = arb()
    assert len({a.update(t, 0, rep(), O)['epoch'] for t in range(5)}) == 1


def test_map_confirming_again_shows_an_estimate_after_silence_but_not_after_a_jump():
    for jump in (False, True):
        m, a = LocMonitor(), arb()

        def feed(t, x, match=True):
            m.on_info(t, t, 1)
            if match:
                m.on_match(t, t, (x, 0.0, 0.0), O)
            # the node hands the monitor's own verdict in as well (Codex 12-25)
            return a.update(t, t, map_report('m1', m, t, (x, 0.0, 0.0), O, 0.1, 0.05, m.problem(t, (x, 0.0, 0.0), O)), O)
        for t in range(3):
            feed(t, 1.0)
        if jump:
            assert feed(3, 4.0)['state'] == 'invalid' and feed(4, 4.0)['x'] is None
            assert feed(5, 4.0)['state'] == 'valid'
        else:
            assert [feed(t, 1.0, False)['state'] for t in range(3, 9)] == ['valid'] * 5 + ['estimated']
            assert feed(9, 1.0)['reason'] == 'confirming' and a.state == 'estimated'
            feed(10, 1.0)
            assert feed(11, 1.0)['drive_valid']


def test_real_map_monitor():
    m, a = LocMonitor(), arb()
    states = []
    for t in range(4):
        m.on_info(t, t, 1)
        m.on_match(t, t, (1.0, 0.0, 0.0), O)
        states.append(a.update(t, t, map_report('m1', m, t, (1.0, 0.0, 0.0), O, 0.1, 0.05), O)['state'])
    assert states == ['finding', 'finding', 'valid', 'valid']
    m.on_info(4, 4, 1)
    m.on_match(4, 4, (3.0, 0.0, 0.0), O)                                                        # jumps 2 m
    assert a.update(4, 4, map_report('m1', m, 4, (3.0, 0.0, 0.0), O, 0.1, 0.05), O)['state'] == 'invalid'


LIM = dict(max_eph_m=0.5, max_heading_err_rad=0.1, max_age_s=0.5, max_jump_m=0.5, max_yaw_resid_rad=0.2, stable_samples=3)


def test_replayed_report_expires():
    a, r = arb(), rep(at=0.0)
    assert a.update(0, 0, r, O)['drive_valid']
    assert not a.update(1.1, 0, r, O)['drive_valid'] and not arb().update(0, 0, rep(at=5.0), O)['drive_valid']


def test_time_on_the_way_counts_as_age():
    assert arb().update(4.9, 0, rep(at=4.5, fix_age_s=4.5), O)['fix_age_s'] == 4.9
    assert not arb().update(5.4, 0, rep(at=4.9, fix_age_s=4.9), O)['drive_valid']


def test_older_report_never_overrules_a_newer_jump():
    a = arb()
    a.update(0, 0, rep(), O)
    a.update(0.5, 0, rep(problem='position_jump'), O)
    line = a.update(0.6, 0, rep(at=0.4), O)
    assert not line['drive_valid'] and line['x'] is None
    assert not a.update(0.6, 0, rep(at=0.5), O)['drive_valid']                                  # same time: no better
    assert a.update(0.7, 0, rep(), O)['drive_valid']


def test_one_report_counts_once():
    a, good = arb(), rep(at=0.0)
    assert a.update(0, 0, good, O)['drive_valid']
    assert not a.update(0.1, 0, rep(at=0.0, problem='position_jump'), O)['drive_valid']
    assert not a.update(0.2, 0, good, O)['drive_valid']


def test_loss_between_two_calls_changes_the_epoch():
    a = arb()
    e0 = a.update(0, 0, rep(), O)['epoch']
    line = a.update(0.1, 0, rep(token=('s', 1)), O)
    assert line['drive_valid'] and line['epoch'] != e0
    assert a.update(0.2, 0, rep(token=('s', 3), problem='match_too_old'), O)['state'] == 'invalid'
    a.update(0.3, 0, rep(), O)
    assert a.update(0.4, 0, rep(token=('other', 0), problem='rtabmap_silent'), O)['state'] == 'invalid'


def gps(k, **kw):
    s = dict(sample_us=k * 100000, timestamp_ok=True, age_s=0.05, lat_lon_valid=True, xy_valid=True, dead_reckoning=False,
             eph=0.3, lat=10.0, lon=76.0, heading=math.pi / 2, heading_valid=True, heading_err=0.05, xy_reset=0,
             heading_reset=0, lat_lon_reset=0, quat_reset=0, ref_timestamp=1)
    s.update(kw)
    return s


def outdoors(heading_source='fixture'):
    al = Alignment(LocalCartesian(10.0, 76.0, 0.0, origin_id='site'), LIM, heading_source)
    a = arb('gps', al.origin.origin_id)

    def feed(k, odom=O, **kw):
        s = gps(k, **kw)
        al.update(s, odom)
        return a.update(k * 0.1, k, gps_report(al, s, odom, k * 0.1), odom)
    return feed


def test_real_gps_alignment_drives_only_when_aligned():
    feed = outdoors()
    assert [feed(k)['state'] for k in range(1, 5)] == ['finding', 'finding', 'valid', 'valid']
    line = feed(5)
    assert line['frame_id'] == 'site_enu' and abs(line['yaw']) < 1e-6


@pytest.mark.parametrize('fault,state', [
    (dict(eph=3.0), 'estimated'), (dict(dead_reckoning=True), 'estimated'), (dict(age_s=2.0), 'invalid'),
    (dict(sample_us=1), 'invalid'),
    (dict(heading_valid=False), 'estimated'), (dict(lat_lon_reset=1), 'invalid'), (dict(lat=10.0001), 'invalid')])
def test_gps_faults_take_the_right_to_drive_at_once_and_it_must_requalify(fault, state):
    feed = outdoors()
    for k in range(1, 5):
        feed(k)
    line = feed(5, **fault)
    assert line['state'] == state and not line['drive_valid']
    keep = {k: v for k, v in fault.items() if k == 'lat_lon_reset'}
    assert not feed(6, **keep)['drive_valid'] and not feed(7, **keep)['drive_valid']
    assert feed(8, **keep)['drive_valid']


def test_untrusted_fc_heading_never_drives():
    feed = outdoors('none')
    assert not any(feed(k)['drive_valid'] for k in range(1, 30))


def test_start_is_for_the_position_the_operator_saw():
    a = arb()
    line = a.update(0, 0, rep(), O)
    e, s = line['epoch'], line['reference_id']
    assert start_refusal(line, e, s) is None
    assert start_refusal(line)[0] == start_refusal(line, e)[0] == start_refusal(line, None, s)[0] == 'guard_missing'
    assert start_refusal(line, e + 1, s) == ('position_changed', {'epoch': e, 'sha256': s})
    assert start_refusal(line, e, 'other')[0] == 'map_changed' and start_refusal(line, e, '')[0] == 'map_changed'
    lost = a.update(0.1, 0, rep(problem='position_jump'), O)
    assert start_refusal(lost, e, s)[0] == 'position_changed'
    assert start_refusal(None, e, s)[0] == 'map_changed' and start_refusal(None, e)[0] == 'guard_missing'
