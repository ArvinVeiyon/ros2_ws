import numpy as np
from behaviour import measure


def run(stop=5.0, rest=0.4, after=5.0, wheels=4, ev=None, edit=None, v=0.15, dt=0.02):
    t = np.arange(0, stop + after, dt); W = np.repeat(np.where(t < stop, v, np.clip(v * (1 - (t - stop) / rest), 0, None))[:, None], wheels, 1)
    if edit: t, W = edit(t, W)
    ts = np.arange(0, stop + after, 0.1); return measure('x', t, W, ts, np.where(ts < stop - 1e-6, 0.15, 0.0), ev or {})


def test_good_stop():
    r = run(); assert r['verdict'] == 'PASS' and 0.25 < r['rest_s'] < 0.4 and r['way_m'] < 0.04 and r['stop_by'] == 'zero_command'


def test_too_long():
    assert run(rest=2.0)['verdict'] == 'FAIL'


def test_a_later_disarm_does_not_hide_the_kill():
    r = run(ev={'kill': 4.0, 'disarmed': 6.0}); assert r['stop_by'] == 'kill' and r['rest_s'] > 1.2 and r['verdict'] == 'FAIL' and r['disarm_s'] == 2.0


def test_missing_data_is_never_good():
    assert 'NOT MEASURED' in run(after=0.05)['verdict'] and 'NOT MEASURED' in run(after=2.0)['verdict']
    assert 'gap at the stop' in run(edit=lambda t, W: (t[(t < 4.5) | (t > 5.5)], W[(t < 4.5) | (t > 5.5)]))['verdict']

    def hole(t, W): k = (t < 5.6) | (t > 9.0); return t[k], W[k]
    assert 'NOT MEASURED' in run(edit=hole)['verdict']


def test_one_silent_or_turning_wheel_is_no_rest():
    def nan(t, W): W = W.copy(); W[t > 5.0, 2] = np.nan; return t, W
    def turns(t, W): W = W.copy(); W[t > 5.0, 1] = 0.1; return t, W
    assert 'NOT MEASURED' in run(edit=nan)['verdict'] and 'NOT MEASURED' in run(edit=turns)['verdict']


def test_backwards_counts_as_way():
    def back(t, W): W = W.copy(); W[(t > 5.4) & (t < 7.4)] = -0.2; return t, W
    r = run(edit=back, after=8.0); assert r['way_m'] > 0.35 and r['verdict'] == 'FAIL' and r['rest_s'] > 2


def test_moves_again_later():
    def again(t, W): W = W.copy(); W[(t > 7.0) & (t < 7.2)] = 0.1; return t, W
    assert run(edit=again, after=8.0)['rest_s'] > 2


def test_standing_before_the_stop():
    assert 'not driving' in run(v=0.0)['verdict']
