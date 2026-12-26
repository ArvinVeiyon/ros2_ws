#!/usr/bin/env python3
"""How the rover behaved in one drive, measured alike for the simulator and for Terra. Reads files only.
  behaviour.py FILE ...        *.ulg = PX4's log (simulator: true speed; Terra: the four wheels from esc_status), *.json = tools/speed_command_test.py
Drive: start_s (command -> 0.05 m/s), mean / peak / spread from the first command on.
Stop:  begins with the FIRST of: zero command, kill, AutoNav left, disarmed (stop_by). rest_s = until every wheel stays below 0.03 m/s for 3 s,
       way_m = all metres driven after it (backwards counts too), furthest_m = furthest from the stop point.
verdict: PASS / FAIL against 1.0 s and 0.30 m, or NOT MEASURED with the reason. Missing data is never a good stop (Codex 12-26).
⚠️ On Terra these are WHEELS: a sliding rover does not show. Hold it against the lidar. Whether the stop began when the operator pressed is not in here either."""
import json, os, sys
import numpy as np
MS_PER_RPM = 0.0028        # wheel rpm as PX4 logs it -> m/s, from Terra's drive of 12-20
REST, STILL_S, GAP_S, MAX_S, MAX_M = 0.03, 3.0, 0.2, 1.0, 0.30


def first(t, flag):
    i = np.flatnonzero(flag)
    return float(t[i[0]]) if len(i) else None


def ulg(p):
    from pyulog import ULog
    D = {d.name: d.data for d in ULog(p).data_list if d.multi_id == 0}
    s, st = D['rover_speed_setpoint'], D['vehicle_status']; T = st['timestamp'] / 1e6
    if 'vehicle_local_position_groundtruth' in D:
        g = D['vehicle_local_position_groundtruth']; t, src = g['timestamp'] / 1e6, 'simulator, true speed'
        W = (g['vx'] * np.cos(g['heading']) + g['vy'] * np.sin(g['heading']))[:, None]
    else:
        e = D['esc_status']; t, src = e['timestamp'] / 1e6, 'Terra, four wheels'
        W = np.stack([e[f'esc[{i}].esc_rpm'] * MS_PER_RPM for i in range(4)], 1).astype(float)
        for i in range(4):                                 # a silent ESC keeps its last value: that is no measurement
            W[e['timestamp'] - e[f'esc[{i}].timestamp'] > GAP_S * 1e6, i] = np.nan
    a, nav = st['arming_state'] == 2, st['nav_state'] == 23; ts, i = s['timestamp'] / 1e6, np.clip(np.searchsorted(T, s['timestamp'] / 1e6) - 1, 0, None)
    sp = np.where(a[i] & nav[i], np.nan_to_num(s['speed_body_x']), 0.0)
    on = first(ts, np.abs(sp) > 0.01); ev = {}
    if on is not None:
        ev = {'disarmed': first(T, (T > on) & ~a), 'autonav_left': first(T, (T > on) & ~nav)}
        k = D.get('actuator_armed', {})
        for n in ('kill', 'manual_lockdown', 'lockdown'):
            if n in k: ev['kill'] = first(k['timestamp'] / 1e6, (k['timestamp'] / 1e6 > on) & (k[n] > 0)); break
    return src, t, W, ts, sp, ev


def js(p):
    S = json.load(open(p))['samples']; t = np.array([x['t'] for x in S])
    return 'Terra, wheel odometry', t, np.array([[x['odom_v']] for x in S], float), t, np.array([x['sp'] or 0.0 for x in S], float), {}


def measure(src, t, W, ts, sp, ev):
    r = dict(source=src); on = np.flatnonzero(np.abs(sp) > 0.01); v = np.nanmean(W, 1) if W.size else np.array([])
    if not len(on): return {**r, 'commanded': 0.0, 'peak': round(float(np.nanmax(np.abs(W))), 3), 'verdict': 'no drive'}
    t0 = ts[on[0]]; z = np.flatnonzero((ts > t0) & (np.abs(sp) <= 0.01)); ev = {**ev, 'zero_command': float(ts[z[0]]) if len(z) else None}      # the FIRST zero; a command after it is told below
    ev = {k: x for k, x in ev.items() if x is not None and x > t0}
    by = min(ev, key=ev.get) if ev else None; t1 = ev[by] if by else float(t[-1])
    go = first(t, (t >= t0) & (np.abs(v) > 0.05)); run = v[(t >= t0) & (t <= t1)]
    if not len(run): return {**r, 'verdict': 'NOT MEASURED: no speed during the drive'}
    r.update(commanded=round(float(np.median(sp[on])), 2), start_s=None if go is None else round(go - t0, 2), drive_s=round(float(t1 - t0), 1), mean=round(float(np.nanmean(run)), 3),
             peak=round(float(np.nanmax(run)), 3), spread=round(float(np.nanstd(run)), 3), standing_pct=round(100 * float(np.nanmean(run < 0.02))), stop_by=by)
    if by is None: return {**r, 'verdict': 'NOT MEASURED: no stop in this file'}
    if 'disarmed' in ev: r['disarm_s'] = round(ev['disarmed'] - t1, 2)
    m = t >= t1; ta, wa = t[m], W[m]; before = t[t < t1]
    if len(ta) < 5: return {**r, 'verdict': 'NOT MEASURED: the recording ends with the stop'}
    if not len(before) or ta[0] - before[-1] > GAP_S: return {**r, 'verdict': 'NOT MEASURED: gap at the stop'}
    r['speed_at_stop'] = round(float(np.nanmean(v[t < t1][-5:])), 3)
    if not r['speed_at_stop'] > 0.05: return {**r, 'verdict': 'NOT MEASURED: it was not driving when it was stopped'}
    if np.any(np.abs(sp[ts > t1]) > 0.01) and by == 'zero_command': return {**r, 'verdict': 'NOT MEASURED: the command came back after the stop'}
    fast = ~(np.nanmax(np.abs(np.where(np.isfinite(wa), wa, 9.0)), 1) <= REST); start = ta[0]; rest = None      # a missing wheel counts as turning
    for i in range(len(ta)):
        if fast[i] or (i and ta[i] - ta[i - 1] > GAP_S): start = None
        elif start is None or i == 0: start = ta[i]
        if start is not None and ta[i] - start >= STILL_S: rest = start; break
    end = rest if rest is not None else ta[-1]; q = (ta <= end + STILL_S); tq = np.r_[t1, ta[q]]; d = np.diff(tq)
    top = np.nanmax(np.abs(wa[q]), 1) * np.sign(np.nan_to_num(v[m][q])); x = top * d               # the fastest wheel, from the stop itself on
    hole = bool(np.any(d > GAP_S)) or not np.isfinite(wa[q]).all()                               # every wheel, all the way to the end of the rest
    r.update(way_m=round(float(np.nansum(np.abs(x))), 3), furthest_m=round(float(np.nanmax(np.abs(np.cumsum(x)))), 3) if len(x) else 0.0)
    if rest is None: return {**r, 'verdict': f'NOT MEASURED: no {STILL_S:.0f} s of complete rest in the {ta[-1] - t1:.1f} s after the stop'}
    r['rest_s'] = round(float(rest - t1), 2)
    if hole: return {**r, 'verdict': 'NOT MEASURED: a gap or a silent wheel between the stop and the end of the rest'}
    return {**r, 'verdict': 'PASS' if rest - t1 <= MAX_S and float(np.nansum(np.abs(x))) <= MAX_M else 'FAIL'}


if __name__ == '__main__':
    for p in sys.argv[1:]:
        try: r = measure(*(js if p.endswith('.json') else ulg)(p))
        except (KeyError, ValueError, OSError) as e: r = {'verdict': f'NOT MEASURED: {type(e).__name__} {e}'}
        print(os.path.basename(p), '  '.join(f'{k}={x}' for k, x in r.items()))
