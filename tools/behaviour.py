#!/usr/bin/env python3
"""How the rover behaved in one drive, with the same measures for the simulator and for Terra. Reads files only.
  behaviour.py FILE ...        *.ulg = PX4's log (simulator: true speed; Terra: wheel speed from the ESCs), *.json = tools/speed_command_test.py
Per file: start delay (command -> 0.05 m/s), mean / peak / spread while commanded, then after the last command: time to rest and way."""
import json, os, sys
import numpy as np
MS_PER_RPM = 0.0028        # wheel rpm as PX4 logs it -> m/s, from Terra's drive of 12-20


def ulg(p):
    from pyulog import ULog
    D = {d.name: d.data for d in ULog(p).data_list if d.multi_id == 0}
    s, st = D['rover_speed_setpoint'], D['vehicle_status']
    if 'vehicle_local_position_groundtruth' in D:
        g = D['vehicle_local_position_groundtruth']; t, v, src = g['timestamp'] / 1e6, g['vx'] * np.cos(g['heading']) + g['vy'] * np.sin(g['heading']), 'simulator, true speed'
    else:
        e = D['esc_status']; t, src = e['timestamp'] / 1e6, 'Terra, wheel speed'
        v = np.mean([e[f'esc[{i}].esc_rpm'] for i in range(4)], axis=0) * MS_PER_RPM
    a = st['arming_state'] == 2; nav = st['nav_state'] == 23; T = st['timestamp'] / 1e6
    i = np.clip(np.searchsorted(T, s['timestamp'] / 1e6) - 1, 0, None)
    sp = np.where(a[i] & nav[i], np.nan_to_num(s['speed_body_x']), 0.0)
    end = T[np.flatnonzero(a)[-1] + 1] if a.any() and np.flatnonzero(a)[-1] + 1 < len(T) else None
    left = T[np.flatnonzero(a & nav)[-1] + 1] if (a & nav).any() and np.flatnonzero(a & nav)[-1] + 1 < len(T) else None
    k = D.get('actuator_armed', {}); names = [n for n in ('kill', 'manual_lockdown', 'lockdown') if n in k]      # a kill cuts the motors, PX4 stays in AutoNav
    for n in names:
        h = np.flatnonzero(k[n])
        if len(h) and left is None: left = k['timestamp'][h[0]] / 1e6
    return src, t, v, s['timestamp'] / 1e6, sp, end, left


def js(p):
    S = json.load(open(p))['samples']; t = np.array([x['t'] for x in S])
    return 'Terra, wheel odometry', t, np.array([x['odom_v'] for x in S]), t, np.nan_to_num(np.array([x['sp'] if x['sp'] is not None else 0 for x in S], float)), None, None


def one(p):
    src, t, v, ts, sp, dis, left = (js if p.endswith('.json') else ulg)(p)
    on = np.flatnonzero(np.abs(sp) > 0.01); r = dict(file=os.path.basename(p), source=src)
    if not len(on): return {**r, 'commanded': 0.0, 'peak': round(float(np.abs(v).max()), 3)}
    t0, t1 = ts[on[0]], ts[on[-1]]
    if left is not None: t1 = min(t1, left)            # taken away by a mode change, a kill or a disarm
    go = t[(t >= t0) & (np.abs(v) > 0.05)]; run = v[(t >= t0 + 1) & (t <= t1)]; aft = (t >= t1); ta, va = t[aft], v[aft]
    r.update(commanded=round(float(np.median(sp[on])), 2), start_s=round(float(go[0] - t0), 2) if len(go) else None, drive_s=round(float(t1 - t0), 1),
             mean=round(float(run.mean()), 3), peak=round(float(run.max()), 3), spread=round(float(run.std()), 3), standing_pct=round(100 * float((run < 0.02).mean())))
    mv = np.flatnonzero(np.abs(va) > 0.03)
    r.update(speed_at_stop=round(float(v[t <= t1][-5:].mean()), 3), rest_s=round(float(ta[mv[-1]] - t1), 2) if len(mv) else 0.0,
             way_m=round(float(np.sum(va[:-1] * np.diff(ta))), 3), recorded_after_s=round(float(ta[-1] - t1), 1) if len(ta) else 0, disarm_s=None if dis is None else round(float(dis - t1), 2))
    return r


if __name__ == '__main__':
    R = [one(p) for p in sys.argv[1:]]; K = list(dict.fromkeys(k for r in R for k in r))
    for r in R: print('  '.join(f'{k}={r[k]}' for k in K if k in r))
