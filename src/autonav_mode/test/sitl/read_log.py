#!/usr/bin/env python3
"""One simulator run from PX4's own log, as JSON. Times in s since arming."""
import json, sys
import numpy as np
from pyulog import ULog
u = ULog(sys.argv[1]); D = {d.name: d.data for d in u.data_list if d.multi_id == 0}
t = lambda n: D[n]['timestamp'] / 1e6 if n in D else np.array([])
vs = D['vehicle_status']; T = t('vehicle_status'); arm = vs['arming_state'] == 2
if not arm.any(): sys.exit('never armed')
t0 = T[arm][0]; off = (T > t0) & ~arm; td = T[off][0] if off.any() else None
rel = lambda x: None if x is None else round(float(x - t0), 2)
modes = []
for ti, n in zip(T, vs['nav_state']):
    if ti >= t0 and (not modes or modes[-1][1] != n): modes.append((rel(ti), int(n)))
g = D['vehicle_local_position_groundtruth']; G = t('vehicle_local_position_groundtruth'); v = np.hypot(g['vx'], g['vy'])
m = D['actuator_motors']; M = t('actuator_motors'); thr = np.nan_to_num(m['control[0]'])
S = t('rover_speed_setpoint'); cmd = D['rover_speed_setpoint']['speed_body_x'] if len(S) else np.array([])
H = t('offboard_control_mode')
nz = S[(S > t0) & (S < (td or 1e18)) & (np.abs(cmd) > 0.01)]; ref = nz[-1] if len(nz) else t0
hb = H[H <= (td or 1e18)]; hb = hb[-1] if len(hb) else None
span = lambda a, b: float(np.sum(v[(G >= a) & (G <= b)][:-1] * np.diff(G[(G >= a) & (G <= b)])))
stop = G[(G > ref) & (v < 0.03)]
# PX4 writes the zero once at the disarm and then stops sending: the LAST sample must be that zero, not merely 'no sample'.
motor0 = None
if td is not None and M[-1] >= td - 0.05: motor0 = round(float(max(abs(thr[-1]), abs(np.nan_to_num(m['control[1]'])[-1]))), 3)
print(json.dumps(dict(
    modes=modes, last_drive_cmd=rel(ref), last_beat=rel(hb), disarm=rel(td), beat_to_disarm=None if td is None or hb is None else round(float(td - hb), 2),
    arms=int(np.sum(np.diff(arm.astype(int)) == 1) + arm[0]), speed_before=round(float(v[(G > ref - 1.5) & (G <= ref)].max()), 2),
    speed_max_after=round(float(v[G >= ref].max()), 2), way_after_cmd=round(span(ref, G[-1]), 2), stood_still=rel(stop[0]) if len(stop) else None,
    speed_end=round(float(v[-1]), 2), motor_end=round(float(thr[-1]), 3), motor_at_disarm=motor0, log_end=rel(G[-1]))))
