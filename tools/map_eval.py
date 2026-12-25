#!/usr/bin/env python3
"""Score the runs of tools/map_eval.sh: one table, raw numbers, no verdict.
  tools/map_eval.py <out_dir>        (also writes <out_dir>/summary.json)

Per run (<bag>_<variant>/info.csv, info_pose.csv, info_odom.csv from rtabmap_info_count.py):
  fixes        frames where RTAB-Map ACCEPTED a loop or proximity closure (/info ids, never the log: §18)
  first fix    seconds from the first processed frame to the first fix
  longest gap  longest stretch without a fix (start and end included)
  jumps        each /localization_pose vs the previous one carried forward by wheel odometry. The ruler a
               relocalization bag has without ground truth: a wrong fix shows up as a jump. ⚠️ Odometry
               error grows with the gap and is speed-dependent (esc_telemetry) -- read big jumps after
               long gaps with that in mind.
  accuracy     --self runs only: vs the map's OPTIMISED poses (gt/*_poses.txt from rtabmap-export), each
               localization pose against the nearest-in-time node carried by odometry. Same bag that built
               the map => accuracy, NOT relocalization.
Agreement: per bag, every pair of variants compared at 1 Hz (each carried forward by odometry from its
last pose). camera-only and ICP use different sensors: close agreement is evidence both are right.
"""
import bisect
import csv
import glob
import itertools
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '../src/rover_nav_manager'))
from rover_nav_manager.localisation import LocMonitor       # noqa: E402  (pure Python, the live rules)

JUMP_BIG_M = 0.30          # report the count of jumps above this
YAW_OUTLIER_DEG = 20.0
GT_MAX_DT_S = 3.0          # nearest map node must be this close in time
ODOM_MAX_DT_S = 0.25


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def se2(x, y, a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, x], [s, c, y], [0.0, 0.0, 1.0]])


def xya(m):
    return m[0, 2], m[1, 2], math.atan2(m[1, 0], m[0, 0])


def read(path):
    try:
        return list(csv.DictReader(open(path)))
    except OSError:
        return []


class Track:
    """Sorted (stamp, x, y, yaw) rows with a nearest-in-time lookup."""
    def __init__(self, rows):
        self.r = sorted((float(r['stamp']), float(r['x']), float(r['y']), float(r['yaw'])) for r in rows)
        self.t = [r[0] for r in self.r]

    def near(self, t, max_dt):
        if not self.r:
            return None
        i = bisect.bisect_left(self.t, t)
        best = min((j for j in (i - 1, i) if 0 <= j < len(self.r)), key=lambda j: abs(self.t[j] - t))
        return self.r[best] if abs(self.t[best] - t) <= max_dt else None

    def before(self, t):
        i = bisect.bisect_right(self.t, t) - 1
        return self.r[i] if i >= 0 else None


def carry(p, odom, t):
    """Pose p (stamp,x,y,yaw) in map, carried to time t by wheel odometry. None if odom is missing."""
    a, b = odom.near(p[0], ODOM_MAX_DT_S), odom.near(t, ODOM_MAX_DT_S)
    if a is None or b is None:
        return None
    return se2(*p[1:]) @ np.linalg.inv(se2(*a[1:])) @ se2(*b[1:])


def stats(v):
    if not v:
        return None
    return {'n': len(v), 'median': round(float(np.median(v)), 3), 'p90': round(float(np.percentile(v, 90)), 3),
            'max': round(float(max(v)), 3)}


def live_rules(info, poses, odom):
    """What rover_nav_manager would have made of this run: -> (seconds to localised, [times it was lost])."""
    m, t0, got, lost = LocMonitor(), None, None, []
    for x in sorted(info, key=lambda x: float(x['stamp'])):
        t = float(x['stamp'])
        t0 = t if t0 is None else t0
        n = m.losses
        if not m.on_info(t, t, int(float(x['ref_id']))):
            continue
        if int(float(x['loop_closure_id'])) > 0 or int(float(x['proximity_detection_id'])) > 0:
            p, o = poses.near(t, 1e-3), odom.near(t, ODOM_MAX_DT_S)
            if p is not None and o is not None:
                m.on_match(t, t, tuple(p[1:]), tuple(o[1:]))
        if m.losses != n:
            lost.append(round(t - t0, 1))
        if m.acquired and got is None:
            got = round(t - t0, 1)
    return got, lost


def score_run(d, gt):
    info, poses, odom = read(f'{d}/info.csv'), Track(read(f'{d}/info_pose.csv')), Track(read(f'{d}/info_odom.csv'))
    r = {'frames': len(info), 'poses': len(poses.r), 'odom_rows': len(odom.r)}
    if not info:
        return r
    t = sorted(float(x['stamp']) for x in info)
    fixes = sorted(float(x['stamp']) for x in info
                   if int(float(x['loop_closure_id'])) > 0 or int(float(x['proximity_detection_id'])) > 0)
    r['fixes'] = len(fixes)
    r['fix_ratio'] = round(len(fixes) / len(info), 3)
    r['first_fix_s'] = round(fixes[0] - t[0], 1) if fixes else None
    # Operator's rule (12-24), per relocalization bag, on visicp: matched / total AFTER the first fix >= 0.80
    # (0.95 until 12-25) with >= 100 frames there, and the live rules never lost the position. It counts ACCEPTED matches: read `losses` for wrong ones.
    r['frames_after_first'] = sum(x >= fixes[0] for x in t) if fixes else 0
    r['ratio_after_first'] = len(fixes) / r['frames_after_first'] if fixes else None
    r['gap_after_first_s'] = round(max(b - a for a, b in zip(fixes, fixes[1:] + [t[-1]])), 1) if fixes else None
    edges = [t[0]] + fixes + [t[-1]]
    r['longest_gap_s'] = round(max(b - a for a, b in zip(edges, edges[1:])), 1)
    r['localised_s'], r['lost_at_s'] = live_rules(info, poses, odom)
    jx, jy = [], []
    for p, q in zip(poses.r, poses.r[1:]):
        m = carry(p, odom, q[0])
        if m is not None:
            x, y, a = xya(m)
            jx.append(math.hypot(q[1] - x, q[2] - y))
            jy.append(abs(math.degrees(wrap(q[3] - a))))
    r['jump_m'] = stats(jx)
    r['jump_yaw_deg'] = stats(jy)
    r['jumps_big'] = sum(j > JUMP_BIG_M for j in jx)
    if gt is not None:
        ex, ey = [], []
        for p in poses.r:
            n = gt.near(p[0], GT_MAX_DT_S)
            m = None if n is None else carry(n, odom, p[0])
            if m is not None:
                x, y, a = xya(m)
                ex.append(math.hypot(p[1] - x, p[2] - y))
                ey.append(abs(math.degrees(wrap(p[3] - a))))
        r['err_m'] = stats(ex)
        r['err_yaw_deg'] = stats(ey)
        r['yaw_outliers'] = sum(e > YAW_OUTLIER_DEG for e in ey)
    r['_poses'], r['_odom'] = poses, odom
    return r


def agreement(a, b):
    pa, pb, odom = a.get('_poses'), b.get('_poses'), a.get('_odom')
    if not pa or not pb or not pa.r or not pb.r:
        return None
    lo, hi = max(pa.t[0], pb.t[0]), min(pa.t[-1], pb.t[-1])
    d = []
    for t in np.arange(lo, hi, 1.0):
        ma, mb = carry(pa.before(t), odom, t), carry(pb.before(t), odom, t)
        if ma is not None and mb is not None:
            d.append(math.hypot(ma[0, 2] - mb[0, 2], ma[1, 2] - mb[1, 2]))
    return stats(d)


def load_gt(out):
    f = glob.glob(f'{out}/gt/*_poses.txt')
    if not f:
        return None
    rows = []
    for line in open(f[0]):
        if line.startswith('#') or not line.strip():
            continue
        st, x, y, _z, qx, qy, qz, qw = map(float, line.split()[:8])
        rows.append({'stamp': st, 'x': x, 'y': y,
                     'yaw': math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))})
    return Track(rows)


def f(s, k='median'):
    return '-' if not s else f'{s[k]:.2f}'


def main():
    out = sys.argv[1]
    gt = load_gt(out)
    runs = {}
    for d in sorted(glob.glob(f'{out}/*_*/')):
        name = os.path.basename(os.path.normpath(d))
        if name.startswith(('reloc_', 'self_')):
            bag, var = name.split('_', 1)
            runs[(bag, var)] = score_run(d, gt if bag == 'self' else None)
    print(f'map_eval: {out}  ({len(runs)} runs; gt nodes {len(gt.r) if gt else "none"})')
    print('bag    variant  frames  fixes(ratio)  1st-fix  gap-max  jump m med/p90/max  >0.30  '
          'yaw-jump med  | self: err m med/p90/max  yaw med  yaw>20')
    for (bag, var), r in runs.items():
        if not r.get('frames'):
            print(f'{bag:6} {var:8} NO FRAMES -- see {out}/{bag}_{var}/rtabmap.log')
            continue
        line = (f'{bag:6} {var:8} {r["frames"]:6}  {r["fixes"]:5} ({r["fix_ratio"]:.2f})  '
                f'{"-" if r["first_fix_s"] is None else r["first_fix_s"]:>7}  {r["longest_gap_s"]:7}  '
                f'{f(r["jump_m"])}/{f(r["jump_m"], "p90")}/{f(r["jump_m"], "max")}  {r["jumps_big"]:5}  '
                f'{f(r["jump_yaw_deg"]):>12}')
        if 'err_m' in r:
            line += (f'  | {f(r["err_m"])}/{f(r["err_m"], "p90")}/{f(r["err_m"], "max")}  '
                     f'{f(r["err_yaw_deg"]):>7}  {r["yaw_outliers"]:6}')
        print(line)
    agree = {}
    for bag in sorted({b for b, _ in runs}):
        vs = [v for b, v in runs if b == bag]
        for a, b in itertools.combinations(vs, 2):
            s = agreement(runs[(bag, a)], runs[(bag, b)])
            agree[f'{bag}:{a}-{b}'] = s
            print(f'agreement {bag:5} {a:6} vs {b:6}: xy m median {f(s)}  p90 {f(s, "p90")}  max {f(s, "max")}'
                  f'  (n={s["n"] if s else 0})')
    print('PASS RULE per run (matched / total after the first fix >= 0.80, >= 100 frames, position never lost by the live rules; decided on visicp, '
          'reloc bags only):')
    for (bag, var), r in runs.items():
        n, q = r.get('frames_after_first', 0), r.get('ratio_after_first')
        r['rule_met'] = None if bag == 'self' else bool(q is not None and q >= 0.80 and n >= 100 and r.get('localised_s') is not None and not r.get('lost_at_s'))
        print(f'  {bag:6} {var:8} {r.get("fixes", 0)}/{n} {"-" if q is None else f"{q:.3f}"}  '
              f'{"never counts" if bag == "self" else "MET" if r["rule_met"] else "NOT MET"}  gap after first {r.get("gap_after_first_s")} s | live rules: '
              f'localised after {r.get("localised_s")} s, lost at {r.get("lost_at_s") or "none"}')
    summary = {f'{b}_{v}': {k: x for k, x in r.items() if not k.startswith('_')} for (b, v), r in runs.items()}
    json.dump({'runs': summary, 'agreement': agree}, open(f'{out}/summary.json', 'w'), indent=1)


if __name__ == '__main__':
    main()
