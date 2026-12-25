#!/usr/bin/env python3
"""tools/autonav_stop_drive.py in PX4's simulator, unchanged flight code and the real autonav_mode program.  stop_drive_sim.py NAME ... | all
Good cases must pass; with a fault built in the watcher must stop the rover and must NOT call it a pass. Truth = PX4's log, not the watcher."""
import json, os, shutil, signal, subprocess, sys, time, glob
from concurrent.futures import ThreadPoolExecutor
from guard_test import B, SIM, ros_env
TOOL = os.environ.get('STOP_DRIVE', os.path.expanduser('~/.cache/ros2_ws_dev/tools/autonav_stop_drive.py'))
HERE = os.path.dirname(os.path.abspath(__file__))
DEAF = {'motion_permit.required': 'false'}
CASES = {  # name: (case, fault, autonav parameters, must pass, text expected in the reason)
    'revoke': ('revoke', None, {}, True, ''), 'permit_silent': ('permit_silent', None, {}, True, ''), 'sender_frozen': ('sender_frozen', None, {}, True, ''),
    'cmd_silent': ('cmd_silent', None, {}, True, ''), 'program_frozen': ('program_frozen', None, {}, True, ''),
    'manual': ('manual', 'manual', {}, True, ''), 'disarm': ('disarm', 'disarm', {}, True, ''), 'kill': ('kill', 'kill', {}, True, ''),
    'x_ignores_stop': ('revoke', None, DEAF, False, 'after the stop'),                    # autonav_mode does not obey: the watcher must
    'x_ignores_stop_and_disarm': ('revoke', 'no_disarm', DEAF, False, 'after the stop'),  # and the disarm command is lost too
    'x_wheel_dead': ('kill', 'wheel_dead', {}, False, 'wheel RR'), 'x_scan_dead': ('kill', 'scan_dead', {}, False, 'wall'),
    'x_slip': ('kill', 'slip', {}, False, 'wheels say'), 'x_person': ('kill', 'person', {}, False, 'free ahead'), 'x_rc_lost': ('kill', 'rc_lost', {}, False, 'transmitter'),
    'x_nobody_stops': ('kill', None, {}, False, 'without the stop'), 'x_watcher_killed': ('kill', 'watcher_kill', {}, False, None),
    'x_watcher_frozen': ('kill', 'watcher_stop', {}, False, None), 'x_kill_in_revoke': ('revoke', 'kill_early', {}, False, 'came first'),
}


def run(name, inst):
    case, fault, par, must, text = CASES[name]; dom, port = 70 + inst, 8870 + inst
    d = f'{SIM}/runs/drive_{name}'; shutil.rmtree(d, ignore_errors=True); os.makedirs(d + '/root')
    env = {**ros_env(dom, port), 'PX4_PARAM_EKF2_GPS_CTRL': '0', 'PX4_PARAM_EKF2_EV_CTRL': '4', 'PX4_PARAM_COM_ARM_WO_GPS': '1', 'PX4_PARAM_RO_SPEED_P': '0.3', 'PX4_PARAM_RO_MAX_THR_SPEED': '1.0', 'PX4_PARAM_RO_SPEED_TH': '0.02', 'PYTHONUNBUFFERED': '1'}; procs = {}
    def start(n, cmd, **k):
        procs[n] = subprocess.Popen(cmd, env=env, stdout=open(f'{d}/{n}.log', 'w'), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, **k)
    def sh(*a):
        return subprocess.run([f'{B}/bin/px4-{a[0]}', '--instance', str(inst), *a[1:]], env=env, capture_output=True, text=True, timeout=5, cwd=d + '/root').stdout
    def wait(what, f, t):
        end = time.time() + t
        while time.time() < end:
            if f(): return
            time.sleep(0.2)
        raise RuntimeError(f'timeout: {what}')
    field = lambda s, k: next((l.split(':')[1].split()[0] for l in s.splitlines() if l.strip().startswith(k + ':')), '')
    status = lambda: sh('listener', 'vehicle_status', '-n', '1')
    text_of = lambda: open(f'{d}/watch.log').read()
    os.makedirs(d + '/fault'); say = lambda w: open(f'{d}/fault/{w}', 'w').close()
    speed = lambda: abs(float(field(sh('listener', 'vehicle_local_position_groundtruth', '-n', '1'), 'vx') or 0)) + abs(float(field(sh('listener', 'vehicle_local_position_groundtruth', '-n', '1'), 'vy') or 0))
    err = res = None; end = {}
    try:
        start('agent', ['MicroXRCEAgent', 'udp4', '-p', str(port)])
        start('px4', [f'{B}/bin/px4', '-i', str(inst), '-d', f'{B}/etc'], cwd=d + '/root')
        wait('px4 up', lambda: 'nav_state' in status(), 25)
        for k, v in (('COM_OBL_RC_ACT', 7), ('COM_RC_IN_MODE', 1)): sh('param', 'set', k, str(v)); assert f': {v}' in sh('param', 'show', k), k
        start('world', ['python3', f'{HERE}/stop_world.py', d + '/fault'])
        q = {'motion_permit.required': 'true', 'motion_permit.max_speed': '0.3', 'position_wait.enabled': 'true', 'collision.enabled': 'false', 'disarm_guard.enabled': 'true'} | par
        start('mode', [f'{SIM}/ros/install/autonav_mode/lib/autonav_mode/autonav_mode', '--ros-args'] + sum((['-p', f'{k}:={v}'] for k, v in q.items()), []))
        wait('AutoNav registered', lambda: 'AutoNav' in sh('commander', 'status'), 25)
        wait('position', lambda: field(sh('listener', 'vehicle_local_position', '-n', '1'), 'xy_valid') == 'True', 40)
        time.sleep(3)
        start('watch', ['python3', TOOL, case, '--sim', '--mode-pid', str(procs['mode'].pid), '--wait', '30', '--out', d] + (['--sim-no-disarm'] if fault == 'no_disarm' else []))
        wait('READY', lambda: 'READY' in text_of() or procs['watch'].poll() is not None, 20)
        def arm():
            sh('commander', 'mode', 'ext1'); time.sleep(.3); sh('commander', 'arm'); time.sleep(.3)
            s = status(); return field(s, 'arming_state') == '2' and field(s, 'nav_state') == '23'
        if procs['watch'].poll() is None: wait('armed', arm, 20)
        wait('DRIVING', lambda: 'DRIVING' in text_of() or procs['watch'].poll() is not None, 25)
        if fault and fault != 'no_disarm' and procs['watch'].poll() is None:
            if fault == 'kill_early': say('kill')
            else:
                wait('rolling', lambda: speed() > 0.1, 6); time.sleep(1.2 if must else 0.5)
                if fault == 'manual': sh('commander', 'mode', 'manual')
                elif fault == 'disarm': sh('commander', 'disarm', '-f')
                elif fault == 'kill': say('kill'); time.sleep(.1); sh('commander', 'disarm', '-f')
                elif fault == 'watcher_kill': os.kill(procs['watch'].pid, signal.SIGKILL)
                elif fault == 'watcher_stop': os.kill(procs['watch'].pid, signal.SIGSTOP)
                else: say(fault)
        if fault in ('watcher_kill', 'watcher_stop'): time.sleep(5)
        else: procs['watch'].wait(35)
        time.sleep(1.5); end = dict(armed=field(status(), 'arming_state') == '2', speed=round(speed(), 3)); sh('shutdown'); time.sleep(1.2)
        if os.path.exists(f'{d}/result.json'): res = json.load(open(f'{d}/result.json'))
    except Exception as e:
        err = repr(e)
    finally:
        subprocess.run(['pkill', '-KILL', '-f', f'autonav_stop_drive.py.*--out {d}'])
        for p in procs.values():
            try: os.killpg(p.pid, signal.SIGCONT); os.killpg(p.pid, signal.SIGKILL)
            except ProcessLookupError: pass
            p.wait()
    L = {}
    for u in glob.glob(d + '/root/log/**/*.ulg', recursive=True):
        r = subprocess.run([f'{SIM}/venv/bin/python', f'{SIM}/scripts/read_log.py', u], capture_output=True, text=True); L = json.loads(r.stdout) if r.returncode == 0 else {'error': r.stderr[-200:]}
    why = [err] if err else []
    if not err:
        if end['speed'] > 0.02: why.append(f'STILL MOVING {end}')
        if text is not None:
            if end['armed']: why.append('still armed')
            if not res: why.append('no result')
            elif res['ok'] != must: why.append(f'result ok={res["ok"]}')
            elif text not in ' '.join(res['why']): why.append('another reason than expected')
        if fault != 'kill_early' and max((abs(float(l.split(',')[2])) for l in open(f'{d}/raw.csv') if ',esc,' in l and 'nan' not in l), default=0) < 0.1 and 'slip' not in name: why.append('did not drive')
    return name, not why, why, res, end, {k: L.get(k) for k in ('last_drive_cmd', 'disarm', 'speed_before', 'way_after_cmd', 'stood_still', 'error') if k in L}


if __name__ == '__main__':
    names = list(CASES) if sys.argv[1:] == ['all'] else sys.argv[1:]; bad = 0
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 2))) as ex:
        for name, ok, why, res, end, L in ex.map(lambda t: run(t[1], 1 + t[0] % 9), enumerate(names)):
            print('PASS' if ok else 'FAIL', name, why or '', '\n     watcher:', res and {k: v for k, v in res.items() if k != 'case'}, '\n     PX4 log:', L, end, flush=True); bad += not ok
    sys.exit(bad)
