#!/usr/bin/env python3
"""AutoNav disarm guard in PX4's simulator (SITL). Unchanged flight code a52c38b07d, the real autonav_mode program.
Usage: guard_test.py CASE [CASE ...] | all        Own ROS domain, own port, no MAVLink: it cannot reach Terra or G-Control.
Times come from PX4's own log, not from this script."""
import glob, json, os, shutil, signal, subprocess, sys, time
SIM = os.path.expanduser('~/sim'); B = SIM + '/px4/build/px4_sitl_default'
CASES = {  # name: (guard, COM_OBL_RC_ACT, transmitter, indoor, fault, expected)      indoor = wheel odometry only, no global position
    'old_frozen':           (False, 0, False, True,  'freeze_mode', 'info'),
    'old_link_dead':        (False, 0, False, True,  'freeze_link', 'info'),
    'old_mode_dropped':     (False, 0, False, True,  'drop', 'info'),
    'old_position_lost':    (False, 0, False, True,  'odom_off', 'info'),
    'old_gps_lost':         (False, 0, False, False, 'gps', 'info'),
    'nothing_wrong':        (True, 7, False, True,  'none', 'drives'),
    'short_pause':          (True, 7, False, True,  'pause_0.5', 'drives'),
    'frozen':               (True, 7, False, True,  'freeze_mode', 'disarm'),
    'killed_restarted':     (True, 7, False, True,  'kill_restart', 'disarm'),
    'link_dead':            (True, 7, False, True,  'freeze_link', 'disarm'),
    'link_pause_3s':        (True, 7, False, True,  'link_pause', 'disarm'),
    'mode_dropped':         (True, 7, False, True,  'drop', 'disarm'),
    'position_lost':        (True, 7, False, True,  'odom_off', 'disarm'),
    'gps_position_lost':    (True, 7, False, False, 'gps', 'disarm'),
    'transmitter_lost':     (True, 7, True,  True,  'rc', 'disarm'),
    'position_doubt':       (True, 7, False, False, 'gps', 'disarm'),          # limits lowered, so the guard's own timer trips first
    'manual_tx_lost':       (False, 0, True, True,  'manual_rc', 'info'),       # Manual at 16 % throttle, today's version
    'hold_indoor_frozen':   (True, 5, False, True,  'freeze_mode', 'info'),     # COM_OBL_RC_ACT 5 = Hold
    'hold_gps_frozen':      (True, 5, False, False, 'freeze_mode', 'info'),
    'hold_position_lost':   (True, 5, False, True,  'odom_off', 'info'),
    'manual_then_frozen':   (True, 7, True,  True,  'manual_freeze', 'manual'),
    'frozen_then_manual':   (True, 7, True,  True,  'freeze_manual', 'manual'),
}


def ros_env(dom, port):
    e = dict(os.environ, ROS_DOMAIN_ID=str(dom), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PX4_UXRCE_DDS_PORT=str(port), PX4_UXRCE_DDS_NS='',
             PX4_SYS_AUTOSTART='10099', PX4_SIMULATOR='sihsim', PX4_SIM_MODEL='rover_terra', HEADLESS='1')
    return e


def run(name, inst):
    guard, act, tx, indoor, fault, expect = CASES[name]; rcmode = 1 if tx else 4
    dom, port = 70 + inst, 8870 + inst
    assert dom != 0
    extra = {'PX4_PARAM_EKF2_GPS_CTRL': '0', 'PX4_PARAM_EKF2_EV_CTRL': '4', 'PX4_PARAM_COM_ARM_WO_GPS': '1'} if indoor else {}
    d = f'{SIM}/runs/{name}'; shutil.rmtree(d, ignore_errors=True); os.makedirs(d + '/root')
    env = {**ros_env(dom, port), **extra}; procs = {}
    log = lambda n: open(f'{d}/{n}.log', 'w')
    def start(n, cmd, **k):
        procs[n] = subprocess.Popen(cmd, env=env, stdout=log(n), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, **k)
    def sh(*a, t=5):
        return subprocess.run([f'{B}/bin/px4-{a[0]}', '--instance', str(inst), *a[1:]], env=env, capture_output=True, text=True, timeout=t, cwd=d + '/root').stdout
    def wait(what, f, t):
        end = time.time() + t
        while time.time() < end:
            if f(): return True
            time.sleep(0.3)
        raise RuntimeError(f'timeout: {what}')
    status = lambda: sh('listener', 'vehicle_status', '-n', '1')
    field = lambda s, k: next((l.split(':')[1].split()[0] for l in s.splitlines() if l.strip().startswith(k + ':')), '')
    res = {}
    try:
        start('agent', ['MicroXRCEAgent', 'udp4', '-p', str(port)])
        start('px4', [f'{B}/bin/px4', '-i', str(inst), '-d', f'{B}/etc'], cwd=d + '/root')
        wait('px4 up', lambda: 'nav_state' in status(), 25)
        for k, v in (('COM_OBL_RC_ACT', act), ('COM_RC_IN_MODE', rcmode)):
            sh('param', 'set', k, str(v)); assert f': {v}' in sh('param', 'show', k), k
        start('driver', ['python3', f'{SIM}/scripts/driver.py'] + ([f'rc={0.16 if fault == "manual_rc" else 0}'] if tx else []) + ([f'ev={B}/bin:{inst}'] if indoor else []))
        par = {'position_wait.enabled': 'true', 'collision.enabled': 'false', 'disarm_guard.enabled': str(guard).lower()}
        if name == 'position_doubt': par |= {'position_wait.eph_stop': '1.0', 'position_wait.eph_release': '0.9', 'disarm_guard.position_lost_s': '0.5'}
        mode_cmd = ([f'{SIM}/ros/install/autonav_mode/lib/autonav_mode/autonav_mode', '--ros-args'] + sum((['-p', f'{k}:={v}'] for k, v in par.items()), []))
        start('mode', mode_cmd)
        wait('AutoNav registered', lambda: 'AutoNav' in sh('commander', 'status'), 25)
        wait('position', lambda: field(sh('listener', 'vehicle_local_position', '-n', '1'), 'xy_valid') == 'True', 40)
        time.sleep(2)
        def armed_autonav():
            sh('commander', 'mode', 'ext1'); time.sleep(.3); sh('commander', 'arm'); time.sleep(.3)
            s = status(); return field(s, 'arming_state') == '2' and field(s, 'nav_state') == '23'
        wait('armed in AutoNav', armed_autonav, 30)
        time.sleep(9)                                # position wait releases after 3 s, then it drives
        s = status(); assert field(s, 'arming_state') == '2' and field(s, 'nav_state') == '23', 'not driving before the fault'
        K = lambda n, g: os.killpg(procs[n].pid, g)
        if fault == 'freeze_mode': K('mode', signal.SIGSTOP)
        elif fault == 'pause_0.5': K('mode', signal.SIGSTOP); time.sleep(.5); K('mode', signal.SIGCONT)
        elif fault == 'kill_restart': K('mode', signal.SIGKILL); time.sleep(3); start('mode', mode_cmd)
        elif fault == 'freeze_link': K('agent', signal.SIGSTOP)
        elif fault == 'link_pause': K('agent', signal.SIGSTOP); time.sleep(3); K('agent', signal.SIGCONT)
        elif fault == 'drop': K('driver', signal.SIGUSR2)
        elif fault == 'rc': K('driver', signal.SIGUSR1)
        elif fault == 'gps': sh('sensor_gps_sim', 'stop')
        elif fault == 'odom_off': K('driver', signal.SIGHUP)
        elif fault == 'manual_freeze': sh('commander', 'mode', 'manual'); time.sleep(1); K('mode', signal.SIGSTOP)
        elif fault == 'manual_rc': sh('commander', 'mode', 'manual'); time.sleep(3); K('driver', signal.SIGUSR1)
        elif fault == 'freeze_manual': K('mode', signal.SIGSTOP); time.sleep(.5); sh('commander', 'mode', 'manual')
        time.sleep(20 if fault in ('gps', 'odom_off') else 8)
        s = status(); f = sh('listener', 'failsafe_flags', '-n', '1')
        res['end'] = dict(armed={'2': True, '1': False}[field(s, 'arming_state')], nav=int(field(s, 'nav_state')), global_invalid=field(f, 'global_position_invalid'))
        sh('shutdown')
        time.sleep(1.5)
    except Exception as e:
        res['error'] = repr(e)
    finally:
        for p in procs.values():
            for sig in (signal.SIGCONT, signal.SIGKILL):
                try: os.killpg(p.pid, sig)
                except ProcessLookupError: pass
            p.wait()
    for u in glob.glob(d + '/root/log/**/*.ulg', recursive=True):
        r = subprocess.run([f'{SIM}/venv/bin/python', f'{SIM}/scripts/read_log.py', u], capture_output=True, text=True)
        res['log'] = json.loads(r.stdout) if r.returncode == 0 else r.stderr[-300:]
    L = res.get('log'); ok = 'error' not in res and isinstance(L, dict); why = []
    if ok and expect != 'info':
        text = open(f'{d}/px4.log', errors='replace').read()
        chk = lambda c, w: None if c else why.append(w)
        chk(L['speed_before'] > 0.1, 'did not move before the fault')
        chk(res['end']['global_invalid'] == str(indoor) or fault == 'gps', 'global position not as intended')
        if expect == 'disarm':
            chk(not res['end']['armed'] and L['disarm'] is not None, 'NOT DISARMED')
            chk('Disarmed by failsafe' in text, 'not disarmed by the failsafe')
            chk(L['beat_to_disarm'] is not None and L['beat_to_disarm'] < 1.4, 'late')
            chk(L['motor_at_disarm'] == 0, 'no zero motor output seen at the disarm')
            chk(L['arms'] == 1, 'armed again')
        if expect == 'drives': chk(res['end'] | {'global_invalid': 0} == dict(armed=True, nav=23, global_invalid=0), 'stopped without a reason'); chk(L['speed_end'] > 0.1, 'stands')
        if expect == 'manual': chk(res['end']['armed'] and res['end']['nav'] == 0, 'Manual was taken away')
    return name, expect, ok and not why, why, res


def main():
    names = sys.argv[1:]
    names = list(CASES) if names == ['all'] else names
    from concurrent.futures import ThreadPoolExecutor
    bad = 0
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 2))) as ex:                # two at a time: Terra's programs keep their share
        for name, expect, ok, why, res in ex.map(lambda t: run(t[1], 1 + t[0] % 9), enumerate(names)):
            print(('PASS' if ok else 'FAIL') if expect != 'info' else 'INFO', name, why or '', res.get('error', ''), res.get('end', ''), '\n    ', res.get('log'), flush=True)
            bad += not ok
    return bad


if __name__ == '__main__':
    sys.exit(main())
