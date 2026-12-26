#!/usr/bin/env python3
"""The position bridge with its gate, autonav_mode and its disarm guard, in PX4's simulator (SITL, unchanged flight code a52c38b07d).
Usage: bridge_test.py CASE [CASE ...] | all      Own ROS domain, own port, no MAVLink: it cannot reach Terra or G-Control.
On the floor /odom = the simulated rover's true speed. In the air: the body weighs 20 t so it stays, /odom = wheels that follow the throttle."""
import glob, json, math, os, shutil, signal, subprocess, sys, threading, time
SIM = os.path.expanduser('~/sim'); B = SIM + '/px4/build/px4_sitl_default'; INST = SIM + '/ros/install'
sys.path.insert(0, os.path.realpath(__file__).split('/autonav_mode/')[0] + '/rover_nav_manager')
from rover_nav_manager.bridge import Slip  # noqa: E402
CASES = ['dies_before_autonav', 'silent', 'drive_manager_dies', 'slip', 'swing', 'air', 'bridge_dies', 'bridge_restarts', 'px4_restarts', 'fresh_start', 'wheels_silent', 'lidar_lost', 'gemini_lost',
         'unused', 'fast_at_start', 'too_fast', 'backwards_cmd', 'rolls_back', 'no_stop', 'stop_button', 'stop_manual', 'stop_kill']      # no curves: this body drives straight only
MAPPED = CASES[CASES.index('unused'):]          # as on a saved map: motion permit, 0.15 m/s


BRIDGE_ARGS = ['--ros-args', '-p', 'velocity_variance:=' + os.environ['BRIDGE_VAR']] if os.environ.get('BRIDGE_VAR') else []      # to try another trust in the wheels; Terra: 0.05

class World:
    """In THIS process (one per case): the rover's wheels, Nav2's command, the manager's request."""
    def __init__(self, inst, sh, name=''):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import LaserScan
        from px4_msgs.msg import ActionRequest, ManualControlSetpoint, RoverThrottleSetpoint, VehicleLocalPosition, VehicleStatus
        from rclpy.qos import qos_profile_sensor_data
        from std_msgs.msg import Header, String
        rclpy.init(); self.r = rclpy; n = self.n = rclpy.create_node('sim_world'); self.sh = sh
        self.v, self.cmd, self.req, self.mode, self.thr, self.state, self.states, self.sw = 0.0, 0.0, None, 'floor', 0.0, {}, [], 0; self.quiet = False; self.arm, self.ended = 0, []
        self.permit, self.wz, self.fake, self.kill, self.path, self.stick, self.nav = None, 0.0, None, False, [], False, []      # fake: what the wheels report instead of the truth
        self.od, self.tw, self.rq = n.create_publisher(Odometry, '/odom', 10), n.create_publisher(Twist, '/cmd_vel', 1), n.create_publisher(Header, '/nav_manager/bridge_request', 1)
        n.create_subscription(RoverThrottleSetpoint, '/fmu/out/rover_throttle_setpoint', lambda m: setattr(self, 'thr', m.throttle_body_x), qos_profile_sensor_data)
        n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', lambda m: (setattr(self, 'arm', m.arming_state), self.nav.append((time.monotonic(), m.nav_state, m.arming_state))), qos_profile_sensor_data)      # (when, mode, armed)
        n.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_groundtruth_v1', self.truth, qos_profile_sensor_data)
        def st(m):
            s = json.loads(m.data)
            if self.state.get('sending') and not s['sending']: self.ended.append(self.arm)      # what PX4 was at that moment
            if s != self.state: self.states.append((round(time.monotonic(), 2), s))
            self.state = s; self.state_t = time.monotonic()
        n.create_subscription(String, '/rover_ekf_bridge/state', st, 1)
        self.stops = []
        def stopped(m):                                    # as rover_nav_manager: a safety stop uses the operator's word up
            self.stops.append((time.monotonic(), json.loads(m.data)))
            if name == 'swing': self.req = 'off:'
        n.create_subscription(String, '/autonav_mode/safety_stop', stopped, 10)
        def odom():
            if self.mode == 'air': self.v += (max(-0.7, min(0.7, 1.5 * self.thr)) - self.v) * 0.02 / 0.15
            if self.mode == 'swing': self.sw += 1; self.v = 0.25 if self.sw // 30 % 2 else -0.25
            if self.quiet: return
            m = Odometry(); m.header.stamp = n.get_clock().now().to_msg(); m.twist.twist.linear.x = float(self.v if self.fake is None else self.fake); self.od.publish(m)
        def cmd(): t = Twist(); t.linear.x = self.cmd; t.angular.z = self.wz; self.tw.publish(t)
        def req():
            if self.req: self.rq.publish(Header(frame_id=self.req))
        ka = n.create_publisher(ActionRequest, '/fmu/in/action_request', qos_profile_sensor_data)
        pm = n.create_publisher(Header, '/nav_manager/motion_permit', 10)
        def permit():
            if self.permit is not None: h = Header(frame_id='sim:1' if self.permit else 'revoke'); h.stamp = n.get_clock().now().to_msg(); pm.publish(h)
            if self.kill: k = ActionRequest(action=ActionRequest.ACTION_KILL, source=ActionRequest.SOURCE_RC_SWITCH, timestamp=time.time_ns() // 1000); ka.publish(k)
        mc = n.create_publisher(ManualControlSetpoint, '/fmu/in/manual_control_input', qos_profile_sensor_data)
        def stick():                                      # a transmitter, sticks centred: without one PX4 refuses Manual
            if self.stick: mc.publish(ManualControlSetpoint(valid=True, data_source=ManualControlSetpoint.SOURCE_MAVLINK_0))
        # an empty room for the collision stop: the Gemini's slice and the lidar, which also sees Terra's own masts behind it
        self.scans = {'gemini', 'lidar'}
        sp, lp = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data), n.create_publisher(LaserScan, '/scan_lidar_raw', qos_profile_sensor_data)
        def scans():
            now = n.get_clock().now().to_msg()
            if 'gemini' in self.scans: m = LaserScan(angle_min=-0.7, angle_max=0.7, angle_increment=1.4 / 159, range_min=0.1, range_max=6.0, ranges=[3.0] * 160); m.header.stamp = now; sp.publish(m)
            if 'lidar' in self.scans:
                m = LaserScan(angle_min=0.0, angle_max=2 * math.pi, angle_increment=2 * math.pi / 455, range_min=0.02, range_max=12.0, ranges=[0.5 if abs(i * 2 * math.pi / 455 - 1.5 * math.pi) < 0.1 else 3.0 for i in range(456)])
                m.header.stamp = now; lp.publish(m)
        if name in ('lidar_lost', 'gemini_lost'): n.create_timer(0.1, scans)
        n.create_timer(0.05, stick)
        n.create_timer(0.1, permit)
        n.create_timer(0.02, odom); n.create_timer(0.05, cmd); n.create_timer(0.5, req)
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def truth(self, m):                                   # by message: read through the command line it came late and in steps, and the rover only crept
        if self.mode != 'floor': return
        v = m.vx * math.cos(m.heading) + m.vy * math.sin(m.heading); self.v = 0.0 if abs(v) < 0.02 else v      # wheels do not report a creep
        self.path.append((time.monotonic(), m.x, m.y, v))


def mapped(name, w, d, armed, sh, val, wait, chk, why, out):
    """Saved-map drives at 0.15 m/s. Distances are the simulated rover's, NOT Terra's."""
    log = lambda: open(d + '/mode.log').read()
    dist = lambda a, b: ((a[1] - b[1]) ** 2 + (a[2] - b[2]) ** 2) ** .5
    if name == 'fast_at_start':                             # before the position wait lets anything drive: the guard must not sleep then (Codex 12-26)
        t0 = time.monotonic(); w.fake = 0.60; on = next(t for t, n, a in w.nav if a == 2)
        while not any(t > t0 and a == 1 for t, _, a in w.nav) and time.monotonic() - t0 < 12: time.sleep(.02)
        off = next((t for t, _, a in w.nav if t > t0 and a == 1), None); out.update(armed_for=round(t0 - on, 2), disarmed_after=off and round(off - t0, 2), seen_after=round(w.stops[0][0] - t0, 2) if w.stops else None)
        chk(off is not None, 'NOT DISARMED'); chk(w.stops and w.stops[0][1]['reason'] == 'overspeed', f'another reason {w.stops[:1]}'); chk(w.stops and w.stops[0][0] - on < 1.5, 'only seen after the old blind time')
        return why, out
    time.sleep(4); w.permit = True
    if name == 'backwards_cmd':
        w.cmd = -0.3; w.wz = 0.5; p = w.path[-1]; lo = 0.0; t0 = time.monotonic()
        while time.monotonic() - t0 < 6: lo = min(lo, w.v); time.sleep(.05)
        out.update(v_min=lo, moved=round(dist(p, w.path[-1]), 2)); chk(lo > -.03 and out['moved'] < .1, 'went backwards'); chk(armed(), 'disarmed'); chk('backwards command' in log(), 'not logged')
        return why, out
    w.cmd = 0.3; wait('drives', lambda: w.v > 0.08, 12); time.sleep(6); k = [r[3] for r in w.path if r[0] > time.monotonic() - 4]; out['v'] = round(sum(k) / len(k), 2); out['v_max'] = round(max(k), 2); chk(armed() and 0.08 < out['v'] < 0.2, 'not driving at the cap before the fault')
    t0 = time.monotonic(); p = w.path[-1]; text = None
    if name == 'unused': sh('param', 'set', 'EKF2_EV_CTRL', '0'); text = 'wheel_speed_not_used'
    if name == 'too_fast': w.fake = 0.40; text = 'overspeed'
    if name == 'rolls_back': w.fake = -0.15; text = 'rolling_back'
    if name == 'no_stop': w.fake = 0.15; w.cmd = 0.0; text = 'not_stopping'
    if name == 'stop_button': w.permit = False; w.cmd = 0.0
    if name == 'stop_manual': sh('commander', 'mode', 'manual')
    if name == 'stop_kill': w.kill = True
    if text:
        off = lambda: next((t for t, _, a in w.nav if t > t0 and a == 1), None)
        while off() is None and time.monotonic() - t0 < 12: time.sleep(.05)
        out['disarmed_after'] = round((off() or time.monotonic()) - t0, 2); chk(not armed(), 'NOT DISARMED'); chk(out['disarmed_after'] < 4, 'late'); chk(w.stops and w.stops[0][1]['reason'] == text, f'another reason {w.stops[:1]}')
        out['seen_after'] = round(w.stops[0][0] - t0, 2) if w.stops else None
    else:
        time.sleep(4)
        if name == 'stop_manual': out['manual_after'] = next((round(t - t0, 2) for t, n, _ in w.nav if t > t0 and n == 0), None); chk(w.nav[-1][1:] == (0, 2) and out['manual_after'] is not None, 'Manual was not taken')
    time.sleep(3.5); rows = [r for r in w.path if r[0] >= t0]; end = rows[-1]
    fast = [i for i, r in enumerate(rows) if abs(r[3]) > .03]; rest = rows[min(fast[-1] + 1, len(rows) - 1)][0] if fast else t0      # at rest: never above 0.03 m/s again
    chk(end[0] - rest >= 3.0 and max(b[0] - a[0] for a, b in zip(rows, rows[1:])) < .3, 'not 3 s of proven rest')
    out.update(rest_after=round(rest - t0, 2), way=round(sum(dist(a, b) for a, b in zip(rows, rows[1:])), 2)); chk(out['way'] < .6, 'rolled too far')
    if not text: chk(out['rest_after'] < 1.0 and out['way'] < .3, 'stop too late')
    return why, out


def case(name, inst):
    dom, port = 80 + inst, 8880 + inst
    d = f'{SIM}/runs/bridge_{name}'; shutil.rmtree(d, ignore_errors=True); os.makedirs(d + '/root')
    env = dict(os.environ, ROS_DOMAIN_ID=str(dom), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', PX4_UXRCE_DDS_PORT=str(port), PX4_UXRCE_DDS_NS='',
               PX4_SYS_AUTOSTART='10099', PX4_SIMULATOR='sihsim', PX4_SIM_MODEL='rover_terra', HEADLESS='1',
               PX4_PARAM_EKF2_GPS_CTRL='0', PX4_PARAM_EKF2_EV_CTRL='4', PX4_PARAM_COM_ARM_WO_GPS='1', PX4_PARAM_COM_RC_IN_MODE='4', PX4_PARAM_COM_OBL_RC_ACT='7')
    if name == 'air': env['PX4_PARAM_SIH_MASS'] = '20000'
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE')})
    if name == 'stop_manual': env['PX4_PARAM_COM_RC_IN_MODE'] = '1'
    procs, why, out = {}, [], {}
    def start(n, cmd, **k):
        procs[n] = subprocess.Popen(cmd, env=env, stdout=open(f'{d}/{n}.log', 'a'), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, **k)
    def sh(*a):
        try: return subprocess.run([f'{B}/bin/px4-{a[0]}', '--instance', str(inst + 20), *a[1:]], env=env, capture_output=True, text=True, timeout=5, cwd=d + '/root').stdout
        except subprocess.TimeoutExpired: return ''
    def val(topic, k): return next((l.split(':')[1].split()[0] for l in sh('listener', topic, '-n', '1').splitlines() if l.strip().startswith(k + ':')), '')
    def wait(what, f, t):
        end = time.monotonic() + t
        while time.monotonic() < end:
            if f(): return True
            time.sleep(0.2)
        raise RuntimeError(f'timeout: {what}')
    chk = lambda ok, w: ok or why.append(w)
    lpos = lambda: (val('vehicle_local_position', 'v_xy_valid') == 'True', float(val('vehicle_local_position', 'eph') or 'nan'))
    def armed():                                             # no answer is no proof of anything
        for _ in range(5):
            v = val('vehicle_status', 'arming_state')
            if v in ('1', '2'): return v == '2'
        raise RuntimeError('PX4 does not say whether it is armed')
    px4 = lambda: start('px4', [f'{B}/bin/px4', '-i', str(inst + 20), '-d', f'{B}/etc'], cwd=d + '/root')
    def arm():
        sh('commander', 'mode', 'ext1'); time.sleep(.3); sh('commander', 'arm'); time.sleep(.4)
        return armed() and val('vehicle_status', 'nav_state') == '23'
    def ask(i, t=25): w.req = f'on:{i}'; wait('bridge sends', lambda: w.state.get('sending'), 12); wait('PX4 has a speed', lambda: lpos()[0], t)
    try:
        start('agent', ['MicroXRCEAgent', 'udp4', '-p', str(port)]); px4()
        wait('px4 up', lambda: val('vehicle_status', 'nav_state') != '', 25)
        w = World(inst, sh, name); w.stick = name == 'stop_manual'
        start('bridge', [f'{INST}/rover_ekf_bridge/lib/rover_ekf_bridge/rover_ekf_bridge', *BRIDGE_ARGS])
        mode = lambda: start('mode', [f'{INST}/autonav_mode/lib/autonav_mode/autonav_mode', '--ros-args'] + sum((['-p', p] for p in ('position_wait.enabled:=true', 'collision.enabled:=' + str(name in ('lidar_lost', 'gemini_lost')).lower(), 'disarm_guard.enabled:=true') + (('motion_permit.required:=true', 'motion_permit.max_speed:=0.15') if name in MAPPED else ())), []))
        mode()
        wait('AutoNav registered', lambda: 'AutoNav' in sh('commander', 'status'), 25)
        wait('bridge says something', lambda: w.state, 10)
        time.sleep(4)
        chk(not w.state['sending'] and not lpos()[0], 'NOT SILENT after start')
        if name == 'silent':
            arm(); time.sleep(1); chk(not armed() or val('vehicle_status', 'nav_state') != '23', 'AutoNav armed without the bridge')
            return why, out
        if name == 'air': w.mode = 'air'
        if name == 'dies_before_autonav':
            ask('a'); os.killpg(procs['bridge'].pid, signal.SIGKILL); time.sleep(1.2); t0 = time.monotonic(); on = 0.0
            while time.monotonic() - t0 < 12:
                if arm(): on = on or time.monotonic()
                elif on: break
            out['in_autonav_s'] = round(time.monotonic() - on, 1) if on else 0; chk(not on or out['in_autonav_s'] < 2.5, 'AutoNav on a guessed speed'); chk(abs(w.v) < .05, 'moved')
            return why, out
        ask('a'); wait('armed in AutoNav', arm, 25)
        if name in ('swing', 'air'):
            if name == 'air':
                time.sleep(4); w.cmd = 0.3; w.slip = Slip(); w.way = 0.0; tick = 0.0
            else: w.mode = 'swing'
            t0 = time.monotonic(); lo = hi = 0.0
            while time.monotonic() - t0 < 25 and armed():
                lo, hi = min(lo, w.v), max(hi, w.v); time.sleep(.05); now = time.monotonic() - t0
                if name == 'air':
                    w.way += w.v * (now - tick - 0) if tick else 0.0; tick = now
                    if now - getattr(w, 'match', 0) > 0.5:
                        w.match = now
                        if w.slip.add(now, (0.0, 0.0, 0.0), (w.way, 0.0, 0.0)) and not w.req.startswith('fault'): w.req = 'fault:a'; out['slip_seen'] = round(now, 1)
            out.update(disarmed_after=round(time.monotonic() - t0, 1), wheels=(round(lo, 2), round(hi, 2)))
            chk(not armed(), 'NOT DISARMED'); time.sleep(1); out['state'] = w.state
            chk(not w.state['sending'], 'bridge still on')
            if name == 'swing':                            # whichever sees it first: the bridge (4 turns) or, since 12-26, the speed guard
                out['stopped_by'] = w.stops[0][1]['reason'] if w.stops else None; chk(out['stopped_by'] in ('wheels_swing', 'rolling_back', 'not_stopping'), 'stopped for another reason')
            else: chk(w.state.get('reason') == 'wheels_slip', 'another reason')
            return why, out
        if name in MAPPED: return mapped(name, w, d, armed, sh, val, wait, chk, why, out)
        time.sleep(4); w.cmd = 0.3; wait('drives', lambda: w.v > 0.15, 12); time.sleep(4); out['v'] = v0 = round(w.v, 2); chk(armed() and v0 > 0.15, 'not driving before the fault')
        if name == 'drive_manager_dies':
            w.req = None; time.sleep(8); chk(armed() and w.v > 0.15 and w.state['sending'], 'a dead manager took the speed away')
            w.cmd = 0.0; time.sleep(4); chk(abs(w.v) < 0.05, 'does not stop'); sh('commander', 'disarm'); time.sleep(1); chk(not w.state['sending'], 'still sends after the disarm')
        elif name == 'slip':
            t0 = time.monotonic(); w.req = 'fault:a'; wait('disarm', lambda: not armed(), 10); out['disarmed_after'] = round(time.monotonic() - t0, 2)
            chk(out['disarmed_after'] < 2.5, 'late'); time.sleep(.6); chk(not w.state['sending'], 'still sends')
            w.cmd = 0.0; w.req = 'on:a'; time.sleep(6); chk(not w.state['sending'], 'same confirmation used again')
        elif name in ('bridge_dies', 'bridge_restarts', 'wheels_silent'):
            if name == 'wheels_silent': w.quiet = True
            else: os.killpg(procs['bridge'].pid, signal.SIGKILL)
            t0 = time.monotonic(); vm = 0.0
            if name == 'bridge_restarts': time.sleep(1); start('bridge', [f'{INST}/rover_ekf_bridge/lib/rover_ekf_bridge/rover_ekf_bridge', *BRIDGE_ARGS])
            while armed() and time.monotonic() - t0 < 25: vm = max(vm, abs(w.v)); time.sleep(.1)
            out.update(disarmed_after=round(time.monotonic() - t0, 1), v_max=round(vm, 2)); chk(not armed(), 'NOT DISARMED'); chk(vm < v0 + 0.08, 'ran away'); chk(out['disarmed_after'] < 4, 'late')
        elif name in ('lidar_lost', 'gemini_lost'):          # Nav2 goes on asking for speed; USB drop on 2026-12-26
            x0, t0 = w.path[-1][1:3], time.monotonic(); w.scans.discard(name[:-5]); still = None
            while time.monotonic() - t0 < 6:
                if abs(w.v) >= 0.02: still = None
                elif still is None: still = time.monotonic()
                time.sleep(.02)
            out.update(stopped_after=round(still - t0, 2) if still else None, way=round(math.dist(x0, w.path[-1][1:3]), 2), armed=armed())
            chk(still and still - t0 < 1.5 and out['way'] < 0.45, 'DOES NOT STOP')
            w.scans.add(name[:-5]); time.sleep(5); out['v_when_it_is_back'] = round(w.v, 2)
        elif name == 'px4_restarts':
            os.killpg(procs['px4'].pid, signal.SIGKILL); procs['px4'].wait(); w.req = None; time.sleep(7); chk(w.state.get('reason') == 'px4_silent', 'no fault on a silent PX4')
            px4(); wait('px4 up', lambda: val('vehicle_status', 'nav_state') != '', 25); w.cmd = 0.0; wait('the bridge ends', lambda: not w.state['sending'], 25); time.sleep(3); chk(not armed(), 'armed by itself'); chk(not w.state['sending'], 'sends by itself')
            if procs['mode'].poll() is not None: mode()                 # systemd does this on Terra
            ask('b'); wait('AutoNav again', lambda: 'AutoNav' in sh('commander', 'status'), 25)
        elif name == 'fresh_start':
            time.sleep(10); w.cmd = 0.0; time.sleep(3); out['eph_used'] = lpos()[1]; sh('commander', 'disarm'); w.req = 'off:'; time.sleep(8); out['eph_off'], out['valid_off'] = lpos()[1], lpos()[0]
            ask('b'); time.sleep(3); out['eph_fresh'] = lpos()[1]
        return why, out
    except Exception as e:
        return why + [repr(e)], {**out, 'state': getattr(locals().get('w'), 'state', None)}
    finally:
        if name not in ('bridge_restarts',) and 'w' in locals() and 2 in w.ended: why.append('the speed ended while armed')
        for p in procs.values():
            for s in (signal.SIGCONT, signal.SIGKILL):
                try: os.killpg(p.pid, s)
                except ProcessLookupError: pass
            p.wait()


if __name__ == '__main__':
    names = sys.argv[1:]
    if len(names) == 2 and names[0] == '_one':
        why, out = case(names[1], CASES.index(names[1])); print('FAIL' if why else 'PASS', names[1], why or '', out, flush=True); os._exit(bool(why))
    from concurrent.futures import ThreadPoolExecutor
    with ThreadPoolExecutor(int(os.environ.get('JOBS', 2))) as ex:           # Terra's programs keep their share
        rs = list(ex.map(lambda c: subprocess.run([sys.executable, __file__, '_one', c]).returncode, CASES if names == ['all'] else names))
    sys.exit(sum(map(bool, rs)))
