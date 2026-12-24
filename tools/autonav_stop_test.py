#!/usr/bin/env python3
"""AutoNav stop test (G-Control name, PXL-GC-UM-001 rev C §2.5; was "throttle-drop test") -- the LOGGER.

WHEELS OFF THE GROUND. The operator (or G-Control) does each case while AutoNav spins the wheels:
  a) RC -> Manual   b) RC -> Hold   c) nav manager frozen (`kill -STOP <pid>` on ROZ-NAV2; needs the
  motion permit deployed)   d) disarm   e) `rover-map nav-stop`   f) Nav2 frozen (controller_server)
This tool only WATCHES and turns each stop into numbers: what triggered it, when PX4's throttle setpoint
went to zero, when the wheels stopped, and whether anything kept driving.

⛔ Never arms, never commands, never publishes. Read-only from start to finish. ROS_DOMAIN_ID 0 (live).

Triggers (detected, not typed in):
  left_autonav:<mode>  vehicle_status_v1 nav_state leaves EXTERNAL1 (a, b, any other)
  disarmed             arming_state leaves ARMED (d, and the ch12 kill)
  permit_lost          /nav_manager/motion_permit stops after flowing (c, e)
  cmd_vel_lost         /cmd_vel stops after flowing (f)
  cmd_vel_zero         /cmd_vel goes to zero (e without the permit; Nav2 cancel)
Several triggers within GROUP_S of the first are one stop (e.g. nav-stop = permit_lost + cmd_vel_zero).

Measured per stop (receipt time on this machine for every source, so latencies are comparable):
  throttle->0  first rover_throttle_setpoint with |throttle| < THR_ZERO after the trigger. 🔑 This answers
               "does PX4 keep the last throttle when the mode changes?" directly, without the wheels.
  wheels stop  first instant ALL four |speed| < STOP_MS, held STOP_HOLD_S (esc_status, keyed by
               esc_address, never by index). Wheels-up only: on the floor wheel RPM cannot measure a stop
               (tape or /scan -- esc_config_audit).
  HELD         wheels still turning HOLD_S after the trigger => something kept driving (FAIL).
Resolution: esc_status ~25 Hz (40 ms), vehicle_status is published on change.

  python3 tools/autonav_stop_test.py            # Ctrl-C ends: summary + CSVs in ~/rover_data/stop_test/<ts>/
"""
import csv
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from px4_msgs.msg import EscStatus, RoverSteeringSetpoint, RoverThrottleSetpoint, VehicleStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Header

PX4_QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=20)
NAV_AUTONAV, ARMED = VehicleStatus.NAVIGATION_STATE_EXTERNAL1, VehicleStatus.ARMING_STATE_ARMED
MODES = {0: 'Manual', 2: 'Position', 4: 'Hold', 10: 'Acro', 18: 'Land', 23: 'AutoNav'}
WHEELS = {10: 'FR', 11: 'FL', 12: 'RR', 13: 'RL'}    # verified 10-24 (esc_telemetry)
ERPM_TO_MS = 0.0039                                 # rover_odometry erpm_to_ms (surface speed, wheels up)
STOP_MS = 0.05             # all four below this = stopped
STOP_HOLD_S = 0.3
MOVING_MS = 0.10           # a stop is only measured if a wheel was turning faster than this at the trigger
THR_ZERO = 0.02
HOLD_S = 3.0
GAP_S = 0.15               # permit (10 Hz) / cmd_vel missing this long = lost
GROUP_S = 1.0


class StopTest(Node):
    def __init__(self, out):
        super().__init__('autonav_stop_test')
        self.out = out
        self.t0 = time.monotonic()
        self.nav = self.arm = None
        self.speed = {}            # esc_address -> (m/s, t)
        self.thr = None            # (throttle, t)
        self.permit_t = self.cmd_t = None
        self.cmd_moving = False
        self.stop = None           # the stop being measured
        self.results = []
        self.raw = csv.writer(open(f'{out}/raw.csv', 'w', newline=''))
        self.raw.writerow(['t', 'source', 'a', 'b', 'c', 'd'])
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_status, PX4_QOS)
        self.create_subscription(EscStatus, '/fmu/out/esc_status', self.on_esc, PX4_QOS)
        self.create_subscription(RoverThrottleSetpoint, '/fmu/out/rover_throttle_setpoint', self.on_thr, PX4_QOS)
        self.create_subscription(RoverSteeringSetpoint, '/fmu/out/rover_steering_setpoint', self.on_steer, PX4_QOS)
        self.create_subscription(Header, '/nav_manager/motion_permit', self.on_permit, 10)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 10)
        self.create_timer(0.02, self.tick)
        self.create_timer(2.0, self.heartbeat)

    def now(self):
        return time.monotonic() - self.t0

    def say(self, s):
        print(f'[{self.now():8.3f}] {s}', flush=True)

    # ------------------------------------------------------------------ inputs
    def on_status(self, m):
        t = self.now()
        self.raw.writerow([f'{t:.3f}', 'status', m.nav_state, m.arming_state, '', ''])
        if self.nav == NAV_AUTONAV and m.nav_state != NAV_AUTONAV:
            self.trigger(f'left_autonav:{MODES.get(m.nav_state, m.nav_state)}', t)
        if self.arm == ARMED and m.arming_state != ARMED:
            self.trigger('disarmed', t)
        if m.nav_state != self.nav or m.arming_state != self.arm:
            self.say(f'PX4 {MODES.get(m.nav_state, m.nav_state)} {"ARMED" if m.arming_state == ARMED else "disarmed"}')
        self.nav, self.arm = m.nav_state, m.arming_state

    def on_esc(self, m):
        t = self.now()
        for i, r in enumerate(m.esc[:m.esc_count]):
            if r.esc_address in WHEELS and r.timestamp != 0 and (m.esc_online_flags >> i) & 1:
                self.speed[r.esc_address] = (r.esc_rpm * ERPM_TO_MS, t)
        self.raw.writerow([f'{t:.3f}', 'esc'] + [f'{self.speed.get(a, (math.nan,))[0]:.3f}' for a in WHEELS])

    def on_thr(self, m):
        t = self.now()
        self.thr = (m.throttle_body_x, t)
        self.raw.writerow([f'{t:.3f}', 'throttle', f'{m.throttle_body_x:.4f}', '', '', ''])

    def on_steer(self, m):
        self.raw.writerow([f'{self.now():.3f}', 'steering', f'{m.normalized_steering_setpoint:.4f}', '', '', ''])

    def on_permit(self, _m):
        self.permit_t = self.now()
        self.raw.writerow([f'{self.permit_t:.3f}', 'permit', '', '', '', ''])

    def on_cmd(self, m):
        t = self.now()
        moving = abs(m.linear.x) > 1e-3 or abs(m.angular.z) > 1e-3
        if self.cmd_moving and not moving:
            self.trigger('cmd_vel_zero', t)
        self.cmd_t, self.cmd_moving = t, moving
        self.raw.writerow([f'{t:.3f}', 'cmd_vel', f'{m.linear.x:.3f}', f'{m.angular.z:.3f}', '', ''])

    # ------------------------------------------------------------------ logic
    def fresh_speeds(self, t):
        return [abs(v) for v, ts in self.speed.values() if t - ts < 0.5]

    def trigger(self, what, t):
        if self.stop and t - self.stop['t'] <= GROUP_S:
            self.stop['triggers'].append(f'{what}@{(t - self.stop["t"]) * 1000:+.0f}ms')
            return
        if self.stop:
            self.finish()
        sp = self.fresh_speeds(t)
        self.stop = {'t': t, 'triggers': [what], 'speed_at': max(sp) if sp else None,
                     'thr_at': None if self.thr is None else round(self.thr[0], 3),
                     'thr_zero_ms': None, 'stopped_ms': None, 'below_since': None, 'peak_after': 0.0,
                     'thr_1s': None}
        moving = bool(sp) and max(sp) > MOVING_MS
        self.say(f'TRIGGER {what}  wheels {"%.2f m/s" % max(sp) if sp else "NO ESC DATA"}'
                 f'{"" if moving else "  (wheels not turning -- latency not measurable)"}'
                 f'  throttle {self.stop["thr_at"]}')

    def tick(self):
        t = self.now()
        if self.permit_t is not None and t - self.permit_t > GAP_S:
            self.trigger('permit_lost', self.permit_t)
            self.permit_t = None
        if self.cmd_t is not None and t - self.cmd_t > GAP_S:
            self.trigger('cmd_vel_lost', self.cmd_t)
            self.cmd_t, self.cmd_moving = None, False
        s = self.stop
        if not s:
            return
        dt = t - s['t']
        if s['thr_zero_ms'] is None and self.thr and self.thr[1] >= s['t'] and abs(self.thr[0]) < THR_ZERO:
            s['thr_zero_ms'] = round((self.thr[1] - s['t']) * 1000)
        if 0.95 <= dt and s['thr_1s'] is None and self.thr:
            s['thr_1s'] = round(self.thr[0], 3)
        sp = self.fresh_speeds(t)
        if sp:
            s['peak_after'] = max(s['peak_after'], max(sp))
            if len(sp) == len(WHEELS) and max(sp) < STOP_MS:
                s['below_since'] = s['below_since'] if s['below_since'] is not None else t
                if s['stopped_ms'] is None and t - s['below_since'] >= STOP_HOLD_S:
                    s['stopped_ms'] = round((s['below_since'] - s['t']) * 1000)
            else:
                s['below_since'] = None
        if (s['stopped_ms'] is not None and dt > 1.2) or dt > HOLD_S:
            self.finish()

    def finish(self):
        s, self.stop = self.stop, None
        measurable = s['speed_at'] is not None and s['speed_at'] > MOVING_MS
        if not measurable:
            verdict = 'NOT MEASURABLE (wheels not turning at the trigger)'
        elif s['stopped_ms'] is None:
            verdict = f'HELD -- wheels still turning {HOLD_S:.0f} s after the trigger (FAIL)'
        else:
            verdict = f'stopped in {s["stopped_ms"]} ms'
        s['verdict'] = verdict
        self.results.append(s)
        self.say(f'RESULT {" + ".join(s["triggers"])}: {verdict} | throttle at trigger {s["thr_at"]}, '
                 f'->0 after {s["thr_zero_ms"]} ms, at +1 s {s["thr_1s"]} | wheels {s["speed_at"] and round(s["speed_at"], 2)}'
                 f' m/s, peak after {s["peak_after"]:.2f}')

    def heartbeat(self):
        t = self.now()
        sp = {WHEELS[a]: round(v, 2) for a, (v, ts) in self.speed.items() if t - ts < 0.5}
        if not sp:
            self.say('⚠️  no esc_status -- ESCs powered? (a silent esc_status makes every stop unmeasurable)')

    def summary(self):
        if self.stop:
            self.finish()
        lines = [f'AutoNav stop test {os.path.basename(self.out)}: {len(self.results)} stops']
        for i, s in enumerate(self.results, 1):
            lines.append(f'{i:2}. {" + ".join(s["triggers"]):45} {s["verdict"]:55} throttle->0 '
                         f'{s["thr_zero_ms"]} ms (at +1 s: {s["thr_1s"]})')
        with open(f'{self.out}/stops.csv', 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['t', 'triggers', 'verdict', 'speed_at_ms', 'peak_after_ms', 'throttle_at', 'throttle_zero_ms',
                        'throttle_1s', 'stopped_ms'])
            for s in self.results:
                w.writerow([f'{s["t"]:.3f}', ' + '.join(s['triggers']), s['verdict'], s['speed_at'], round(s['peak_after'], 3),
                            s['thr_at'], s['thr_zero_ms'], s['thr_1s'], s['stopped_ms']])
        return '\n'.join(lines)


def main():
    out = os.path.expanduser(f'~/rover_data/stop_test/{time.strftime("%Y%m%d_%H%M%S")}')
    os.makedirs(out, exist_ok=True)
    rclpy.init()
    n = StopTest(out)
    n.say(f'watching (read-only) -> {out}. Do the cases a-e; Ctrl-C for the summary.')
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        s = n.summary()
        print(s, flush=True)
        open(f'{out}/summary.txt', 'w').write(s + '\n')
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
