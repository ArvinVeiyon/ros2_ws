"""Nav manager core: the rules of the unified AutoNav command family, with no ROS in it.

One job at a time (a `goto` is a one-step mission). The node feeds inputs in and executes the
actions that come out; everything that decides whether the rover may move lives here, so it can be
unit-tested. Design: outbox/2026-12-24_reply_unified_design.md (WSL/Vinoth agreed 2026-12-24).

Inputs the node supplies each tick (Inputs):
  px4_autonav  PX4 nav_state == AutoNav (EXTERNAL1)       px4_armed   arming_state == ARMED
  px4_age_s    age of the last vehicle_status (inf = never)
  pose         (x, y, yaw) of base_link in `map`, or None  pose_age_s  age of map->odom / pose
  eph          PX4 vehicle_local_position.eph (m) or None
  poll_age_s   seconds since G-Control last polled nav-status (keep-alive)

Actions out (tuples): ('send_goal', x, y, yaw) · ('cancel',) · ('speed_limit', m_s)

⛔ The companion never arms. A job only STARTS while PX4 is already in AutoNav and armed, and
every exit from that state ends the job (cancel + zero) -- it never resumes by itself.
"""

import math
from dataclasses import dataclass, field

STATES = ('idle', 'running', 'waiting', 'waiting_position', 'holding', 'aborted', 'done')


@dataclass
class Limits:
    max_speed: float = 0.30            # m/s, indoor (WSL proposal, Vinoth to confirm); <= Nav2's 0.35
    max_mission_s: float = 600.0       # whole job
    max_wait_s: float = 600.0          # per step
    keepalive_s: float = 5.0           # no nav-status poll for this long => link_lost
    px4_stale_s: float = 1.0           # vehicle_status older => treat as left AutoNav
    pose_stale_s: float = 1.0          # localization older => waiting_position
    eph_max: float = 3.0               # m; PX4 itself refuses AutoNav at COM_POS_FS_EPH 5
    position_wait_max_s: float = 30.0  # waiting_position longer => aborted position_lost
    max_steps: int = 100


@dataclass
class Inputs:
    px4_autonav: bool = False
    px4_armed: bool = False
    px4_age_s: float = math.inf
    pose: tuple = None
    pose_age_s: float = math.inf
    eph: float = None
    poll_age_s: float = 0.0


@dataclass
class Job:
    kind: str                          # 'goto' | 'mission'
    steps: list                        # [{'x','y','yaw'|None,'wait_s','place'|None}]
    name: str = None
    step: int = 0
    started: float = 0.0
    wait_until: float = None
    pos_bad_since: float = None
    distance_remaining: float = None


def finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) and abs(v) < 1e6


def parse_steps(steps, limits):
    """-> (steps, None) or (None, error). Each step: x, y in map metres, yaw rad or None, wait_s."""
    if not isinstance(steps, list) or not 1 <= len(steps) <= limits.max_steps:
        return None, f'need 1-{limits.max_steps} steps'
    out = []
    for i, s in enumerate(steps):
        if not isinstance(s, dict) or not (finite(s.get('x')) and finite(s.get('y'))):
            return None, f'step {i}: x/y must be finite numbers (map metres)'
        yaw = s.get('yaw')
        if not (yaw is None or finite(yaw)):
            return None, f'step {i}: yaw must be a number (rad) or null'
        w = s.get('wait_s', 0)
        if not (finite(w) and 0 <= w <= limits.max_wait_s):
            return None, f'step {i}: wait_s must be 0-{limits.max_wait_s:g}'
        out.append({'x': float(s['x']), 'y': float(s['y']), 'yaw': None if yaw is None else float(yaw),
                    'wait_s': float(w), 'place': s.get('place')})
    return out, None


class NavCore:
    def __init__(self, limits=None, map_name=None):
        self.limits = limits or Limits()
        self.map_name = map_name              # the saved map Nav2 loaded; goals are in ITS frame
        self.state = 'idle'
        self.reason = None
        self.job = None
        self.last = Inputs()

    # ---------------------------------------------------------------- start conditions
    def _start_refusal(self, inp):
        if inp.px4_age_s > self.limits.px4_stale_s:
            return 'px4_status_stale'
        if not inp.px4_autonav:
            return 'px4_not_in_autonav'
        if not inp.px4_armed:
            return 'not_armed'                       # the companion never arms
        if inp.pose is None or inp.pose_age_s > self.limits.pose_stale_s:
            return 'not_localised'
        if inp.eph is not None and inp.eph > self.limits.eph_max:
            return 'eph_too_high'
        return None

    def _active(self):
        return self.state in ('running', 'waiting', 'waiting_position')

    # ---------------------------------------------------------------- commands
    def start(self, kind, steps, now, inp, name=None):
        """goto / mission-start. A running goto may be REPLACED by a new goto (live re-target)
        without a stop; anything else while active is refused (cancel first)."""
        steps, err = parse_steps(steps, self.limits)
        if err:
            return {'ok': False, 'error': err}, []
        if kind == 'goto' and len(steps) != 1:
            return {'ok': False, 'error': 'goto takes exactly one goal'}, []
        retarget = kind == 'goto' and self._active() and self.job and self.job.kind == 'goto'
        if self._active() and not retarget:
            return {'ok': False, 'error': f'a {self.job.kind} is active -- nav-cancel first'}, []
        refusal = self._start_refusal(inp)
        if refusal:
            return {'ok': False, 'error': 'refused', 'reason': refusal}, []
        started = self.job.started if retarget else now
        self.job = Job(kind=kind, steps=steps, name=name, started=started)
        self.state, self.reason = 'running', ('retarget' if retarget else None)
        s = steps[0]
        return {'ok': True, 'retarget': retarget}, [('speed_limit', self.limits.max_speed),
                                                    ('send_goal', s['x'], s['y'], s['yaw'])]

    def cancel(self, reason='cancelled'):
        if not self._active():
            return {'ok': True, 'was_active': False}, []
        self._end('aborted', reason)
        return {'ok': True, 'was_active': True}, [('cancel',)]

    # ---------------------------------------------------------------- Nav2 results
    def nav_feedback(self, distance_remaining):
        if self.job:
            self.job.distance_remaining = distance_remaining

    def nav_result(self, ok, now, code=None):
        """Result of the CURRENT goal (the node drops results of replaced goals)."""
        if self.state != 'running':
            return []
        if not ok:
            self._end('aborted', f'nav2_failed:{code}' if code is not None else 'nav2_failed')
            return []
        s = self.job.steps[self.job.step]
        if s['wait_s'] > 0:
            self.state, self.job.wait_until = 'waiting', now + s['wait_s']
            return []
        return self._next_step()

    def _next_step(self):
        self.job.step += 1
        self.job.distance_remaining = None
        if self.job.step >= len(self.job.steps):
            self._end('done', None)
            return []
        self.state = 'running'
        s = self.job.steps[self.job.step]
        return [('send_goal', s['x'], s['y'], s['yaw'])]

    def _end(self, state, reason):
        self.state, self.reason = state, reason

    # ---------------------------------------------------------------- periodic rules
    def tick(self, now, inp):
        """Safety rules, in priority order. Every exit cancels the Nav2 goal; nothing resumes."""
        self.last = inp
        if not self._active():
            return []
        if inp.px4_age_s > self.limits.px4_stale_s:
            return self._abort('px4_status_stale')
        if not inp.px4_autonav:
            return self._abort('px4_left_autonav')
        if not inp.px4_armed:
            return self._abort('disarmed')
        if inp.poll_age_s > self.limits.keepalive_s:
            self._end('holding', 'link_lost')
            return [('cancel',)]
        if now - self.job.started > self.limits.max_mission_s:
            return self._abort('max_mission_time')
        pos_bad = (inp.pose is None or inp.pose_age_s > self.limits.pose_stale_s
                   or (inp.eph is not None and inp.eph > self.limits.eph_max))
        if pos_bad:
            if self.state != 'waiting_position':
                self.state, self.reason, self.job.pos_bad_since = 'waiting_position', 'position_bad', now
                return [('cancel',)]
            if now - self.job.pos_bad_since > self.limits.position_wait_max_s:
                return self._abort('position_lost')
            return []
        if self.state == 'waiting_position':
            # Position is back. Safe default: do NOT drive on by itself -- hold until G-Control
            # sends a new goal (operator decides). Policy may change once Vinoth picks (a)/(b).
            self._end('holding', 'position_recovered')
            return []
        if self.state == 'waiting' and now >= self.job.wait_until:
            return self._next_step()
        return []

    def _abort(self, reason):
        self._end('aborted', reason)
        return [('cancel',)]

    # ---------------------------------------------------------------- status
    def status(self, now):
        j, inp = self.job, self.last
        st = {'state': self.state, 'reason': self.reason, 'map': self.map_name,
              'pos_source': 'map' if inp.pose is not None and inp.pose_age_s <= self.limits.pose_stale_s else 'none',
              'pose': None if inp.pose is None else {'x': round(inp.pose[0], 3), 'y': round(inp.pose[1], 3),
                                                     'yaw': round(inp.pose[2], 4)},
              'eph': None if inp.eph is None else round(inp.eph, 2), 'origin_id': None,
              'px4': {'autonav': inp.px4_autonav, 'armed': inp.px4_armed},
              'limits': {'max_speed': self.limits.max_speed, 'max_mission_s': self.limits.max_mission_s,
                         'max_wait_s': self.limits.max_wait_s, 'keepalive_s': self.limits.keepalive_s,
                         'eph_max': self.limits.eph_max}}
        if j:
            s = j.steps[min(j.step, len(j.steps) - 1)]
            st['job'] = {'kind': j.kind, 'name': j.name, 'step': j.step, 'steps': len(j.steps),
                         'goal': {k: s[k] for k in ('x', 'y', 'yaw', 'place')},
                         'distance_remaining': None if j.distance_remaining is None else round(j.distance_remaining, 2),
                         'wait_left_s': round(max(0.0, j.wait_until - now), 1) if self.state == 'waiting' else None,
                         'elapsed_s': round(now - j.started, 1)}
        return st
