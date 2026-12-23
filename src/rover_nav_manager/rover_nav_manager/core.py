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

START-SEQUENCE RULE (Vinoth, 2026-12-24; G-Control manual PXL-GC-UM-001 §6.10): arming never starts
driving, and neither does entering AutoNav. `load` only stores + validates a plan (works disarmed, no
Nav2 goal). Only `start` drives, and only with PX4 already armed AND in AutoNav AND position OK.
⛔ The companion never arms. Every exit from AutoNav / armed ends the job (cancel + zero) and drops
the plan -- re-entering AutoNav needs a new load + Start.
"""

import math
from dataclasses import dataclass, field

# Reported states. 'loaded' shows as 'waiting_start' (or 'waiting_position') once PX4 is armed in AutoNav.
STATES = ('idle', 'loaded', 'waiting_start', 'running', 'waiting', 'waiting_position', 'holding', 'aborted', 'done')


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
    require_eph: bool = True           # no (fresh) eph => not localised enough (Codex 12-24: fail closed)
    plan_ttl_s: float = 600.0          # a loaded plan expires if not started (WSL proposal: 10 min)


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
class Plan:
    kind: str
    steps: list
    name: str = None
    plan_id: str = None
    loaded: float = 0.0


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
        self.plan = None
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
        if inp.eph is None and self.limits.require_eph:
            return 'no_eph'
        if inp.eph is not None and inp.eph > self.limits.eph_max:
            return 'eph_too_high'
        return None

    def _active(self):
        return self.state in ('running', 'waiting', 'waiting_position')

    # ---------------------------------------------------------------- commands
    def load(self, kind, steps, now, name=None, plan_id=None):
        """goto-load / mission-load: validate + store, NEVER drive. Works disarmed. While a goto runs, a
        loaded goto is the pending re-target (swapped in by the next start, without a stop)."""
        steps, err = parse_steps(steps, self.limits)
        if err:
            return {'ok': False, 'error': 'rejected', 'reason': err}
        if kind == 'goto' and len(steps) != 1:
            return {'ok': False, 'error': 'rejected', 'reason': 'goto takes exactly one goal'}
        if self._active() and not (kind == 'goto' and self.job.kind == 'goto'):
            return {'ok': False, 'error': 'rejected', 'reason': f'a {self.job.kind} is active -- nav-cancel first'}
        self.plan = Plan(kind=kind, steps=steps, name=name, plan_id=plan_id, loaded=now)
        if not self._active():
            self.state, self.reason, self.job = 'loaded', None, None
        return {'ok': True, 'accepted': True, 'steps': len(steps)}

    def start(self, now, inp):
        """nav-start: the ONLY thing that makes the rover drive."""
        if self.plan is None:
            return {'ok': False, 'error': 'refused', 'reason': 'no_plan_loaded'}, []
        if now - self.plan.loaded > self.limits.plan_ttl_s:
            self.plan = None
            if not self._active():
                self.state, self.reason = 'idle', 'plan_expired'
            return {'ok': False, 'error': 'refused', 'reason': 'plan_expired'}, []
        retarget = self._active()                   # load() only allows goto-over-goto here
        refusal = self._start_refusal(inp)
        if refusal:
            return {'ok': False, 'error': 'refused', 'reason': refusal}, []
        p, self.plan = self.plan, None
        self.job = Job(kind=p.kind, steps=p.steps, name=p.name, started=self.job.started if retarget else now)
        self.job.plan_id = p.plan_id
        self.state, self.reason = 'running', ('retarget' if retarget else None)
        s = p.steps[0]
        return {'ok': True, 'retarget': retarget}, [('speed_limit', self.limits.max_speed),
                                                    ('send_goal', s['x'], s['y'], s['yaw'])]

    def cancel(self, reason='cancelled'):
        """Always emits ('cancel',): even with no active job it kills any goal Nav2 may still hold.
        Also drops a loaded plan."""
        was = self._active()
        if was:
            self._end('aborted', reason)
        elif self.state == 'loaded':
            self.state, self.reason = 'idle', reason
        self.plan = None
        return {'ok': True, 'was_active': was}, [('cancel',)]

    def motion_permitted(self):
        """True only while a leg is being driven. The node turns this into an expiring permit that
        autonav_mode checks downstream of Nav2 -- so a dead manager or a lost cancel still stops."""
        return self.state == 'running'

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
        if state in ('aborted', 'holding'):
            self.plan = None                        # any exit drops a pending plan too: new load + Start

    # ---------------------------------------------------------------- periodic rules
    def tick(self, now, inp):
        """Safety rules, in priority order. Every exit cancels the Nav2 goal; nothing resumes."""
        self.last = inp
        if self.state == 'loaded' and now - self.plan.loaded > self.limits.plan_ttl_s:
            self.plan, self.state, self.reason = None, 'idle', 'plan_expired'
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
                   or (inp.eph is None and self.limits.require_eph)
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
        state = self.state
        if state == 'loaded' and inp.px4_autonav and inp.px4_armed:
            state = 'waiting_position' if self._start_refusal(inp) in ('not_localised', 'no_eph', 'eph_too_high') \
                else 'waiting_start'
        st = {'state': state, 'reason': self.reason, 'map': self.map_name,
              'pos_source': 'map' if inp.pose is not None and inp.pose_age_s <= self.limits.pose_stale_s else 'none',
              'pose': None if inp.pose is None else {'x': round(inp.pose[0], 3), 'y': round(inp.pose[1], 3),
                                                     'yaw': round(inp.pose[2], 4)},
              'eph': None if inp.eph is None else round(inp.eph, 2), 'origin_id': None,
              'px4': {'autonav': inp.px4_autonav, 'armed': inp.px4_armed},
              'limits': {'max_speed': self.limits.max_speed, 'max_mission_s': self.limits.max_mission_s,
                         'max_wait_s': self.limits.max_wait_s, 'keepalive_s': self.limits.keepalive_s,
                         'eph_max': self.limits.eph_max}}
        p = self.plan
        st['plan'] = None if p is None else {'kind': p.kind, 'name': p.name, 'plan_id': p.plan_id, 'steps': len(p.steps),
                                             'expires_in_s': round(max(0.0, p.loaded + self.limits.plan_ttl_s - now), 0),
                                             'start_refusal': self._start_refusal(inp)}
        if j:
            s = j.steps[min(j.step, len(j.steps) - 1)]
            st['job'] = {'kind': j.kind, 'name': j.name, 'plan_id': getattr(j, 'plan_id', None),
                         'step': j.step, 'steps': len(j.steps),
                         'goal': {k: s[k] for k in ('x', 'y', 'yaw', 'place')},
                         'distance_remaining': None if j.distance_remaining is None else round(j.distance_remaining, 2),
                         'wait_left_s': round(max(0.0, j.wait_until - now), 1) if self.state == 'waiting' else None,
                         'elapsed_s': round(now - j.started, 1)}
        return st
