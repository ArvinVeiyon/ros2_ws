"""Nav manager core: the rules of the unified AutoNav command family, with no ROS in it.

One job at a time (a `goto` is a one-step mission). The node feeds inputs in and executes the
actions that come out; everything that decides whether the rover may move lives here, so it can be
unit-tested. Design: outbox/2026-12-24_reply_unified_design.md (WSL/Vinoth agreed 2026-12-24).

Inputs the node supplies each tick (Inputs):
  px4_autonav  PX4 nav_state == AutoNav (EXTERNAL1)       px4_armed   arming_state == ARMED
  px4_age_s    age of the last vehicle_status (inf = never)
  pose         (x, y, yaw) of base_link in `map`, or None  pose_age_s  age of map->odom / pose
  fix_age_s    age of the last AGREED match with the saved map (inf = none since RTAB-Map started)
  loc_problem  localisation.LocMonitor's verdict on the pose Nav2 uses, None = confirmed
  setup_problem  wrong map loaded, or the downstream motion permit is not enforced; None = verified
  eph          PX4 vehicle_local_position.eph (m) or None
  poll_age_s   seconds since G-Control last proved that it hears us (keep-alive, nav-watch)

Actions out (tuples): ('send_goal', x, y, yaw) · ('cancel',) · ('speed_limit', m_s)

START-SEQUENCE RULE (Vinoth, 2026-12-24; G-Control manual PXL-GC-UM-001 §6.10): arming never starts
driving, and neither does entering AutoNav. `load` only stores + validates a plan (works disarmed, no
Nav2 goal). Only `start` drives, and only with PX4 already armed AND in AutoNav AND position OK.
⛔ The companion never arms.

KEEP THE PLAN AFTER A STOP (Vinoth, 2026-12-24, like PX4 Mission mode; inbox/2026-12-24_wsl_keep_plan_after_stop.md):
every exit from AutoNav / armed, a keep-alive lapse, a position loss or a Nav2 failure STOPS the job (cancel +
zero) but KEEPS it, with its current step: state 'stopped' ('holding' for link_lost / position_recovered).
Nothing resumes by itself -- re-entering AutoNav shows 'waiting_start'; only `start` continues: it re-plans
from where the rover is to the current step's goal (a wait that was running restarts in full). The kept job is
dropped only by a new load, `cancel`, or a manager restart (`stop` = the operator's stop: same as a safety stop); the 10-min expiry applies only to a plan never
started. Each Start gets the full max_mission_s.

START GUARD (Codex R14-1, WSL 2026-12-24): G-Control's Stop and Start are separate SSH calls, so a Stop can
reach us BEFORE an older Start (Stop finds no job; the late Start then drives). `stop_seq` counts every
stop/cancel call (no-ops included) and every safety stop; `start` refuses `stale_start` when the caller's
stop_seq differs, and `plan_changed` when its plan_id is not the plan Start would drive. stop_seq starts at
a random value, so a Start from before a manager restart can never match. Opaque: compare for equality only.

LOCALISED = AN ACCEPTED MAP MATCH (Vinoth, 2026-12-24): a fresh pose is not enough. RTAB-Map publishes one on
every frame, also before its first match (Indoor_House reloc 2: 16 poses ~3.5 m off). So Start is refused
`not_localised` until several matches agree (localisation.py), and driving stops on a position jump or when
the last match is older than fix_max_age_s.

MOTION ONLY FOR AN ACCEPTED GOAL (Codex 2026-12-24, finding 6): between Start and Nav2 accepting the new goal
an older one may still be producing /cmd_vel, so motion_permitted() waits for goal_accepted().
"""

import math
import random
import uuid
from dataclasses import dataclass, field

# Reported states. 'loaded' shows as 'waiting_start' (or 'waiting_position') once PX4 is armed in AutoNav.
# 'stopped' / 'holding' keep the job for a later Start (resumable); 'aborted' (nav-cancel) and 'done' do not.
STATES = ('idle', 'loaded', 'waiting_start', 'running', 'waiting', 'waiting_position', 'holding', 'stopped',
          'aborted', 'done')
KEPT = ('stopped', 'holding')


@dataclass
class Limits:
    max_speed: float = 0.15            # m/s, first drives (12-26); 0.30 after the stop tests. autonav_mode/config/map_nav.yaml has the same
    max_mission_s: float = 600.0       # whole job
    max_wait_s: float = 600.0          # per step
    keepalive_s: float = 5.0           # no nav-status poll for this long => link_lost
    px4_stale_s: float = 1.0           # vehicle_status older => treat as left AutoNav
    pose_stale_s: float = 1.0          # localization older => waiting_position
    fix_max_age_s: float = 5.0         # last accepted map match older => not localised (Vinoth 12-24)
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
    fix_age_s: float = math.inf
    loc_problem: str = 'no_match'
    setup_problem: str = 'not_verified'
    eph: float = None
    poll_age_s: float = math.inf
    rev: str = None                    # name of the accepted map version in use (revision.ident)


@dataclass
class Plan:
    kind: str
    steps: list
    name: str = None
    plan_id: str = None
    loaded: float = 0.0
    rev: str = None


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
    plan_id: str = None
    rev: str = None
    stopped_waiting: bool = False      # stopped during a wait => the resume restarts that wait
    goal_accepted: bool = False        # Nav2 accepted the goal of the current leg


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
        self.stop_seq = random.randint(1_000_000, 999_999_999)
        self.ids = set()                            # every plan_id since this start

    def _bump(self):
        self.stop_seq += 1

    # ---------------------------------------------------------------- start conditions
    def localised(self, inp):
        """Fresh pose AND a recent agreed map match. Written so that a NaN age counts as not localised."""
        return inp.loc_problem is None and inp.pose is not None and inp.pose_age_s <= self.limits.pose_stale_s \
            and inp.fix_age_s <= self.limits.fix_max_age_s

    def _loc_reason(self, inp):
        if self.localised(inp):
            return None
        if inp.loc_problem is not None:
            return inp.loc_problem
        return 'match_too_old' if inp.pose is not None and inp.pose_age_s <= self.limits.pose_stale_s else 'pose_stale'

    def _start_refusal(self, inp):
        if inp.px4_age_s > self.limits.px4_stale_s:
            return 'px4_status_stale'
        if not inp.px4_autonav:
            return 'px4_not_in_autonav'
        if not inp.px4_armed:
            return 'not_armed'                       # the companion never arms
        if not inp.poll_age_s <= self.limits.keepalive_s:
            return 'no_link'                         # Start itself proves nothing: G-Control must be hearing us (F1)
        if inp.setup_problem is not None:
            return inp.setup_problem
        if not self.localised(inp):
            return 'not_localised'
        if inp.eph is None and self.limits.require_eph:
            return 'no_eph'
        if inp.eph is not None and inp.eph > self.limits.eph_max:
            return 'eph_too_high'
        return None

    def _active(self):
        return self.state in ('running', 'waiting', 'waiting_position')

    def confirmable_id(self):
        """A goal a Start would drive: loaded, or a stopped job. Not a finished one."""
        return self.plan.plan_id if self.plan is not None else self.job.plan_id if self.resumable() else None

    def current_id(self):
        """The goal this is about: loaded, driving, stopped or just reached. None = cancelled or nothing."""
        if self.plan is not None:
            return self.plan.plan_id
        return self.job.plan_id if self.job is not None and self.state != 'aborted' else None

    def resumable(self):
        """A stopped job is kept and the next Start continues it (unless a newer plan is loaded)."""
        return self.state in KEPT and self.job is not None and self.plan is None

    # ---------------------------------------------------------------- commands
    def load(self, kind, steps, now, name=None, plan_id=None, rev=None):
        """goto-load / mission-load: validate + store, NEVER drive. Works disarmed. While a goto runs, a
        loaded goto is the pending re-target (swapped in by the next start, without a stop). Over a stopped
        (kept) job, the new plan replaces it."""
        steps, err = parse_steps(steps, self.limits)
        if err:
            return {'ok': False, 'error': 'rejected', 'reason': err}
        if kind == 'goto' and len(steps) != 1:
            return {'ok': False, 'error': 'rejected', 'reason': 'goto takes exactly one goal'}
        if plan_id is None:
            plan_id = f'auto-{uuid.uuid4().hex[:10]}'    # always a string, never repeats across restarts
        elif not (isinstance(plan_id, str) and 1 <= len(plan_id) <= 64 and plan_id.isprintable()):
            return {'ok': False, 'error': 'rejected', 'reason': 'plan_id must be a printable string of 1-64 chars'}
        if plan_id in self.ids:                     # a Start still on its way would fit the new plan too
            return {'ok': False, 'error': 'rejected', 'reason': 'plan_id_used'}
        if self._active() and not (kind == 'goto' and self.job.kind == 'goto'):
            return {'ok': False, 'error': 'rejected', 'reason': f'a {self.job.kind} is active -- nav-cancel first'}
        self.ids.add(plan_id)
        self.plan = Plan(kind=kind, steps=steps, name=name, plan_id=plan_id, loaded=now, rev=rev)
        if not self._active():
            self.state, self.reason, self.job = 'loaded', None, None
        return {'ok': True, 'accepted': True, 'steps': len(steps), 'plan_id': plan_id}

    def start(self, now, inp, plan_id=None, stop_seq=None):
        """nav-start: the ONLY thing that makes the rover drive. A newer loaded plan wins; otherwise a
        stopped job continues at its current step. plan_id / stop_seq = the START GUARD, always needed: a Start
        without them could be an old one, held up on the link (Codex 12-25, F2)."""
        if plan_id is None or stop_seq is None:
            return {'ok': False, 'error': 'refused', 'reason': 'guard_missing'}, []
        if stop_seq != self.stop_seq:
            return {'ok': False, 'error': 'refused', 'reason': 'stale_start', 'stop_seq': self.stop_seq}, []
        effective = self.plan if self.plan is not None else (self.job if self.resumable() else None)
        if effective is not None and effective.plan_id != plan_id:
            return {'ok': False, 'error': 'refused', 'reason': 'plan_changed', 'plan_id': effective.plan_id}, []
        if effective is not None and effective.rev != inp.rev:       # made for another map version: look at it again
            return {'ok': False, 'error': 'refused', 'reason': 'map_changed'}, []
        if self.plan is None and self.resumable():
            return self._resume(now, inp)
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
        self.job = Job(kind=p.kind, steps=p.steps, name=p.name, plan_id=p.plan_id, rev=p.rev,
                       started=self.job.started if retarget else now)
        self.state, self.reason = 'running', ('retarget' if retarget else None)
        s = p.steps[0]
        return {'ok': True, 'retarget': retarget}, [('speed_limit', self.limits.max_speed),
                                                    ('send_goal', s['x'], s['y'], s['yaw'])]

    def _resume(self, now, inp):
        refusal = self._start_refusal(inp)
        if refusal:
            return {'ok': False, 'error': 'refused', 'reason': refusal}, []   # job stays kept
        j = self.job
        j.started, j.distance_remaining, j.pos_bad_since = now, None, None
        s = j.steps[j.step]
        if j.stopped_waiting:                       # at the step's goal already: restart that wait in full
            j.stopped_waiting, j.wait_until = False, now + s['wait_s']
            self.state, self.reason = 'waiting', 'resumed'
            return {'ok': True, 'resumed': True, 'step': j.step}, [('speed_limit', self.limits.max_speed)]
        j.goal_accepted = False
        self.state, self.reason = 'running', 'resumed'
        return {'ok': True, 'resumed': True, 'step': j.step}, [('speed_limit', self.limits.max_speed),
                                                               ('send_goal', s['x'], s['y'], s['yaw'])]

    def stop(self, reason='operator_stop'):
        """nav-stop (G-Control Stop, 2026-12-24): end the leg / wait now but KEEP the job, exactly like a
        safety stop (same resume rules). Idempotent; a loaded, never-started plan is left as it is. Always
        emits ('cancel',), like cancel(), so an orphaned Nav2 goal dies too."""
        self._bump()                                # every call, no-ops included (START GUARD)
        if self._active():
            self._stop('stopped', reason)
            return {'ok': True, 'stopped': True, 'step': self.job.step}, [('cancel',)]
        why = 'already_stopped' if self.state in KEPT else 'no_active_job'
        return {'ok': True, 'stopped': False, 'reason': why}, [('cancel',)]

    def cancel(self, reason='cancelled'):
        """Always emits ('cancel',): even with no active job it kills any goal Nav2 may still hold.
        Drops a loaded plan and a stopped (kept) job."""
        self._bump()                                # every call, no-ops included (START GUARD)
        was = self._active()
        if was or self.state in KEPT:
            self._end('aborted', reason)
        elif self.state == 'loaded':
            self.state, self.reason = 'idle', reason
        self.plan = None
        return {'ok': True, 'was_active': was}, [('cancel',)]

    def motion_permitted(self):
        """True only while a leg is being driven, for a goal Nav2 has accepted. The node turns this into an expiring permit that
        autonav_mode checks downstream of Nav2 -- so a dead manager or a lost cancel still stops."""
        return self.state == 'running' and self.job.goal_accepted

    # ---------------------------------------------------------------- Nav2 results
    def goal_accepted(self):
        """Nav2 accepted the CURRENT goal."""
        if self.state == 'running':
            self.job.goal_accepted = True

    def nav_feedback(self, distance_remaining):
        if self.job:
            self.job.distance_remaining = distance_remaining

    def nav_result(self, ok, now, code=None):
        """Result of the CURRENT goal (the node drops results of replaced goals)."""
        if self.state != 'running':
            return []
        if not ok:
            self._bump()
            self._stop('stopped', f'nav2_failed:{code}' if code is not None else 'nav2_failed')
            return []
        s = self.job.steps[self.job.step]
        if s['wait_s'] > 0:
            self.state, self.job.wait_until = 'waiting', now + s['wait_s']
            return []
        return self._next_step()

    def _next_step(self):
        self.job.step += 1
        self.job.distance_remaining = None
        self.job.goal_accepted = False
        if self.job.step >= len(self.job.steps):
            self._end('done', None)
            return []
        self.state = 'running'
        s = self.job.steps[self.job.step]
        return [('send_goal', s['x'], s['y'], s['yaw'])]

    def _end(self, state, reason):
        self.state, self.reason = state, reason
        if state == 'aborted':
            self.plan = None                        # nav-cancel drops everything

    def _stop(self, state, reason):
        """Stop but KEEP the job (and any pending re-target plan, which the next Start prefers)."""
        # waiting_position already recorded it on the way in (Codex 12-24, finding 7: it was lost there)
        if self.state != 'waiting_position':
            self.job.stopped_waiting = self.state == 'waiting'
        self.state, self.reason = state, reason

    # ---------------------------------------------------------------- periodic rules
    def tick(self, now, inp):
        """Safety rules, in priority order. Every exit cancels the Nav2 goal and keeps the job; nothing
        resumes without a Start."""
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
        if inp.setup_problem is not None:
            return self._abort(inp.setup_problem)
        if self.job.rev != inp.rev:
            return self._abort('map_changed')           # another version was accepted meanwhile
        if inp.poll_age_s > self.limits.keepalive_s:
            return self._abort('link_lost', state='holding')
        if now - self.job.started > self.limits.max_mission_s:
            return self._abort('max_mission_time')
        pos_bad = (not self.localised(inp)
                   or (inp.eph is None and self.limits.require_eph)
                   or (inp.eph is not None and inp.eph > self.limits.eph_max))
        if pos_bad:
            if self.state != 'waiting_position':
                self._bump()                        # driving ends here too
                self.job.stopped_waiting = self.state == 'waiting'
                self.state, self.reason, self.job.pos_bad_since = 'waiting_position', 'position_bad', now
                return [('cancel',)]
            if now - self.job.pos_bad_since > self.limits.position_wait_max_s:
                return self._abort('position_lost')       # nav-start stays refused until position is back
            return []
        if self.state == 'waiting_position':
            # Position is back. Do NOT drive on by itself -- hold (job kept) until the operator presses Start.
            self._bump()
            self._stop('holding', 'position_recovered')
            return []
        if self.state == 'waiting' and now >= self.job.wait_until:
            return self._next_step()
        return []

    def _abort(self, reason, state='stopped'):
        """Safety stop: cancel the Nav2 goal, keep the job for a later Start."""
        self._bump()
        self._stop(state, reason)
        return [('cancel',)]

    # ---------------------------------------------------------------- status
    def status(self, now):
        j, inp = self.job, self.last
        state = self.state
        if state in ('loaded',) + KEPT and inp.px4_autonav and inp.px4_armed:     # Start would drive
            state = 'waiting_position' if self._start_refusal(inp) in ('not_localised', 'no_eph', 'eph_too_high') \
                else 'waiting_start'
        st = {'state': state, 'reason': self.reason, 'map': self.map_name,
              'pos_source': 'map' if self.localised(inp) else 'none',
              'localised': self.localised(inp), 'loc_reason': self._loc_reason(inp),
              'setup_problem': inp.setup_problem,
              'last_fix_age_s': round(inp.fix_age_s, 1) if math.isfinite(inp.fix_age_s) else None,
              'pose': None if inp.pose is None else {'x': round(inp.pose[0], 3), 'y': round(inp.pose[1], 3),
                                                     'yaw': round(inp.pose[2], 4)},
              'eph': None if inp.eph is None else round(inp.eph, 2), 'origin_id': None,
              'px4': {'autonav': inp.px4_autonav, 'armed': inp.px4_armed},
              'limits': {'max_speed': self.limits.max_speed, 'max_mission_s': self.limits.max_mission_s,
                         'max_wait_s': self.limits.max_wait_s, 'keepalive_s': self.limits.keepalive_s,
                         'eph_max': self.limits.eph_max, 'fix_max_age_s': self.limits.fix_max_age_s}}
        # plan_loaded: Start has something to drive. resumable: Start = continue the stopped job (G-Control
        # shows "Start = continue"); job.step is the step it continues at.
        st['plan_loaded'] = self.plan is not None or self.resumable()
        st['resumable'] = self.resumable()
        st['stop_seq'] = self.stop_seq             # START GUARD: send back with nav-start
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
                         'elapsed_s': round(now - j.started, 1),
                         'resume': None if not self.resumable() else
                         ('restart_wait' if j.stopped_waiting else 'replan_to_goal')}
        return st
