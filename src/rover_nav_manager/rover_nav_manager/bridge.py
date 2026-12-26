"""When may the position bridge (rover_ekf_bridge on the companion) feed the wheel speed to PX4? Pure logic, no ROS.

Without it PX4 refuses AutoNav indoors when armed. With the wheels in the air it makes the motors swing, and nothing on the rover can
prove the floor, so the operator says it, for every loaded goal (Vinoth 12-25: it must work without Claude).

  confirm()  "Terra is on the floor" for ONE plan, only disarmed. Gives an id; the bridge never uses an id twice after a fault.
  update()   -> (request for the bridge, line for G-Control). The request is `on` while the confirmation holds. It ends:
             cancelled / another goal while disarmed, AFTER_DISARM_S after a disarm, UNUSED_S without arming, PX4 silent, slip.
             A goal loaded while armed runs on the word given for this arming; after the disarm it needs its own.
             While armed the bridge itself keeps sending whatever this says (gate.hpp).
  Slip       the wheels turn and the map says the rover stands: request `fault`, PX4 disarms.

Line: state off | getting_ready | ready_to_arm | in_use, reason, needs_floor (show the button), plan_id to confirm.
"""
import math
import time
import uuid
from collections import deque

AFTER_DISARM_S = 60.0
UNUSED_S = 600.0
PX4_LOST_S = 5.0
BRIDGE_STALE_S = 3.0
FAULTS = ('wheels_swing', 'wheels_slip', 'wheel_data_lost', 'px4_silent')


class Slip:
    """Accepted map matches against the wheels. In the air the lidar keeps matching the same place."""
    WINDOW_S, MIN_S, MIN_N, WHEELS_M, STANDS_M = 5.0, 1.5, 4, 0.40, 0.10

    def __init__(self):
        self.rows = deque()

    def add(self, stamp, pose, odom):
        if not all(math.isfinite(v) for v in (*pose, *odom)):
            return False
        if self.rows and stamp <= self.rows[-1][0]:
            return False
        self.rows.append((stamp, pose[:2], odom[:2]))
        while stamp - self.rows[0][0] > self.WINDOW_S:
            self.rows.popleft()
        a = self.rows[0]
        if len(self.rows) < self.MIN_N or stamp - a[0] < self.MIN_S:
            return False
        # The furthest any match in the window is from the first one: standing means ALL of them are close.
        return math.dist(a[2], odom[:2]) >= self.WHEELS_M and max(math.dist(a[1], r[1]) for r in self.rows) <= self.STANDS_M

    def clear(self):
        self.rows.clear()


class BridgeControl:
    def __init__(self, eph_max=3.0, clock=time.time):
        self.clock = clock
        self.eph_max = eph_max
        self.id = self.plan_id = None
        self.t = 0.0
        self.was_armed = False           # since the confirmation
        self.disarmed_t = None
        self.why = None                  # why the last confirmation ended
        self.slip = None                 # id that slipped, until the bridge has stopped
        self.last_plan = None
        self.cancelled = False           # set by the node on nav-cancel
        self.last_fault = None           # the last safety stop, shown until the next confirmation
        self.stop_id = None

    def confirm(self, now, plan_id, current, armed, px4_age, placed, gps=False):
        """-> None or why not. current: the loaded plan or a stopped job, NOT a finished one."""
        if not px4_age <= 1.0:
            return 'px4_status_stale'
        if armed:
            return 'disarm_first'
        if current is None:
            return 'no_plan_loaded'
        if plan_id != current:
            return 'plan_changed'
        if not placed:
            return 'position_not_valid'
        if gps is not False:
            return 'gps_active' if gps else 'gps_unknown'      # outdoors PX4 has its own speed: the wheels stay out of it
        if self.id is None or self.plan_id != current or self.cancelled:       # pressed twice = the same word
            self.id = uuid.uuid4().hex[:8]
        self.plan_id, self.t, self.cancelled = current, now, False
        self.was_armed, self.disarmed_t, self.why = False, None, None
        self.last_fault = None
        return None

    def start_problem(self, bridge, bridge_age=0.0, gps=False, fused=False, vel_ok=False, indoor=True):
        """Start: PX4 must drive on a speed that somebody vouches for. indoor (default, every saved map): ALWAYS the wheels on this
        confirmation; GPS reception in the house vouches for nothing and is refused (Codex 12-26). indoor=False: outdoors that is GPS; else the wheels, on THIS confirmation, and PX4 must
        say itself that it uses them (Codex 12-26: a missing bridge let Start through). A bridge that sends on nobody's word (re-armed before it had
        ended, or this program restarted) is refused outdoors too; its LAST word counts however old: silence is no sign that it has ended."""
        b = bridge or {}
        if b.get('sending') and (self.id is None or b.get('id') != self.id):
            return 'floor_not_confirmed'
        if gps:
            return 'gps_active' if indoor else None
        if gps is None:
            return 'gps_unknown'
        if not bridge or not bridge_age <= BRIDGE_STALE_S:
            return 'bridge_not_running'
        if not b.get('sending'):
            return 'floor_not_confirmed'
        if b.get('reason'):
            return b['reason']
        return None if fused and vel_ok else 'wheel_speed_not_used'

    def end(self, why):
        self.id, self.why = None, why
        if why in FAULTS and not self.last_fault:
            self.last_fault = {'reason': why, 'stamp_utc': round(self.clock(), 1), 'speed': None}

    def stopped(self, stop):
        """autonav_mode made a safety stop (/autonav_mode/safety_stop, repeated for 5 s): the word is used up, whatever the reason was."""
        if not isinstance(stop, dict) or not isinstance(stop.get('reason'), str) or stop.get('id') == self.stop_id:
            return
        v = stop.get('speed')
        self.stop_id = stop.get('id')
        self.end(stop['reason'])
        self.last_fault = {'reason': stop['reason'], 'stamp_utc': round(self.clock(), 1),
                           'speed': v if isinstance(v, (int, float)) and math.isfinite(v) else None}

    def update(self, now, current, armed, px4_age, placed, slipping, bridge, bridge_age, vel_ok, eph, ask=None, gps=False):
        """ask: what confirm() would take now. current: id of the loaded plan or kept job. bridge: its last state {'id','sending','reason'} or None."""
        b = bridge if bridge and bridge_age <= BRIDGE_STALE_S else None
        sending = bool(b and b.get('sending'))
        begun = sending and b.get('id') == self.id             # on THIS confirmation, not still on an older one
        if current != self.last_plan:                          # what ended an older goal says nothing about this one
            self.last_plan = current
            if self.id is None:
                self.why = None
        if armed and slipping and sending:
            self.slip = b.get('id')                            # the one in use, whoever asked for it
            self.end('wheels_slip')
        if self.id:
            if px4_age > PX4_LOST_S:
                self.end('px4_status_stale')
            elif armed:
                self.was_armed, self.disarmed_t = True, None
                if b and b.get('id') == self.id and b.get('reason') in FAULTS:
                    self.end(b['reason'])
            elif b and b.get('id') == self.id and b.get('reason') in FAULTS:
                self.end(b['reason'])
            elif not begun and gps is not False:             # came up between the word and the first speed
                self.end('gps_active' if gps else 'gps_unknown')
            elif current != self.plan_id or self.cancelled:
                self.end(None)
            elif self.was_armed:
                self.disarmed_t = self.disarmed_t or now
                if now - self.disarmed_t > AFTER_DISARM_S:
                    self.end('disarmed')
            elif now - self.t > UNUSED_S:
                self.end('not_used')
        if self.slip and not sending:
            self.slip = None
        # The map position is needed to BEGIN; losing it later does not take the speed away.
        if self.slip:
            request = f'fault:{self.slip}'
        elif self.id and (placed or begun or armed):
            request = f'on:{self.id}'
        else:
            request = f'off:{self.id or ""}'
        return request, self.line(current, armed, px4_age, placed, b, sending, vel_ok, eph, ask)

    def line(self, current, armed, px4_age, placed, b, sending, vel_ok, eph, ask):
        ready = sending and (armed or b.get('id') == self.id) and vel_ok and eph is not None and eph <= self.eph_max
        needs = self.id is None and ask is not None and not armed and placed and px4_age <= 1.0
        if b is None:
            state, why = 'off', 'bridge_not_running'
        elif sending and b.get('reason'):
            state, why = 'off', b['reason']                    # a fault: PX4 is being disarmed
        elif ready:
            state, why = ('in_use' if armed else 'ready_to_arm'), None
        elif sending and (armed or self.id):
            state, why = 'getting_ready', 'uncertainty_too_high' if vel_ok and eph is not None and eph > self.eph_max else 'waiting_for_px4'
        elif self.id:
            state, why = 'getting_ready', 'position_not_valid' if not placed else (None if b.get('reason') in FAULTS else b.get('reason')) or 'waiting_for_bridge'
        elif self.why:
            state, why = 'off', self.why
        elif ask is None and not armed:
            state, why = 'off', 'no_plan_loaded'
        elif armed:
            state, why = 'off', 'disarm_first'
        else:
            state, why = 'off', 'confirm_floor' if placed else 'position_not_valid'
        return {'state': state, 'reason': why, 'needs_floor': needs, 'plan_id': ask}
