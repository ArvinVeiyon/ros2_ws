#!/usr/bin/env python3
"""Live position that starts by itself (Vinoth 2026-12-25). Runs on ROZ-NAV2 as the user service rover-loc-auto.

Waits for camera + lidar + wheels and for both Pis to agree on the time, finds which ACCEPTED map this place is, keeps the display running and says
in one word (`phase`) what is going on. loc_job.py decides whether it is display only (it can never
drive then) or, on a map accepted in G-Control and with the operator's switch, ready for a Start from G-Control. Contract: ~/pxlabs_docs/codex/outbox/2026-12-25_reply_autostart_contract_and_review.md

  candidates   accepted by the operator (test drives only warn, Vinoth 12-25), db unchanged since, image exported from it
  one          it keeps running; no match for TRY_S => 'no_map_match', still trying
  several      each is tried, last used first; one fits => it runs; two or more => 'choose_map', never a guess
  operator     loc-start <map> = only that map; loc-stop = off. Both hold until the next boot.
  last place   kept while valid. Same power-on and same wheel odometry: carried to now by the wheels, RTAB-Map looks there
               first, so a close or blocked camera view does not matter (the lidar confirms it). After a power-off the
               rover may have been carried: then it is only a `guess` for the operator to confirm (loc-here).
Files in LOC_DIR: place.json (last place), intent.json (operator), hold.json (a recording / build is about to start), auto.json (ours).
"""
import json
import math
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, HERE)
import loc_job as J  # noqa: E402

TRY_S = 90.0             # to a confirmed match: 7-50 s seen on 12-25
SEED_S = 30.0            # a right last place matched within 5 s in replays
REST_S = 120.0           # after a complete search without a match, before the next one
LOST_S = 300.0           # lost this long: maybe carried to another place, search again
STOP_AGAIN_S = 5.0       # after a refused stop
CRASHES, CRASH_WINDOW_S = 3, 600.0
PLACE = J.DIR + '/place.json'
SENSORS = ('camera', 'lidar', 'wheels')
CLOCK_S = 1.0            # wheel data is stamped by the companion: further apart than this, nothing can be matched
WAIT = {'recording_running': 'recording', 'build_running': 'building', 'rtabmap_running': 'map_tool_running',
        'nav_manager_running': 'navigation_running', 'busy': 'busy',
        'disarm_first': 'disarm_first', 'px4_unknown': 'px4_unknown'}      # refusals that pass by themselves


def load(path):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return None


def candidates(maps=None, export=None):
    """[(name, sha256, db_size, db_mtime)] of the maps that may be chosen without asking."""
    maps, export, found = maps or J.MAPS, export or J.EXPORT, []
    try:
        names = open(maps + '/.gcontrol_maps').read().split()
    except OSError:
        return found
    for n in names:
        r, meta = load(f'{maps}/{n}.reloc.json') or {}, load(f'{export}/{n}/meta.json') or {}
        try:
            st = os.stat(f'{maps}/{n}.db')
            ok = r.get('operator_accepted_utc') and r.get('mode') == 'visicp' and r.get('db_size') == st.st_size \
                and (meta['db_size'], meta['db_mtime']) == (st.st_size, int(st.st_mtime))
            if ok:
                found.append((n, meta['result']['sha256'], st.st_size, int(st.st_mtime)))
        except (OSError, KeyError, TypeError):
            continue
    return found


def missing_of(seen, off, now):
    """What the search still waits for. 12-25: ROZ-NAV2 (no battery clock) ran 24 min slow for 252 s after power-on; every
    wheel pose was refused by RTAB-Map and the search ended in a false 'no map matches'."""
    m = [k for k in SENSORS if now - seen.get(k, -1e9) > 2.0]
    return m + ['clock'] if 'wheels' not in m and abs(off) > CLOCK_S else m


def carried(place, boot, gid, odom):
    """Last confirmed map pose moved to now by the wheels, or None when they cannot tell (restarted, rebooted, silent)."""
    if not place or place.get('boot') != boot or not gid or place.get('gid') != gid or odom is None:
        return None
    (x, y, a), (ox, oy, oa) = place['pose'], place['odom']
    c, s, dx, dy = math.cos(a - oa), math.sin(a - oa), odom[0] - ox, odom[1] - oy
    p = [x + c * dx - s * dy, y + s * dx + c * dy, math.remainder(a + odom[2] - oa, math.tau)]
    return p if all(map(math.isfinite, p)) else None


class Refused(Exception):
    """The running job may not be stopped now; the text is the reason."""


class Auto:
    """The decisions. World = everything outside (io): candidates(), intent(), hold(), busy(), status(), start(m), stop()."""

    def __init__(self, io, last_map=None):
        self.io, self.last_map = io, last_map
        self.gen, self.auto = None, True
        self.now, self.ask_t, self.no_stop = 0.0, -1e9, None
        self.line = {}
        self.reset()

    def reset(self):
        self.queue, self.fits, self.map, self.t0 = None, [], None, 0.0
        self.crashes, self.gave_up, self.rest_until, self.choose = [], None, 0.0, None
        self.was_valid, self.lost_t, self.no_match = False, None, False
        self.seed, self.skip = None, False         # what this start looked for first; it did not work: search normally
        self.final, self.fail = False, None        # final = the map is settled, no more comparing

    def say(self, phase, **kw):
        self.line = {'phase': phase, 'reason': None, 'waiting_for': [], 'trying': None, 'map': None, 'sha256': None,
                     'fits': [], 'auto': self.auto, 'guess': None, 'start_from': self.seed, **kw}
        if phase in ('searching', 'no_map_match', 'waiting_sensors', 'choose_map'):
            self.line['guess'] = self.io.guess()
        return self.line

    def stop(self):
        """Stop the job, or Refused: then it still runs and nothing that was decided counts (Codex 12-26, fifth look)."""
        if self.now >= self.ask_t:
            r = self.io.stop()
            if r.get('ok'):
                return
            self.ask_t, self.no_stop = self.now + STOP_AGAIN_S, r.get('reason') or r.get('error') or 'stop_failed'
        raise Refused(self.no_stop)

    def off(self, reason):
        if self.io.status()['map']:
            self.stop()
        self.map = None
        return self.say('not_running', reason=reason)

    def order(self, c):
        return sorted(c, key=lambda m: m[0] != self.last_map)          # last used first, else as registered

    def tick(self, now, missing):
        self.now = now
        before = {k: list(v) if isinstance(v, list) else v for k, v in vars(self).items() if k not in ('ask_t', 'no_stop')}
        try:
            return self.decide(now, missing)
        except Refused as e:
            vars(self).update(before)                                  # decided again at the next tick
            st = self.io.status()
            if not st['running']:
                return self.say('not_running', reason=str(e))
            m = self.map
            if self.was_valid and m and m[0] == st['map']:
                phase = st['state'] if st['state'] in ('valid', 'estimated') else 'lost'
                return self.say(phase, reason=None if phase == 'valid' else str(e), map=m[0], sha256=m[1])
            return self.say('searching', reason=str(e), trying=st['map'])

    def decide(self, now, missing):
        it = self.io.intent()
        self.auto = it.get('mode', 'auto') == 'auto'
        if it.get('gen') != self.gen:                                  # the operator decided something new
            self.gen = it.get('gen')
            self.reset()
        if it.get('mode') == 'off':
            return self.off('operator_stop')
        hold = self.io.hold(now) or self.io.busy()
        if hold:
            self.reset()
            return self.off(hold)
        if self.gave_up:
            return self.off('gave_up: ' + self.gave_up)
        cand = self.order(self.io.candidates()) if self.auto else [tuple(it['map'])]
        if not cand:
            return self.off('no_map_saved') and self.say('no_map_saved')
        if self.choose:
            return self.say('choose_map', fits=self.choose)
        st = self.io.status()
        if st['running'] and self.map is None and any(m[0] == st['map'] for m in cand):       # ours, from before
            self.queue = [m for m in cand if m[0] == st['map']] if st['state'] == 'valid' or len(cand) == 1 else None
            if self.queue:
                self.map, self.t0, self.final = self.queue[0], now, True
        if self.map is None or not st['running']:
            return self.launch(now, missing, cand, st)
        return self.watch(now, missing, cand, st)

    def launch(self, now, missing, cand, st):
        if self.map is not None:                                       # it ran, now it does not
            self.crashes = [t for t in self.crashes if now - t < CRASH_WINDOW_S] + [now]
            if len(self.crashes) >= CRASHES:
                self.gave_up = self.fail or st['reason'] or 'stopped'
                return self.off('gave_up: ' + self.gave_up)
            if self.queue is None or self.map not in self.queue:
                self.queue = [self.map]
            self.map = None
        if missing:
            if st['map']:
                self.stop()
            return self.say('waiting_sensors', waiting_for=missing)
        if now < self.rest_until:
            return self.say('no_map_match')
        if not self.queue:
            self.queue, self.fits = list(cand), []
        self.seed, pose = None, None
        name, src, pose = (None, None, None) if self.skip else self.io.place()
        known = [m for m in cand if (m[0], m[1]) == name or (src == 'operator' and m[0] == name[0])] if name else []
        if known:                                                      # no comparing: this is where it was a moment ago
            self.queue, self.fits, self.seed = known, [], src
        m = self.queue[0]
        r = self.io.start(m, self.gen, pose if known else None)
        if not r.get('ok'):
            why = r.get('reason') or r.get('error') or 'start_failed'
            if why == 'intent_changed':
                return self.say('searching', trying=m[0])
            if why in WAIT:
                return self.say('not_running', reason=WAIT[why])
            self.map, self.fail = m, why                               # counted as a crash at the next tick
            return self.say('searching', trying=m[0], reason=why)
        self.map, self.t0, self.was_valid, self.lost_t, self.fail = m, now, False, None, None
        return self.say('no_map_match' if self.no_match else 'searching', trying=m[0])

    def watch(self, now, missing, cand, st):
        m, only = self.map, len(cand) == 1 or self.final or bool(self.seed)
        here = dict(map=m[0], sha256=m[1])
        if st['state'] == 'valid':
            if not only and (len(self.queue) > 1 or self.fits):         # compare with the others first
                return self.verdict(now, m, True)
            self.was_valid, self.lost_t, self.no_match, self.last_map = True, None, False, m[0]
            self.queue, self.fits, self.final, self.skip = [m], [], True, False
            return self.say('valid', **here)
        if self.was_valid:
            if st['state'] == 'estimated':
                return self.say('estimated', reason=st['reason'], **here)
            self.lost_t = self.lost_t or now
            if now - self.lost_t > LOST_S and len(cand) > 1:
                self.stop()
                self.reset()
                return self.say('searching')
            if missing:
                return self.say('lost', reason='sensors', waiting_for=missing, **here)
            return self.say('lost', reason=st['reason'], **here)
        if missing:                                                    # a search without all sensors proves nothing
            self.t0 = now
            return self.say('waiting_sensors', waiting_for=missing, trying=m[0])
        if now - self.t0 >= SEED_S and self.seed and len(cand) > 1:    # not there after all: compare the maps as usual
            self.stop()
            self.map, self.queue, self.seed, self.skip = None, None, None, True
            return self.say('searching')
        if now - self.t0 < TRY_S:
            return self.say('no_map_match' if self.no_match else 'searching', trying=m[0])
        if only:                                                       # nothing else to try: leave it running
            self.no_match = True
            return self.say('no_map_match', trying=m[0])
        return self.verdict(now, m, False)

    def verdict(self, now, m, fits):
        """Several candidates: note the result of this one, go to the next, decide after the last."""
        self.stop()
        self.map = None
        self.fits += [m] if fits else []
        self.queue = [x for x in self.queue if x != m]
        if self.queue:
            return self.say('no_map_match' if self.no_match else 'searching', trying=self.queue[0][0])
        if len(self.fits) > 1:
            self.choose = [x[0] for x in self.fits]
            return self.say('choose_map', fits=self.choose)
        if self.fits:
            self.queue, self.fits, self.final = list(self.fits), [], True      # the only one that fits: run it for good
            return self.say('searching', trying=self.queue[0][0])
        self.no_match, self.rest_until = True, now + REST_S
        return self.say('no_map_match')


class World:
    def __init__(self, node=None):
        self.node, self.kept, self.disk_t = node, load(PLACE), -1e9

    def gid(self):
        """Identity of the one wheel odometry publisher: another one = its zero is somewhere else."""
        p = self.node.get_publishers_info_by_topic('/odom')
        return bytes(p[0].endpoint_gid).hex() if len(p) == 1 else None

    def odom(self):
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        got, end = [], time.monotonic() + 2.0
        sub = self.node.create_subscription(Odometry, '/odom', got.append, qos_profile_sensor_data)
        while not got and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(sub)
        if not got:
            return None
        q, p = got[-1].pose.pose.orientation, got[-1].pose.pose.position
        return p.x, p.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def keep(self, now):
        """Every second while valid. To the card only every 20 s and only after a move."""
        p = (load(J.SPOOL + '/status.json') or {}).get('position') or {}
        if p.get('state') != 'valid' or not p.get('odom') or not p.get('reference_id'):
            return
        i = J.intent()
        if i.get('here') and ((J.job() or {}).get('started_t') or 0) * 1e9 < i['gen']:
            return              # a job from before the operator said where it is: its position must not outvote them
        new = {'map': p['map'], 'sha256': p['reference_id'], 'pose': [p['x'], p['y'], p['yaw']], 'odom': p['odom'],
               'boot': J.boot(), 'gid': self.gid(), 't': time.time()}
        old = load(PLACE) or {} if now - self.disk_t > 20.0 else None
        self.kept = new
        if old is not None:
            self.disk_t = now
            same = all(old.get(k) == new[k] for k in ('map', 'sha256', 'boot', 'gid'))
            if not same or math.dist(old['pose'], new['pose']) > 0.05:
                J.write(PLACE, new)

    def place(self):
        """-> ((map, sha256), 'operator' | 'last_place', pose) or (None, None, None)."""
        here = J.intent().get('here')
        k = self.kept
        if here and not (k and k.get('boot') == J.boot() and k.get('t', 0) * 1e9 > J.intent()['gen']):
            return (here['map'], None), 'operator', here['pose']
        pose = carried(k, J.boot(), self.gid(), self.odom()) if k else None
        return ((k['map'], k['sha256']), 'last_place', pose) if pose else (None, None, None)

    def guess(self):
        k = self.kept
        return {'map': k['map'], 'x': k['pose'][0], 'y': k['pose'][1], 'yaw': k['pose'][2]} if k and k.get('boot') != J.boot() else None

    candidates = staticmethod(lambda: candidates())
    intent = staticmethod(J.intent)
    hold = staticmethod(J.hold)
    busy = staticmethod(J.busy)

    @staticmethod
    def status():
        return J.report(J.job())

    @staticmethod
    def call(*args):
        try:
            p = subprocess.run([sys.executable, HERE + '/loc_job.py', *map(str, args)], capture_output=True, text=True, timeout=60)
            return json.loads(p.stdout.strip().splitlines()[-1])
        except (subprocess.TimeoutExpired, ValueError, IndexError):
            return {'ok': False, 'reason': 'loc_job_failed'}

    def start(self, m, gen, seed=None):
        return self.call('auto-start', *m, *([','.join(f'{v:.4f}' for v in seed)] if seed else []), gen)

    def stop(self):
        return self.call('auto-stop', J.intent().get('gen'))


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, LaserScan
    os.makedirs(J.DIR, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('rover_loc_auto')
    seen, subs, off = {}, [], [0.0]
    topics = (('camera', CameraInfo, '/camera/color/camera_info'), ('lidar', LaserScan, '/scan_lidar'),
              ('wheels', Odometry, '/odom'))

    def heard(k, msg):
        seen[k] = time.monotonic()
        if k == 'wheels':
            off[0] = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec * 1e-9

    def listen(on):                      # not while the position is fine: 140 messages/s in Python for nothing
        if on and not subs:
            seen.clear()
            for k, typ, topic in topics:
                subs.append(node.create_subscription(typ, topic, lambda msg, k=k: heard(k, msg),
                                                     qos_profile_sensor_data))
        elif not on and subs:
            while subs:
                node.destroy_subscription(subs.pop())
    world = World(node)
    auto = Auto(world, last_map=(load(J.DIR + '/last.json') or {}).get('map'))
    listen(True)
    since, nxt, saved, told = time.monotonic(), 0.0, auto.last_map, None
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if now < nxt:
            continue
        nxt = now + 1.0
        missing = missing_of(seen, off[0], now) if subs and now - since > 3.0 else []
        if subs and now - since <= 3.0 and not auto.line:
            continue                                                   # first look: give discovery a moment
        line = auto.tick(now, missing)
        if line['phase'] == 'valid':
            world.keep(now)
        want = line['phase'] not in ('valid', 'estimated', 'not_running', 'no_map_saved', 'choose_map')
        if want and not subs:
            since = now
        listen(want)
        J.write(J.DIR + '/auto.json', {**line, 'boot': J.boot(), 't': time.time()})
        key = [line[k] for k in ('phase', 'reason', 'waiting_for', 'trying', 'map', 'fits', 'start_from')]
        if key != told:                      # journalctl --user -u rover-loc-auto: what happened with nobody watching
            told = key
            print(f'{now:.0f} s after power-on:', *(f'{k}={line[k]}' for k in line if line[k] not in (None, [])), flush=True)
        if auto.last_map != saved:
            saved = auto.last_map
            J.write(J.DIR + '/last.json', {'map': saved})


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
