#!/usr/bin/env python3
"""rover-map loc-start / loc-stop / loc-status, the ROZ-NAV2 half (called over SSH by codex-work rover_map.py).

    loc_job.py start <map> <sha256 of its PNG> <db size> <db mtime> | stop | status       ONE JSON line on stdout
    loc_job.py here <map> <x> <y> <yaw>              the operator says where the rover stands; the lidar still has to agree
    loc_job.py hold recording|building | release     make room for a recording / build; back by itself afterwards
    loc_job.py auto-start <map ...> <gen> | auto-stop <gen>      only for loc_auto.py: refused if the operator
                                                                 decided something else meanwhile

Position on a saved map WITHOUT AutoNav: RTAB-Map in localisation mode on a COPY of the map + rover_nav_manager,
which judges the matches (its `position` line goes out through `rover-map live`). It cannot drive: the
manager runs with display_only (no goal, no motion permit, every Start refused).
Driving: only if the file DRIVE exists (the operator's yes to the installation) AND the map has G-Control's Accept record for exactly these
files. Then Nav2 runs too and the manager takes a Start from G-Control; its own checks stay. No file = display, as before.
loc_auto.py starts it at boot; `start` and `stop` are the operator's and win until the next boot.
RTAB-Map's own /map is moved aside: /map belongs to Nav2's map_server.
Job files: LOC_DIR/job.json (pids + kernel start times, so a reused pid is never taken for ours) and logs.
"""
import fcntl
import hashlib
import json
import math
import os
import re
import shutil
import signal
import sqlite3
import subprocess
import sys
import time

HOME = os.path.expanduser('~')
DIR = os.environ.get('LOC_DIR', HOME + '/.cache/rover_loc')
SPOOL = os.environ.get('NAV_SPOOL', HOME + '/.nav_manager')
MAPS, EXPORT = HOME + '/rover_data/maps', HOME + '/map_export'
WS = os.environ.get('LOC_WS', HOME + '/ros2_ws')
CFG = WS + '/src/rover_nav2/config'
SIM = os.environ.get('LOC_SIM_TIME', 'false')          # true only for replays
JOB = DIR + '/job.json'
INTENT, HOLD, AUTO = DIR + '/intent.json', DIR + '/hold.json', DIR + '/auto.json'
DRIVE = os.environ.get('LOC_DRIVE', HOME + '/.config/rover_autonav/drive')
HOLD_S = 60.0                      # a hold ends by itself: the recorder / build must be running by then
AUTO_FRESH_S = 45.0                # loc_auto writes every second, but a start or stop can take it this long
LOC_KEYS = ('phase', 'waiting_for', 'trying', 'sha256', 'fits', 'auto', 'guess', 'start_from')


def say(code, **kw):
    print(json.dumps(kw, separators=(',', ':')))
    sys.exit(code)


def write(path, obj):
    with open(path + '.tmp', 'w') as f:
        json.dump(obj, f)
    os.replace(path + '.tmp', path)


def read(path):
    try:
        return json.load(open(path))
    except (OSError, ValueError):
        return {}


def boot():
    return open('/proc/sys/kernel/random/boot_id').read().strip()


def intent():
    """What the operator asked for since this boot: {} = nothing, so automatic."""
    i = read(INTENT)
    return i if i.get('boot') == boot() else {}


def hold(now=None):
    h = read(HOLD)
    return h.get('reason') if h.get('boot') == boot() and 0 <= time.time() - h.get('t', 0) < HOLD_S else None


def may_drive(name, db_sha):
    """Nav2 on this map: the operator's switch is there and G-Control's Accept covers exactly these files. -> (bool, why not)"""
    if not os.path.exists(DRIVE):
        return False, 'display_only'
    sys.path.insert(0, WS + '/src/rover_nav_manager')
    from rover_nav_manager import revision
    e = revision.exported(f'{EXPORT}/{name}', name)
    why = revision.problem(read(f'{MAPS}/{name}.reloc.json').get('accepted_revision'), db_sha256=db_sha, **e)
    if why:
        return False, why
    return True, None


def accept_outdated(j):
    """The running job was started before the Accept (or the switch) that is there now: only a restart brings it in.
    Never while the rover is armed or driving, and not when we cannot tell."""
    drive, _ = may_drive(j['map'], j.get('db_sha256'))
    if not drive:                                      # nothing to gain from a restart; the manager refuses by itself
        return False
    if j.get('drive') and j.get('rev') == read(f'{MAPS}/{j["map"]}.reloc.json').get('accepted_revision'):
        return False
    s = read(SPOOL + '/status.json')
    fresh = -0.5 <= time.time() - s.get('stamp_utc', 0) < 2 and s.get('stamp_utc', 0) >= j.get('started_t', 0)
    return fresh and s.get('px4_disarmed') is True and s.get('state') not in ('running', 'waiting', 'waiting_position')


PX4_ASK = """
import rclpy, time
from px4_msgs.msg import VehicleStatus
from rclpy.qos import qos_profile_sensor_data
rclpy.init(); n = rclpy.create_node('loc_job_px4'); got = []
n.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', got.append, qos_profile_sensor_data)
end = time.monotonic() + 4
while not got and time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.2)
if got: print('PX4', got[-1].arming_state, got[-1].nav_state)
"""


def px4_says():
    """(arming_state, nav_state) from PX4 itself, or None. ~2 s, so only when the manager cannot tell."""
    cmd = os.environ.get('LOC_PX4') or f"source /opt/ros/jazzy/setup.bash; source {WS}/install/setup.bash; exec python3 -c \"$PX4_ASK\""
    try:
        r = subprocess.run(['bash', '-c', cmd], env={**os.environ, 'PX4_ASK': PX4_ASK}, capture_output=True, text=True, timeout=10).stdout
        w = next(x.split() for x in r.splitlines() if x.startswith('PX4 '))
        return int(w[1]), int(w[2])
    except (subprocess.TimeoutExpired, StopIteration, ValueError, IndexError):
        return None


def keep_running():
    """Why the job that is there may not be replaced now, or None. Fails closed (Codex 12-25, point 10): a silent manager proves nothing,
    then PX4 is asked, and no answer is a no. Armed in Manual is fine: nothing drives by this job. The operator's Stop always works."""
    s = read(SPOOL + '/status.json')
    if -0.5 <= time.time() - s.get('stamp_utc', 0) < 2:
        if s.get('px4_disarmed') is True:
            return None
        p = s.get('px4') or {}
        if p.get('armed') and p.get('autonav') or s.get('state') in ('running', 'waiting', 'waiting_position'):
            return 'disarm_first'
    v = px4_says()
    if v is None:
        return 'px4_unknown'
    return None if v[0] == 1 or v == (2, 0) else 'disarm_first'


def make_mask(name):
    """The blocked areas as Nav2 loads them, freshly from the accepted nogo.json."""
    sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
    import nogo_mask
    d = f'{EXPORT}/{name}'
    mask, meta, _ = nogo_mask.make(d, nogo_mask.Zones.load(f'{d}/nogo.json'))
    nogo_mask.save(d, mask, meta)


def busy():
    if pid_alive(HOME + '/rover_data/field/.recorder.pid'):
        return 'recording'
    return 'building' if pid_alive(MAPS + '/.build.pid') else None


def stat(pid):
    """(state, kernel start time) of a process, or None. Our own dead children are reaped first."""
    try:
        os.waitpid(pid, os.WNOHANG)
    except (ChildProcessError, OSError):
        pass
    try:
        f = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
        return f[0], f[19]
    except (OSError, IndexError):
        return None


def there(pid, b):
    """Still OUR process, in any state: a zombie leader may have threads that still hold the map copy."""
    s = stat(pid)
    return s is not None and b is not None and s[1] == b


def up(pid, b):
    return there(pid, b) and (stat(pid) or 'Z')[0] != 'Z'


def job():
    try:
        j = json.load(open(JOB))
        if j.get('boot') != boot():                    # the rover was switched off meanwhile: not a crash
            return None
        j['alive'] = {n: n in j['procs'] and up(*j['procs'][n]) for n in ('rtabmap', 'manager', *(['nav2'] if j.get('drive') else []))}
        return j
    except (OSError, ValueError, KeyError):
        return None


def pid_alive(path):
    try:
        os.kill(int(open(path).read()), 0)
        return True
    except (OSError, ValueError):
        return False


def stop(j):
    """INT each group we started (rtabmap closes its copy), then KILL what is left. The original map is not involved."""
    for sig, wait in ((signal.SIGINT, 15), (signal.SIGKILL, 3)):
        for p, b in j['procs'].values():
            try:
                if there(p, b):
                    os.killpg(p, sig)
            except ProcessLookupError:
                pass
        end = time.time() + wait
        while time.time() < end and any(there(p, b) for p, b in j['procs'].values()):
            time.sleep(0.2)
    left = [n for n, (p, b) in j['procs'].items() if there(p, b)]
    if not left:
        for f in (JOB, f'{DIR}/{j["map"]}.db'):
            if os.path.exists(f):
                os.remove(f)
    return left


def report(j):
    if j is None:
        return dict(ok=True, running=False, map=None, state=None, reason=None)
    up = all(j['alive'].values())
    pos = None
    try:                                               # a dead job has no state, and the file must be THIS job's
        t = os.stat(SPOOL + '/status.json').st_mtime
        if up and -0.5 <= time.time() - t < 2 and t >= j['started_t']:
            pos = json.load(open(SPOOL + '/status.json')).get('position')
            if pos and (pos.get('map') != j['map'] or pos.get('reference_id') != j['sha256']):
                pos = None
    except (OSError, ValueError):
        pass
    return dict(ok=up, running=up, map=j['map'], started_utc=j['started_utc'], state=pos and pos['state'],
                reason=pos['reason'] if pos else 'starting' if up else 'died: ' + ', '.join(
                    n for n, a in j['alive'].items() if not a))


def phase_of(r):
    """Without loc_auto: the same words, from the job alone."""
    if not r['running']:
        return 'not_running'
    return r['state'] if r['state'] in ('valid', 'estimated') else 'lost' if r['state'] == 'invalid' else 'searching'


def status():
    """The operator's view (contract with G-Control 2026-12-25): `running` = the service is on, also while it waits
    or searches; `map` = the confirmed map only, the one being tried is `trying`."""
    j = job()
    r, a = report(j), read(AUTO)
    if a.get('boot') == boot() and 0 <= time.time() - a.get('t', 0) < AUTO_FRESH_S:
        # The job's own facts are newer than loc_auto's last look: never "valid" for something that is not.
        if a['phase'] in ('valid', 'estimated', 'lost'):
            a['phase'] = phase_of(r) if phase_of(r) not in ('searching', 'not_running') else 'lost'
        why = r['reason'] if a['phase'] in ('valid', 'estimated', 'lost') else a['reason']
        extra = {k: a.get(k) for k in LOC_KEYS}
        name = a['map']
    else:
        p, why = phase_of(r), r['reason']
        extra = {'phase': p, 'waiting_for': [], 'trying': r['map'] if p == 'searching' else None,
                 'sha256': None, 'fits': [], 'auto': False, 'guess': None, 'start_from': None}
        name = r['map'] if p in ('valid', 'estimated', 'lost') else None
        extra['sha256'] = j['sha256'] if name else None
    settled = extra['phase'] in ('valid', 'estimated', 'lost')
    return {'ok': not str(why).startswith(('died', 'gave_up')), 'running': extra['phase'] not in ('not_running', 'no_map_saved'),
            'map': name, 'started_utc': j and j['started_utc'], 'state': r['state'] if settled else None, 'reason': why, **extra}


def start(name, sha, db_size, db_mtime, seed=None):
    why = busy()
    if why:
        say(1, ok=False, error='refused', reason={'recording': 'recording_running', 'building': 'build_running'}[why])
    j = job()
    if j and all(j['alive'].values()) and j['map'] == name and j['sha256'] == sha and j.get('db') == [int(db_size), int(db_mtime)] \
            and not accept_outdated(j):
        say(0, **{**report(j), 'already': True})
    why = keep_running() if j else None                # any restart below would end the drive
    if why:
        say(1, ok=False, error='refused', reason=why)
    if j and stop(j):                                  # another map, or half dead: clear it first
        say(1, ok=False, error='refused', reason='old_job_does_not_stop')
    if subprocess.run(['pgrep', '-x', 'rtabmap'], capture_output=True).returncode == 0:
        say(1, ok=False, error='refused', reason='rtabmap_running')
    if subprocess.run(['pgrep', '-f', 'rover_nav_manager/[n]av_manager'], capture_output=True).returncode == 0:
        say(1, ok=False, error='refused', reason='nav_manager_running')
    db, png = f'{MAPS}/{name}.db', f'{EXPORT}/{name}/{name}.png'
    try:
        st = os.stat(db)
        if (st.st_size, int(st.st_mtime)) != (int(db_size), int(db_mtime)):      # exported from another version
            say(1, ok=False, error='refused', reason='map_export_outdated')
        if not os.path.exists(png) or hashlib.sha256(open(png, 'rb').read()).hexdigest() != sha:
            say(1, ok=False, error='refused', reason='map_image_mismatch')
        par = sqlite3.connect(f'file:{db}?mode=ro', uri=True).execute(
            'select parameters from Info order by rowid desc limit 1').fetchone()[0]
    except (OSError, sqlite3.Error, TypeError) as e:
        say(1, ok=False, error=f'map not readable: {e}')
    # The map says how its images were cropped; matching must crop the same way (rtabmap_legacy_crop.yaml).
    roi, vis = ([float(v) for v in m[1].split()] if m else None for m in (
        re.search(k + r'/RoiRatios:([\d. ]+)', str(par)) for k in ('Kp', 'Vis')))
    if roi != vis or roi not in ([0, 0, 0, 0], [0, 0, 0, 0.35]):
        say(1, ok=False, error='refused', reason='map_crop_unknown', detail=f'{roi} {vis}')
    os.makedirs(DIR, exist_ok=True)
    if shutil.disk_usage(DIR).free < 2 * os.path.getsize(db) + 2e9:
        say(1, ok=False, error='refused', reason='disk_full')
    h = hashlib.sha256()                               # of what RTAB-Map really gets
    with open(db, 'rb') as f, open(f'{DIR}/{name}.db', 'wb') as g:
        for b in iter(lambda: f.read(1 << 20), b''):
            h.update(b)
            g.write(b)
    yes = read(f'{MAPS}/{name}.reloc.json')
    if yes.get('operator_accepted_utc') and yes.get('db_sha256') != h.hexdigest():      # same size and date, other content
        say(1, ok=False, error='refused', reason='map_changed_since_accept')
    drive, why = may_drive(name, h.hexdigest())
    if drive:
        if subprocess.run(['pgrep', '-x', 'controller_serv'], capture_output=True).returncode == 0:     # Linux keeps 15 letters
            say(1, ok=False, error='refused', reason='nav2_running')
        try:
            make_mask(name)
        except Exception as e:                         # no blocked areas for Nav2 = no driving; the position is still shown
            drive, why = False, f'nogo_mask: {e}'
    files = ['rtabmap_localization', 'rtabmap_lidar', 'rtabmap_visicp'] + (['rtabmap_legacy_crop'] if roi[3] else [])
    params = [a for f in files for a in ('--params-file', f'{CFG}/{f}.yaml')]
    cmds = {
        'rtabmap': [os.environ.get('LOC_RTABMAP', '/opt/ros/jazzy/lib/rtabmap_slam/rtabmap'), '--ros-args', '-r', '__node:=rtabmap', *params,
                    '-p', 'use_sim_time:=' + SIM, '-p', 'publish_tf:=true', '-p', f'database_path:={DIR}/{name}.db',
                    '-r', 'rgb/image:=/camera/color/image_raw', '-r', 'depth/image:=/camera/depth/image_raw',
                    '-r', 'rgb/camera_info:=/camera/color/camera_info', '-r', 'scan:=/scan_lidar',
                    '-r', 'map:=/rtabmap/map',
                    # Where to look first. Only a hint: RTAB-Map still needs its own match (replayed 12-25 without a
                    # usable picture: right hint 25/25 by lidar, wrong hint 0/27).
                    *(['-p', 'initial_pose:={:.3f} {:.3f} 0 0 0 {:.4f}'.format(*seed)] if seed else [])],
        'manager': [WS + '/install/rover_nav_manager/lib/rover_nav_manager/nav_manager', '--ros-args',
                    '-p', 'use_sim_time:=' + SIM, '-p', f'map_name:={name}', '-p', f'map_image:={png}',
                    '-p', f'spool:={SPOOL}', '-p', 'display_only:=' + ('false' if drive else 'true'), '-p', f'map_db_sha256:={h.hexdigest()}']}
    if drive:
        cmds['nav2'] = ['/usr/bin/python3', os.path.dirname(os.path.realpath(__file__)) + '/nav2_when_placed.py', name, sha,
                        f'{EXPORT}/{name}/{name}.yaml', SPOOL + '/status.json']
    j = {'drive': drive, 'display_why': why, 'db_sha256': h.hexdigest(), 'rev': yes.get('accepted_revision'), 'map': name, 'sha256': sha, 'db': [int(db_size), int(db_mtime)], 'boot': boot(), 'started_t': time.time(), 'started_utc': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()), 'procs': {}}
    for n, c in cmds.items():
        # The position first: at low priority anything else on this Pi starved RTAB-Map for up to 7 s and the position was lost (12-25).
        p = subprocess.Popen(['nice', '-n', '10' if n == 'nav2' else '0', *c], stdin=subprocess.DEVNULL, stdout=open(f'{DIR}/{n}.log', 'w'),
                             stderr=subprocess.STDOUT, start_new_session=True, cwd=DIR)
        j['procs'][n] = (p.pid, (stat(p.pid) or (None, None))[1])
        write(JOB, j)                                  # after EACH start: nothing we started can get lost
    time.sleep(3)
    j = job()
    if not all(j['alive'].values()):
        dead = [n for n, a in j['alive'].items() if not a]
        tail = open(f'{DIR}/{dead[0]}.log').read().splitlines()[-4:]
        stop(j)
        say(1, ok=False, error='did not start', reason=', '.join(dead), detail=tail)
    say(0, **report(j))


def main(cmd, *a):
    if cmd == 'status':
        say(0, **status())
    os.makedirs(DIR, exist_ok=True)
    lock = open(DIR + '/lock', 'w')                    # one start / stop at a time; freed when this process ends
    end = time.time() + (0 if cmd.startswith('auto-') else 25)     # the operator waits for loc_auto, never the reverse
    while True:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            break
        except OSError:
            if time.time() >= end:
                say(1, ok=False, error='refused', reason='busy')
            time.sleep(0.2)
    if cmd.startswith('auto-') and a[-1] != str(intent().get('gen')):
        say(1, ok=False, error='refused', reason='intent_changed')
    if cmd == 'auto-start':
        if hold():
            say(1, ok=False, error='refused', reason='busy')
        start(*a[:4], seed=[float(v) for v in a[4].split(',')] if len(a) > 5 else None)
    if cmd == 'release':
        if os.path.exists(HOLD):
            os.remove(HOLD)
        say(0, ok=True)
    new = {'boot': boot(), 'gen': time.time_ns()}
    if cmd == 'start':
        before = read(INTENT)
        write(INTENT, {**new, 'mode': 'manual', 'map': [a[0], a[1], int(a[2]), int(a[3])]})
        try:
            start(*a[:4])
        except BaseException as e:
            if not isinstance(e, SystemExit) or e.code:            # refused or failed: the operator's old wish stands
                write(INTENT, before)
            raise
    if cmd == 'here':                                  # loc_auto starts again from there; what was running ends below
        xyz = [float(v) for v in a[1:4]]
        if not all(math.isfinite(v) and abs(v) < 1e4 for v in xyz):
            say(2, ok=False, error='bad position')
        i = intent()
        write(INTENT, {**i, **new, 'mode': 'manual' if i.get('mode') == 'manual' else 'auto', 'here': {'map': a[0], 'pose': xyz}})
    if cmd == 'stop':
        write(INTENT, {**new, 'mode': 'off'})
    if cmd == 'hold':
        write(HOLD, {'boot': boot(), 't': time.time(), 'reason': a[0]})
    j = job()
    why = keep_running() if j and cmd == 'auto-stop' else None      # nobody pressed anything: the same rule as a restart
    if why:
        say(1, ok=False, error='refused', reason=why)
    left = stop(j) if j else []
    say(1 if left else 0, ok=not left, running=bool(left), was_running=bool(j))


if __name__ == '__main__':
    main(*sys.argv[1:])
