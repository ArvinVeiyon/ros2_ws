#!/usr/bin/env python3
"""rover-map map-create, the ROZ-NAV2 half: recording -> map -> cleaned image, by itself (Vinoth 2026-12-25).

    map_job.py start <bag> <map> | stop | status [<map>] | stages      ONE JSON line on stdout
    map_job.py accept <map> < {"sha256"}      the operator's yes: only for a map that is `ready`
    map_job.py resume       at boot (user service rover-map-job): continue a job that a power cut interrupted
    map_job.py test <bag> <map>      judge a test drive on a finished map (starts by itself after record-stop --purpose test)
    map_job.py rule [<percent>]      show or set how much a test drive must recognise (50-100)
    map_job.py run|judge <map>       the workers themselves, detached; not for hand use

Contract: ~/pxlabs_docs/codex/outbox/2026-12-25_map_create_contract{,_final}.md
Job file: MAPS/<map>.job.json. The worker holds MAPS/.build.pid, so a recording, another build, map-get and nav-start are
refused and the live position pauses, exactly as for build-start. The map appears as MAPS/<map>.db only when complete.
The recording is never changed.
One mapping drive, zones, the operator's yes: that is all (Vinoth 12-25). Test drives are OPTIONAL and only warn (`warning`,
`weak_spots`); while driving, rover_nav_manager stops by itself when the position is lost.
MAPS/<map>.reloc.json: the yes, and `runs` = the drives that count. One that says nothing about the map (too short) goes to
`other`; a failure moves to `older` once two later drives have passed.
 Image in EXPORT/<map>/: <map>.png (cleaned; its sha256 never changes again),
<map>_raw.png (before cleaning), <map>.yaml, meta.json (as map-get writes it).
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
import tempfile
import time

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path[:0] = [HERE, HERE + '/../src/rover_nav_manager']
import loc_job as J  # noqa: E402
from rover_nav_manager import revision  # noqa: E402

MAPS, EXPORT, FIELD = J.MAPS, J.EXPORT, J.HOME + '/rover_data/field'
PID, LAST = MAPS + '/.build.pid', MAPS + '/.last_job'
BUILD = os.environ.get('JOB_BUILD', HERE + '/lidar_map_build.sh')
EXPORTER = os.environ.get('JOB_EXPORTER', HERE + '/map_export.py')
POSES = os.environ.get('JOB_POSES', 'rtabmap-export')
EVAL, EVALS = os.environ.get('JOB_EVAL', HERE + '/map_eval.sh'), J.HOME + '/rover_data/map_eval'
RATE, OVERHEAD_S, AFTER_S = 0.3, 60, 40        # playback rate (setup_manual E2); start + drain; clean + export
MIN_BAG_S = 20.0
TEST_EXTRA_S = 60                               # judging = the drive itself + start, drain, scoring
ATTEMPTS = 3                                    # a job that takes the computer down each time must end
RESUME_S = 300.0                                # after a boot: the service has started by then
MIN_PERCENT, MIN_FRAMES = 80, 100               # the operator's pass rule (eased 12-25), and the live rules (localisation.py)
                                                # never lost the position on the way. Percent: set in G-Control (`rule`)
RULE, PERCENT = MAPS + '/.pass_rule.json', (50, 100)
NAME = re.compile(r'^[A-Za-z0-9_-]{1,80}$')


class Fail(Exception):
    pass


def jf(name):
    return f'{MAPS}/{name}.job.json'


def utc():
    return time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())


def uptime():
    return float(open('/proc/uptime').read().split()[0])


def last():
    try:
        return open(LAST).read().strip()
    except OSError:
        return None


def alive(j):
    return j.get('boot') == J.boot() and bool(j.get('proc')) and J.up(*j['proc'])


def bag_info(bag):
    """-> (seconds, None) or (None, reason)."""
    try:
        s = open(f'{FIELD}/{bag}/metadata.yaml').read()
    except OSError:                              # written when the recorder stops: without it, it was cut off
        return None, 'power_lost' if os.path.isdir(f'{FIELD}/{bag}') else 'no_recording'
    m = re.search(r'duration:\s*\n\s*nanoseconds:\s*(\d+)', s)
    dur = int(m[1]) / 1e9 if m else 0.0
    counts = dict(re.findall(r'name: (/\S+)\n.*?message_count: (\d+)', s, re.S))
    if dur < MIN_BAG_S:
        return None, 'recording_too_short'
    if not int(counts.get('/scan_lidar', 0)):
        return None, 'no_lidar'
    if not int(counts.get('/camera/depth/image_raw', 0)) or not (
            int(counts.get('/camera/color/image_raw/compressed', 0)) or int(counts.get('/camera/color/image_raw', 0))):
        return None, 'no_camera_images'
    if not int(counts.get('/odom', 0)):
        return None, 'no_wheel_data'
    return dur, None


# ---- status -------------------------------------------------------------------------------------------------------

def zones_ok(name, sha):
    return J.read(f'{EXPORT}/{name}/nogo.json').get('map_sha256') == sha


def testing(t):
    """A drive is being judged, or will go on by itself right after this boot."""
    return bool(t) and t['state'] == 'running' and (alive(t) or t.get('boot') != J.boot() and uptime() < RESUME_S)


def min_percent():
    p = J.read(RULE).get('min_percent')
    return p if type(p) is int and PERCENT[0] <= p <= PERCENT[1] else MIN_PERCENT


def why(x):
    """Reason a stored drive does not pass, or None. Worked out on each read, so the rule can change without a new drive."""
    n, ok = x.get('total') or 0, x.get('accepted') or 0
    if x.get('reason') in ('never_matched', 'too_few_frames'):
        return x['reason']
    if n < MIN_FRAMES:
        return 'too_few_frames'
    return 'too_many_lost' if 100 * ok < min_percent() * n else 'position_lost' if x.get('position_jumps') else None


def tests(name, j):
    r = J.read(f'{MAPS}/{name}.reloc.json')
    out = []
    for k in ('older', 'other', 'runs'):
        for x in r.get(k) or []:
            if x.get('test_bag') == j['bag']:
                continue
            n, ok = x.get('total') or 0, x.get('accepted') or 0
            out.append({'bag': x.get('test_bag'), 'accepted': ok, 'total': n, 'start_dist_m': x.get('start_dist_m'),
                        'passed': why(x) is None, 'reason': why(x),
                        'start_yaw_diff_deg': x.get('start_yaw_diff_deg'), 'counts': k == 'runs'})
    t = j.get('test') or {}
    if t and t['state'] != 'done' and not testing(t):      # not judged: the same recording can be judged again
        out.append({'bag': t['bag'], 'accepted': 0, 'total': 0, 'start_dist_m': None, 'passed': False, 'counts': False,
                    'reason': 'stopped' if t['state'] == 'stopped' else 'check_died', 'start_yaw_diff_deg': None})
    out.sort(key=lambda x: str(x['bag']))                  # the names start with date and time
    return out, r.get('operator_accepted_utc') if same_revision(name, r) else None


def same_revision(name, r):
    """Is the yes for the files as they are now? The map file by its size only (status is asked often): the nav manager
    compares its sha256 before it drives."""
    a = r.get('accepted_revision') or {}
    try:
        size = os.path.getsize(f'{MAPS}/{name}.db')
    except OSError:
        return False
    return revision.problem(a, **{**revision.exported(f'{EXPORT}/{name}', name), 'db_sha256': a.get('db_sha256')}) is None \
        and a.get('db_size') == size


def warn(name, t, built):
    """What the operator should know before the yes. Never blocks."""
    t = [x for x in t if x['counts']]
    if not built or not t:
        return {'warning': 'not_tested' if built else None, 'weak_spots': []}
    spots = [s for x in J.read(f'{MAPS}/{name}.reloc.json')['runs'] for s in x.get('weak_spots') or []]     # also of passed ones
    return {'warning': None if all(x['passed'] for x in t) else 'weak_recognition', 'weak_spots': spots}


def stage(name, j):
    """(stage, reason) from the files, so it is right after a restart or an edit."""
    s = j['state']
    if s == 'running':
        if alive(j):
            return j['step'], None
        if j.get('boot') != J.boot() and uptime() < RESUME_S:
            return j['step'], None               # about to continue
        return 'failed', 'build_died' if j.get('boot') == J.boot() else 'power_lost'
    if s != 'done':
        return s, j.get('reason')
    if testing(j.get('test')):
        return 'testing', None
    if not zones_ok(name, j['sha256']):
        return 'needs_zones', None
    return ('accepted' if tests(name, j)[1] else 'ready'), None


def status(name=None):
    name = name or last()
    j = J.read(jf(name)) if name else {}
    if not j:
        return dict(ok=True, running=False, map=name, bag=None, started_utc=None, stage=None, reason=None, progress=None,
                    eta_s=None, sha256=None, cleaned=None, tests=[], test_needs=None, min_percent=min_percent(), warning=None, weak_spots=[])
    st, why = stage(name, j)
    run = st in ('building', 'cleaning', 'exporting', 'testing')
    prog = eta = None
    if st == 'testing':
        total = j['test']['bag_s'] + TEST_EXTRA_S
        gone = min(max(0.0, time.time() - j['test']['step_t']), total - 2)
        prog, eta = round(gone / total, 3), round(total - gone)
    elif run:
        total = j['bag_s'] / RATE + OVERHEAD_S + AFTER_S
        # A step's own clock starts with the step: a build restarted after a power cut starts at 0 again.
        gone = min(max(0.0, time.time() - j['step_t']), total - AFTER_S) if st == 'building' else total - AFTER_S / (
            1 if st == 'cleaning' else 4)
        prog, eta = round(min(gone / total, 0.99), 3), round(total - gone)
    t = tests(name, j)[0]
    return dict(ok=st != 'failed', running=run, map=name, bag=j['bag'], started_utc=j['started_utc'], stage=st, reason=why,
                progress=prog, eta_s=eta, sha256=j.get('sha256'), cleaned=j.get('cleaned'), tests=t,
                test_needs=None, min_percent=min_percent(), **warn(name, t, j['state'] == 'done'))


# ---- the worker ---------------------------------------------------------------------------------------------------

class Worker:
    FIRST = 'building'

    def __init__(self, name):
        self.name, self.j, self.child = name, J.read(jf(name)), None
        self.tmp = f'{MAPS}/.job_{name}.db'

    def rec(self):
        return self.j

    def save(self, **kw):
        self.rec().update(kw)
        J.write(jf(self.name), self.j)

    def step(self, s):
        self.save(step=s, step_t=time.time())

    def sh(self, cmd, timeout, **kw):
        """Run a program in its own process group; ended with us."""
        self.child = subprocess.Popen(cmd, stdin=subprocess.DEVNULL, start_new_session=True, text=True, **kw)
        try:
            o, _ = self.child.communicate(timeout=timeout)
            return self.child.returncode, o or ''
        except subprocess.TimeoutExpired:
            self.kill_child()
            return -1, ''
        finally:
            self.child = None

    def kill_child(self):
        c = self.child
        if c is None:
            return
        for sig, wait in ((signal.SIGINT, 170), (signal.SIGKILL, 5)):    # the build lets rtabmap drain up to 150 s
            try:
                os.killpg(c.pid, sig)
                c.wait(timeout=wait)
                return
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                pass

    def build(self):
        db = f'{MAPS}/{self.name}.db'
        if os.path.exists(db):                   # complete already: the cut came later (it is renamed as a whole)
            return
        self.step('building')
        for f in (self.tmp, self.tmp[:-3] + '.log'):          # ours, half finished
            if os.path.exists(f):
                os.remove(f)
        # rtabmap must be gone (the live position): its copy of a map would be taken for ours
        self.sh([sys.executable, HERE + '/loc_job.py', 'hold', 'building'], 60, stdout=subprocess.DEVNULL)
        log = open(f'{MAPS}/{self.name}.job.log', 'a')
        rc, _ = self.sh([BUILD, f'{FIELD}/{self.j["bag"]}', self.tmp, str(RATE)],
                        self.j['bag_s'] / RATE * 1.5 + 400, stdout=log, stderr=subprocess.STDOUT)
        if rc != 0 or not os.path.exists(self.tmp):
            raise Fail('build_died')
        try:
            n = sqlite3.connect(f'file:{self.tmp}?mode=ro', uri=True).execute('select count(*) from Node').fetchone()[0]
        except sqlite3.Error:
            raise Fail('build_died')
        if not n:
            raise Fail('map_empty')
        fd = os.open(self.tmp, os.O_RDONLY); os.fsync(fd); os.close(fd)      # noqa: E702
        os.rename(self.tmp, db)
        if os.path.exists(self.tmp[:-3] + '.log'):
            os.replace(self.tmp[:-3] + '.log', f'{MAPS}/{self.name}.log')

    def image(self):
        import numpy as np
        from PIL import Image

        import map_clean as C
        self.step('cleaning')
        db, dest, t = f'{MAPS}/{self.name}.db', f'{EXPORT}/{self.name}', tempfile.mkdtemp(prefix='mapjob_')
        st = os.stat(db)
        try:
            rc, o = self.sh([sys.executable, EXPORTER, db, t], 240, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
            try:
                r = json.loads(o.strip().splitlines()[-1])
            except (ValueError, IndexError):
                r = {}
            if rc != 0 or not r.get('ok'):
                raise Fail('map_empty' if 'empty' in str(r.get('error')) else 'export_failed')
            shutil.copy(db, t + '/p.db')         # a copy: the tool may write to what it opens
            self.sh([POSES, '--poses', '--poses_format', '11', '--output_dir', t, t + '/p.db'], 240,
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            if not os.path.exists(t + '/p_poses.txt'):
                raise Fail('export_failed')
            raw = np.array(Image.open(r['png']).convert('L'))
            img, cells = C.clean(raw, r['resolution'], r['origin'], C.load_poses(t + '/p_poses.txt'))
            self.step('exporting')
            new = f'{EXPORT}/.new_{self.name}'
            shutil.rmtree(new, ignore_errors=True)
            os.makedirs(new)
            png = f'{new}/{self.name}.png'
            Image.fromarray(img).save(png)
            Image.fromarray(raw).save(f'{new}/{self.name}_raw.png')
            shutil.copy(r['yaml'], f'{new}/{self.name}.yaml')
            sha = hashlib.sha256(open(png, 'rb').read()).hexdigest()
            n = len(cells)
            count = {**r['cells'], 'occupied': r['cells']['occupied'] - n, 'free': r['cells']['free'] + n}
            res = {**r, 'png': f'{dest}/{self.name}.png', 'yaml': f'{dest}/{self.name}.yaml', 'sha256': sha, 'cells': count}
            J.write(new + '/meta.json', {'db_size': st.st_size, 'db_mtime': int(st.st_mtime), 'result': res, 'job': True})
            if os.path.isdir(dest):              # of this map name, from a run that was cut before 'done'
                shutil.rmtree(dest)
            os.rename(new, dest)
            os.sync()
            return sha, {'count': n, 'cells': cells}
        finally:
            shutil.rmtree(t, ignore_errors=True)

    def work(self):
        self.build()
        sha, cleaned = self.image()
        with open(MAPS + '/.gcontrol_maps', 'a+') as f:
            f.seek(0)
            if self.name not in f.read().split():
                f.write(self.name + '\n')
        return dict(state='done', sha256=sha, cleaned=cleaned)

    def run(self):
        me = (os.getpid(), J.stat(os.getpid())[1])
        self.save(boot=J.boot(), proc=me, attempts=self.rec().get('attempts', 0) + 1, step=self.FIRST, step_t=time.time())
        open(PID, 'w').write(str(os.getpid()))
        end = {}

        def halt(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGINT, halt)
        signal.signal(signal.SIGTERM, halt)
        try:
            if self.rec()['attempts'] > ATTEMPTS:
                raise Fail('power_lost')
            end = self.work()
        except KeyboardInterrupt:
            for s in (signal.SIGINT, signal.SIGTERM):
                signal.signal(s, signal.SIG_IGN)
            self.kill_child()
            # Shutdown of the computer ends us too: only the operator's stop leaves this mark.
            end = dict(state='stopped') if os.path.exists(MAPS + '/.job_stop') else {}
        except Fail as e:
            end = dict(state='failed', reason=str(e))
        except OSError as e:
            end = dict(state='failed', reason='disk_full' if e.errno == 28 else 'build_died', detail=str(e))
        finally:
            self.save(**end)
            if end and os.path.exists(self.tmp):
                os.remove(self.tmp)              # our own half-made map
            if os.path.exists(PID):
                os.remove(PID)
            subprocess.run([sys.executable, HERE + '/loc_job.py', 'release'], stdout=subprocess.DEVNULL)


class Judge(Worker):
    """Replays a test drive against a copy of the map (tools/map_eval.sh, live settings) and stores the verdict."""
    FIRST = 'testing'

    def __init__(self, name):
        super().__init__(name)
        self.bag = self.j['test']['bag']
        self.out = f'{EVALS}/test_{name}_{self.bag}'
        self.tmp = self.out + '/reloc_visicp/map.db'       # the copy: goes with us if we are interrupted

    def rec(self):
        return self.j['test']

    def work(self):
        db = f'{MAPS}/{self.name}.db'
        shutil.rmtree(self.out, ignore_errors=True)        # ours by name: an unfinished try at this same drive
        self.sh([sys.executable, HERE + '/loc_job.py', 'hold', 'building'], 60, stdout=subprocess.DEVNULL)
        log = open(f'{MAPS}/{self.name}.job.log', 'a')
        rc, _ = self.sh([EVAL, db, f'{FIELD}/{self.bag}', '--variants', 'visicp', '--out', self.out],
                        self.rec()['bag_s'] * 1.5 + 400, stdout=log, stderr=subprocess.STDOUT)
        r = (J.read(self.out + '/summary.json').get('runs') or {}).get('reloc_visicp') or {}
        if rc != 0 or not r.get('frames'):
            raise Fail('check_died')
        x = {'test_bag': self.bag, **verdict(r), 'first_fix_s': r['first_fix_s'], 'longest_gap_s': r['gap_after_first_s'],
             # never confirmed by the live rules = never had a position, whatever was matched (Codex 12-25, F4)
             'position_jumps': len(r.get('lost_at_s') or []) or int(r.get('localised_s') is None), 'checked_utc': utc(), **self.where(),
             'weak_spots': weak_spots(self.out + '/reloc_visicp')}
        self.store(x, open(self.out + '/inputs.sha256').readline().split()[0], os.path.getsize(db))
        return dict(state='done')

    def where(self):
        """Where this drive began, seen from the start of the mapping drive."""
        import map_eval as E
        no = {'start_dist_m': None, 'start_yaw_diff_deg': None}
        gt = self.out + '/gt'
        os.makedirs(gt, exist_ok=True)
        shutil.copy(f'{MAPS}/{self.name}.db', gt + '/map.db')            # a copy: the tool may write to what it opens
        self.sh([POSES, '--poses', '--poses_format', '11', '--output_dir', gt, gt + '/map.db'], 240,
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        os.remove(gt + '/map.db')
        a, b = E.load_gt(self.out), start_pose(E, self.out + '/reloc_visicp')
        if a is None or not a.r or b is None:
            return no
        _, x, y, yaw = a.r[0]
        return {'start_dist_m': round(math.hypot(b[0] - x, b[1] - y), 2),
                'start_yaw_diff_deg': round(math.degrees(E.wrap(b[2] - yaw)), 1)}

    def store(self, x, sha, size):
        f = f'{MAPS}/{self.name}.reloc.json'
        r = J.read(f)
        if r.get('db_sha256') != sha or r.get('mode') != 'visicp':       # says nothing about this map file
            r = {}
        r = {'operator_accepted_utc': None, **r, 'mode': 'visicp', 'db_size': size, 'db_sha256': sha, 'checked_utc': utc()}
        for k in ('runs', 'other', 'older'):
            r[k] = [o for o in r.get(k) or [] if o.get('test_bag') != self.bag]
        x['reason'] = why(x)
        r['other' if x['reason'] == 'too_few_frames' else 'runs'].append(x)
        bad = [i for i, o in enumerate(r['runs']) if why(o)]
        if bad and len(r['runs']) - bad[-1] > 2:
            r['older'], r['runs'] = r['older'] + r['runs'][:bad[-1] + 1], r['runs'][bad[-1] + 1:]
        J.write(f, r)


def verdict(r):
    """What counts on one replay: the pictures after the first match, at least 100 of them. why() has the pass rule."""
    n, ok = r['frames_after_first'], r['fixes']
    before = r['frames'] - n
    if not ok:
        return {'accepted': 0, 'total': r['frames'], 'reason': 'never_matched' if r['frames'] >= MIN_FRAMES else 'too_few_frames'}
    if n < MIN_FRAMES and before < MIN_FRAMES:
        return {'accepted': ok, 'total': n, 'reason': 'too_few_frames'}
    if n < MIN_FRAMES:                           # long enough, but not recognised for most of it: that is the map's fault
        return {'accepted': ok, 'total': r['frames'], 'reason': 'too_many_lost'}
    return {'accepted': ok, 'total': n, 'reason': None}


def weak_spots(d, cell=1.0, least=3):
    """[{x, y, missed, seen}]: square metres of the map where more than half of the pictures were not recognised. Where the
    rover was in those pictures: the nearest match, carried by the wheels."""
    import map_eval as E
    info, odom, poses = E.read(d + '/info.csv'), E.Track(E.read(d + '/info_odom.csv')), E.Track(E.read(d + '/info_pose.csv'))
    hit = {float(x['stamp']): int(float(x['loop_closure_id'])) > 0 or int(float(x['proximity_detection_id'])) > 0 for x in info}
    fix = [p for p in (poses.near(t, 1e-3) for t, ok in sorted(hit.items()) if ok) if p]
    n = {}
    for t in hit if fix else ():
        m = E.carry(min(fix, key=lambda p: abs(p[0] - t)), odom, t)
        if m is not None:
            x, y, _ = E.xya(m)
            c = n.setdefault((math.floor(x / cell), math.floor(y / cell)), [0, 0, 0., 0.])
            c[1] += 1
            if not hit[t]:
                c[0], c[2], c[3] = c[0] + 1, c[2] + x, c[3] + y
    return [{'x': round(sx / k, 2), 'y': round(sy / k, 2), 'missed': k, 'seen': all_}
            for k, all_, sx, sy in sorted(n.values(), reverse=True) if k >= least and k > all_ / 2]


def start_pose(E, d):
    """(x, y, yaw) in the map at the start of a drive: each of the first ten matches carried back by the wheels, and of
    those the one that the others agree with best, so a single wrong match does not decide."""
    odom = E.Track(E.read(d + '/info_odom.csv'))
    poses = E.Track(E.read(d + '/info_pose.csv'))
    fix = sorted(float(x['stamp']) for x in E.read(d + '/info.csv')
                 if int(float(x['loop_closure_id'])) > 0 or int(float(x['proximity_detection_id'])) > 0)[:10]
    if not odom.r:
        return None
    m = [E.carry(p, odom, odom.t[0]) for p in (poses.near(t, 1e-3) for t in fix) if p is not None]
    c = [E.xya(x) for x in m if x is not None]
    return min(c, key=lambda a: sum(math.hypot(a[0] - b[0], a[1] - b[1]) + abs(E.wrap(a[2] - b[2])) for b in c)) if c else None


# ---- commands -----------------------------------------------------------------------------------------------------

def refuse(why, **kw):
    J.say(1, ok=False, error='refused', reason=why, **kw)


def start(bag, name):
    if not NAME.match(bag) or not NAME.match(name) or len(name) > 40:
        J.say(2, ok=False, error='map-create needs <bag> <map> of [A-Za-z0-9_-]')
    why = J.busy()
    if why:
        refuse({'recording': 'recording_running', 'building': 'build_running'}[why])
    old = J.read(jf(name))
    if old and stage(name, old)[0] not in ('failed', 'stopped') or not old and os.path.exists(f'{MAPS}/{name}.db'):
        refuse('map_exists')
    if old and old['bag'] != bag and os.path.exists(f'{MAPS}/{name}.db'):
        refuse('map_exists')                     # its map file came from another recording
    dur, why = bag_info(bag)
    if why:
        refuse(why)
    if shutil.disk_usage(MAPS).free < 5e9:
        refuse('disk_full')
    if os.path.exists(MAPS + '/.job_stop'):
        os.remove(MAPS + '/.job_stop')
    J.write(jf(name), {'map': name, 'bag': bag, 'bag_s': dur, 'started_utc': utc(), 'state': 'running', 'reason': None,
                       'step': 'building', 'step_t': time.time(), 'attempts': 0, 'boot': J.boot(), 'proc': None})
    J.write(f'{MAPS}/{name}.source.json', {'bag': bag, 'built_utc': utc()})      # its own bag is never an honest test
    open(LAST, 'w').write(name)
    launch('run', name)


def launch(what, name):
    p = subprocess.Popen([sys.executable, os.path.realpath(__file__), what, name], stdin=subprocess.DEVNULL,
                         stdout=open(f'{MAPS}/{name}.job.log', 'w' if what == 'run' else 'a'), stderr=subprocess.STDOUT,
                         start_new_session=True)
    end = time.time() + 10
    while time.time() < end and p.poll() is None and not alive(now(J.read(jf(name)))):
        time.sleep(0.1)
    r = status(name)
    J.say(0 if r['ok'] else 1, **r)


def now(j):
    """The record of what runs, or ran last, for this map: the job itself or its test drive."""
    return j['test'] if j.get('test') and j['state'] == 'done' else j


def test(bag, name):
    if not NAME.match(bag) or not NAME.match(name):
        J.say(2, ok=False, error='map-test needs <bag> <map> of [A-Za-z0-9_-]')
    why = J.busy()
    if why:
        refuse({'recording': 'recording_running', 'building': 'build_running'}[why])
    j = J.read(jf(name))
    if not j:
        refuse('unknown_map')
    if j['state'] != 'done':
        refuse('not_ready', stage=stage(name, j)[0])
    if bag == j['bag']:
        refuse('own_recording')                  # a map always recognises the drive it was made from
    if any(x['bag'] == bag and x['reason'] not in ('stopped', 'check_died') for x in tests(name, j)[0]):
        refuse('already_judged')                 # not again and again until it passes
    dur, why = bag_info(bag)
    if why:
        refuse(why)
    if shutil.disk_usage(MAPS).free < 2e9:
        refuse('disk_full')
    if os.path.exists(MAPS + '/.job_stop'):
        os.remove(MAPS + '/.job_stop')
    J.write(jf(name), {**j, 'test': {'bag': bag, 'bag_s': dur, 'state': 'running', 'step_t': time.time(), 'attempts': 0,
                                     'boot': J.boot(), 'proc': None}})
    open(LAST, 'w').write(name)
    launch('judge', name)


def stop():
    name = last()
    whole = J.read(jf(name)) if name else {}
    j = now(whole) if whole else {}
    if not j or j['state'] != 'running':
        J.say(0, was_running=False, **status(name))
    open(MAPS + '/.job_stop', 'w').close()
    if alive(j):
        try:
            os.kill(j['proc'][0], signal.SIGTERM)
        except ProcessLookupError:
            pass
        end = time.time() + 20                   # rtabmap may need longer to close; the status shows it
        while time.time() < end and alive(now(J.read(jf(name)))):
            time.sleep(0.2)
    else:
        j['state'] = 'stopped'                   # part of `whole`
        J.write(jf(name), whole)
    J.say(0, was_running=True, **status(name))


def accept(name):
    j = J.read(jf(name)) if NAME.match(name) else {}
    if not j:
        refuse('unknown_map')
    try:
        q = json.loads(sys.stdin.read(4096))
        sha, seen = q.get('sha256'), q.get('zones_id')     # zones_id: from zones-get / zones-put (Codex 12-25)
    except (ValueError, AttributeError):
        J.say(2, ok=False, error='map-accept needs {"sha256"} on stdin')
    st = stage(name, j)[0]
    if st == 'accepted' and sha == j['sha256'] and seen is None:
        J.say(0, **status(name))
    if st not in ('ready', 'accepted'):
        refuse('not_ready', stage=st)
    if sha != j['sha256']:
        refuse('sha_mismatch', sha256=j['sha256'])
    f, db, d = f'{MAPS}/{name}.reloc.json', f'{MAPS}/{name}.db', f'{EXPORT}/{name}'
    with open(d + '/.zones.lock', 'w') as lock:  # zones-put holds the same one: the yes is for ONE version of all four files
        fcntl.flock(lock, fcntl.LOCK_EX)
        st, meta = os.stat(db), J.read(d + '/meta.json')
        if (meta.get('db_size'), meta.get('db_mtime')) != (st.st_size, int(st.st_mtime)):
            refuse('map_export_outdated')        # the picture was made from another map file
        rev = {'db_sha256': revision.sha(db), 'db_size': st.st_size, **revision.exported(d, name)}
        after = os.stat(db)
        if (after.st_ino, after.st_size, after.st_mtime_ns, after.st_ctime_ns) != (st.st_ino, st.st_size, st.st_mtime_ns, st.st_ctime_ns):
            refuse('map_changed')
        if rev['image_sha256'] != sha:
            refuse('sha_mismatch', sha256=rev['image_sha256'])
        if seen is not None and seen != rev['zones_sha256']:
            refuse('zones_changed', zones_id=rev['zones_sha256'])   # not the zones the operator looked at
        if not all(rev.values()) or not zones_ok(name, sha):
            refuse('not_ready', stage=stage(name, j)[0])
        r = J.read(f)
        if r.get('db_sha256') != rev['db_sha256']:   # nothing, or test drives of another map file
            r = {'runs': []}
        J.write(f, {**r, 'mode': 'visicp', 'db_size': st.st_size, 'db_sha256': rev['db_sha256'],
                    'operator_accepted_utc': utc(), 'accepted_revision': rev})
        os.sync()
    J.say(0, **status(name))


def main(cmd, *a):
    if cmd == 'rule':
        if a and not (re.fullmatch('[0-9]{1,3}', a[0]) and PERCENT[0] <= int(a[0]) <= PERCENT[1]):
            refuse('bad_value', min_percent=min_percent(), min=PERCENT[0], max=PERCENT[1])
        if a:
            J.write(RULE, {'min_percent': int(a[0]), 'set_utc': utc()})
        J.say(0, ok=True, min_percent=min_percent(), default=MIN_PERCENT, min=PERCENT[0], max=PERCENT[1])
    if cmd == 'accept':
        accept(*a)
    if cmd == 'status':
        J.say(0, **status(*a))
    if cmd == 'stages':                          # for `rover-map list`
        J.say(0, **{'.min_percent': min_percent()}, **{f[:-9]: stage(f[:-9], J.read(f'{MAPS}/{f}'))[0] for f in os.listdir(MAPS) if f.endswith('.job.json')})
    if cmd == 'start':
        start(*a)
    if cmd == 'test':
        test(*a)
    if cmd == 'stop':
        stop()
    if cmd == 'run':
        Worker(a[0]).run()
    if cmd == 'judge':
        Judge(a[0]).run()
    if cmd == 'resume':
        name = last()
        whole = J.read(jf(name)) if name else {}
        j = now(whole) if whole else {}
        if j.get('state') != 'running' or alive(j) or os.path.exists(MAPS + '/.job_stop'):
            return
        print('continuing', name, 'after a power cut', flush=True)
        (Worker if j is whole else Judge)(name).run()


if __name__ == '__main__':
    main(*sys.argv[1:])
