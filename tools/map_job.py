#!/usr/bin/env python3
"""rover-map map-create, the ROZ-NAV2 half: recording -> map -> cleaned image, by itself (Vinoth 2026-12-25).

    map_job.py start <bag> <map> | stop | status [<map>] | stages      ONE JSON line on stdout
    map_job.py accept <map> < {"sha256"}      the operator's yes: only for a map that is `ready`
    map_job.py resume       at boot (user service rover-map-job): continue a job that a power cut interrupted
    map_job.py run <map>    the worker itself, detached; not for hand use

Contract: ~/pxlabs_docs/codex/outbox/2026-12-25_map_create_contract{,_final}.md
Job file: MAPS/<map>.job.json. The worker holds MAPS/.build.pid, so a recording, another build, map-get and nav-start are
refused and the live position pauses, exactly as for build-start. The map appears as MAPS/<map>.db only when complete.
The recording is never changed. Image in EXPORT/<map>/: <map>.png (cleaned; its sha256 never changes again),
<map>_raw.png (before cleaning), <map>.yaml, meta.json (as map-get writes it).
"""
import hashlib
import json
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
sys.path.insert(0, HERE)
import loc_job as J  # noqa: E402

MAPS, EXPORT, FIELD = J.MAPS, J.EXPORT, J.HOME + '/rover_data/field'
PID, LAST = MAPS + '/.build.pid', MAPS + '/.last_job'
BUILD = os.environ.get('JOB_BUILD', HERE + '/lidar_map_build.sh')
EXPORTER = os.environ.get('JOB_EXPORTER', HERE + '/map_export.py')
POSES = os.environ.get('JOB_POSES', 'rtabmap-export')
RATE, OVERHEAD_S, AFTER_S = 0.3, 60, 40        # playback rate (setup_manual E2); start + drain; clean + export
MIN_BAG_S = 20.0
ATTEMPTS = 3                                    # a job that takes the computer down each time must end
RESUME_S = 300.0                                # after a boot: the service has started by then
MIN_RATIO, MIN_FRAMES = 0.95, 100               # the operator's pass rule, as in rover_map.py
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


def zones_id(name):
    """Identity of the zone file: the operator's yes is for these zones, an edit asks again (stage `ready`). The yes itself
    stays: loc_auto.py finds the position on accepted maps only, and zones do not change how a place is recognised."""
    try:
        return hashlib.sha256(open(f'{EXPORT}/{name}/nogo.json', 'rb').read()).hexdigest()
    except OSError:
        return None


def tests(name, j):
    r = J.read(f'{MAPS}/{name}.reloc.json')
    out = []
    for x in r.get('runs') or []:
        if x.get('test_bag') == j['bag']:
            continue
        n, ok = x.get('total') or 0, x.get('accepted') or 0
        out.append({'bag': x.get('test_bag'), 'accepted': ok, 'total': n, 'start_dist_m': x.get('start_dist_m'),
                    'passed': n >= MIN_FRAMES and ok / n >= MIN_RATIO, 'reason': x.get('reason'),
                    'start_yaw_diff_deg': x.get('start_yaw_diff_deg')})
    return out, r.get('operator_accepted_utc') if r.get('accepted_zones', zones_id(name)) == zones_id(name) else None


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
    if not zones_ok(name, j['sha256']):
        return 'needs_zones', None
    t, accepted = tests(name, j)
    good = [x for x in t if x['passed']]
    if len(good) < 2 or not any(abs(x['start_yaw_diff_deg'] or 0) > 90 for x in good):
        return 'needs_test_drive', None
    return ('accepted' if accepted else 'ready'), None


def status(name=None):
    name = name or last()
    j = J.read(jf(name)) if name else {}
    if not j:
        return dict(ok=True, running=False, map=name, bag=None, started_utc=None, stage=None, reason=None, progress=None,
                    eta_s=None, sha256=None, cleaned=None, tests=[])
    st, why = stage(name, j)
    run = st in ('building', 'cleaning', 'exporting')
    prog = eta = None
    if run:
        total = j['bag_s'] / RATE + OVERHEAD_S + AFTER_S
        # A step's own clock starts with the step: a build restarted after a power cut starts at 0 again.
        gone = min(max(0.0, time.time() - j['step_t']), total - AFTER_S) if st == 'building' else total - AFTER_S / (
            1 if st == 'cleaning' else 4)
        prog, eta = round(min(gone / total, 0.99), 3), round(total - gone)
    return dict(ok=st != 'failed', running=run, map=name, bag=j['bag'], started_utc=j['started_utc'], stage=st, reason=why,
                progress=prog, eta_s=eta, sha256=j.get('sha256'), cleaned=j.get('cleaned'), tests=tests(name, j)[0])


# ---- the worker ---------------------------------------------------------------------------------------------------

class Worker:
    def __init__(self, name):
        self.name, self.j, self.child = name, J.read(jf(name)), None
        self.tmp = f'{MAPS}/.job_{name}.db'

    def save(self, **kw):
        self.j.update(kw)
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

    def run(self):
        me = (os.getpid(), J.stat(os.getpid())[1])
        self.save(boot=J.boot(), proc=me, attempts=self.j.get('attempts', 0) + 1, step='building', step_t=time.time())
        open(PID, 'w').write(str(os.getpid()))
        end = {}

        def halt(*_):
            raise KeyboardInterrupt
        signal.signal(signal.SIGINT, halt)
        signal.signal(signal.SIGTERM, halt)
        try:
            if self.j['attempts'] > ATTEMPTS:
                raise Fail('power_lost')
            self.build()
            sha, cleaned = self.image()
            end = dict(state='done', sha256=sha, cleaned=cleaned)
            with open(MAPS + '/.gcontrol_maps', 'a+') as f:
                f.seek(0)
                if self.name not in f.read().split():
                    f.write(self.name + '\n')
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
    p = subprocess.Popen([sys.executable, os.path.realpath(__file__), 'run', name], stdin=subprocess.DEVNULL,
                         stdout=open(f'{MAPS}/{name}.job.log', 'w'), stderr=subprocess.STDOUT, start_new_session=True)
    end = time.time() + 10
    while time.time() < end and p.poll() is None and not alive(J.read(jf(name))):
        time.sleep(0.1)
    r = status(name)
    J.say(0 if r['ok'] else 1, **r)


def stop():
    name = last()
    j = J.read(jf(name)) if name else {}
    if not j or j['state'] != 'running':
        J.say(0, was_running=False, **status(name))
    open(MAPS + '/.job_stop', 'w').close()
    if alive(j):
        try:
            os.kill(j['proc'][0], signal.SIGTERM)
        except ProcessLookupError:
            pass
        end = time.time() + 20                   # rtabmap may need longer to close; the status shows it
        while time.time() < end and alive(J.read(jf(name))):
            time.sleep(0.2)
    else:
        J.write(jf(name), {**j, 'state': 'stopped'})
    J.say(0, was_running=True, **status(name))


def accept(name):
    j = J.read(jf(name)) if NAME.match(name) else {}
    if not j:
        refuse('unknown_map')
    try:
        sha = json.loads(sys.stdin.read(4096)).get('sha256')
    except (ValueError, AttributeError):
        J.say(2, ok=False, error='map-accept needs {"sha256"} on stdin')
    st = stage(name, j)[0]
    if st == 'accepted' and sha == j['sha256']:
        J.say(0, **status(name))
    if st != 'ready':
        refuse('not_ready', stage=st)
    if sha != j['sha256']:
        refuse('sha_mismatch', sha256=j['sha256'])
    f = f'{MAPS}/{name}.reloc.json'
    J.write(f, {**J.read(f), 'operator_accepted_utc': utc(), 'accepted_zones': zones_id(name)})
    J.say(0, **status(name))


def main(cmd, *a):
    if cmd == 'accept':
        accept(*a)
    if cmd == 'status':
        J.say(0, **status(*a))
    if cmd == 'stages':                          # for `rover-map list`
        J.say(0, **{f[:-9]: stage(f[:-9], J.read(f'{MAPS}/{f}'))[0] for f in os.listdir(MAPS) if f.endswith('.job.json')})
    if cmd == 'start':
        start(*a)
    if cmd == 'stop':
        stop()
    if cmd == 'run':
        Worker(a[0]).run()
    if cmd == 'resume':
        name = last()
        j = J.read(jf(name)) if name else {}
        if j.get('state') != 'running' or alive(j) or os.path.exists(MAPS + '/.job_stop'):
            return
        print('continuing', name, 'after a power cut', flush=True)
        Worker(name).run()


if __name__ == '__main__':
    main(*sys.argv[1:])
