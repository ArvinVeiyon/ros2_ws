"""map_job.py end to end with stand-ins for the slow programs; every test in its own HOME. ~10 s."""
import hashlib
import json
import os
import signal
import sqlite3
import subprocess
import sys
import time

import numpy as np
import pytest
from PIL import Image

T = os.path.dirname(os.path.abspath(__file__))


class H:
    def __init__(self, d, build='ok'):
        self.h = str(d)
        self.maps = self.h + '/rover_data/maps'
        os.makedirs(self.maps); os.makedirs(self.h + '/rover_data/field')
        self.exe('build', {'ok': 'cp "$HOME/good.db" "$2"', 'dies': 'exit 1', 'empty': 'cp "$HOME/empty.db" "$2"',
                           'slow': 'touch "$2"; echo go > "$HOME/slow"; sleep 60'}[build])
        self.exe('poses', 'for i in 0 1 2 3 4 5; do echo "$i.0 $(python3 -c "print($i*.2-.5)") 0 0 0 0 0 1 $i"; done > "$5/p_poses.txt"')
        for n, k in (('good', 3), ('empty', 0)):
            c = sqlite3.connect(f'{self.h}/{n}.db'); c.execute('create table Node(id)')
            c.executemany('insert into Node values(?)', [(i,) for i in range(k)]); c.commit(); c.close()
        a = np.full((80, 80), 254, np.uint8); a[39, 40] = 0; a[5, 5] = 0
        Image.fromarray(a).save(self.h + '/raw.png')
        open(self.h + '/exp.py', 'w').write(
            "import sys,json,os,shutil\nh=os.environ['HOME'];n=os.path.basename(sys.argv[1])[:-3];d=sys.argv[2]\n"
            "shutil.copy(h+'/raw.png',f'{d}/{n}.png');open(f'{d}/{n}.yaml','w').write('image: x\\n')\n"
            "print(json.dumps(dict(ok=True,png=f'{d}/{n}.png',yaml=f'{d}/{n}.yaml',sha256='raw',width=80,height=80,resolution=.05,"
            "origin=[-2.,-2.,0.],frame='map',cells=dict(free=6398,occupied=2,unknown=0))))\n")
        self.env = {**os.environ, 'HOME': self.h, 'LOC_DIR': self.h + '/loc', 'JOB_BUILD': self.h + '/build',
                    'JOB_EXPORTER': self.h + '/exp.py', 'JOB_POSES': self.h + '/poses', 'JOB_EVAL': self.h + '/eval'}
        self.bag('b1')

    def exe(self, n, body):
        open(f'{self.h}/{n}', 'w').write('#!/bin/bash\n' + body + '\n'); os.chmod(f'{self.h}/{n}', 0o755)

    def bag(self, n, sec=100, drop=()):
        d = f'{self.h}/rover_data/field/{n}'; os.makedirs(d)
        tp = [t for t in ('/scan_lidar', '/odom', '/camera/depth/image_raw', '/camera/color/image_raw/compressed')]
        open(d + '/metadata.yaml', 'w').write(f'  duration:\n    nanoseconds: {sec}000000000\n' + ''.join(
            f'    - topic_metadata:\n        name: {t}\n        type: x\n      message_count: {0 if t in drop else 9}\n' for t in tp))

    def c(self, *a):
        p = subprocess.run([sys.executable, T + '/map_job.py', *a], env=self.env, capture_output=True, text=True, timeout=40)
        assert 'Traceback' not in p.stderr, p.stderr
        return json.loads(p.stdout.splitlines()[-1]) if p.stdout.startswith('{') else {}

    def until(self, f, s=15):
        end = time.time() + s
        while time.time() < end:
            r = self.c('status')
            if f(r):
                return r
            time.sleep(0.2)
        raise AssertionError(r)

    def job(self, n='m'): return json.load(open(f'{self.maps}/{n}.job.json'))


def test_whole_job(tmp_path):
    h = H(tmp_path)
    assert h.c('status')['stage'] is None
    r = h.c('start', 'b1', 'm'); assert r['ok'] and r['map'] == 'm', r
    r = h.until(lambda r: not r['running'])
    assert (r['stage'], r['cleaned']) == ('needs_zones', {'count': 1, 'cells': [[0.025, 0.025]]}), r
    d = h.h + '/map_export/m/'
    assert hashlib.sha256(open(d + 'm.png', 'rb').read()).hexdigest() == r['sha256']
    a = np.array(Image.open(d + 'm.png')); assert a[39, 40] == 254 and a[5, 5] == 0
    m, st = json.load(open(d + 'meta.json')), os.stat(h.maps + '/m.db')
    assert (m['db_size'], m['db_mtime'], m['result']['sha256']) == (st.st_size, int(st.st_mtime), r['sha256'])
    assert m['result']['cells'] == {'free': 6399, 'occupied': 1, 'unknown': 0}
    assert open(h.maps + '/.gcontrol_maps').read() == 'm\n' and not os.path.exists(h.maps + '/.build.pid')
    assert h.c('start', 'b1', 'm')['reason'] == 'map_exists' and h.c('stages')['m'] == 'needs_zones'
    # the later stages follow the files
    json.dump({'map_sha256': 'other', 'zones': []}, open(d + 'nogo.json', 'w')); assert h.c('status')['stage'] == 'needs_zones'
    json.dump({'map_sha256': r['sha256'], 'zones': []}, open(d + 'nogo.json', 'w')); assert h.c('status')['stage'] == 'needs_test_drive'
    run = lambda b, n, yaw: {'test_bag': b, 'accepted': n, 'total': 100, 'start_yaw_diff_deg': yaw}      # noqa: E731
    put = lambda acc, *runs: json.dump({'runs': runs, 'operator_accepted_utc': acc}, open(h.maps + '/m.reloc.json', 'w'))  # noqa: E731
    for runs, want in (([run('t1', 99, 5), run('t2', 99, 20)], 'needs_test_drive'), ([run('t1', 99, 5), run('b1', 99, 170)], 'needs_test_drive'),
                       ([run('t1', 99, 5), run('t2', 90, 170)], 'needs_test_drive'), ([run('t1', 99, 5), run('t2', 95, -170)], 'ready')):
        put(None, *runs); assert h.c('status')['stage'] == want
    put('x', *runs); assert h.c('status')['stage'] == 'accepted'


@pytest.mark.parametrize('build,why', [('dies', 'build_died'), ('empty', 'map_empty')])
def test_failed_then_retried(tmp_path, build, why):
    h = H(tmp_path, build); h.c('start', 'b1', 'm')
    r = h.until(lambda r: not r['running'])
    assert (r['ok'], r['stage'], r['reason']) == (False, 'failed', why) and not os.path.exists(h.maps + '/m.db')
    assert not os.path.exists(h.maps + '/.job_m.db')
    h.exe('build', 'cp "$HOME/good.db" "$2"')
    h.c('start', 'b1', 'm'); assert h.until(lambda r: not r['running'])['stage'] == 'needs_zones'


def test_refusals(tmp_path):
    h = H(tmp_path)
    for n, kw, why in (('s', {'sec': 5}, 'recording_too_short'), ('l', {'drop': ['/scan_lidar']}, 'no_lidar'), ('w', {'drop': ['/odom']}, 'no_wheel_data'),
                       ('c', {'drop': ['/camera/color/image_raw/compressed']}, 'no_camera_images')):
        h.bag(n, **kw); assert h.c('start', n, 'x')['reason'] == why
    os.makedirs(h.h + '/rover_data/field/cut'); assert h.c('start', 'cut', 'x')['reason'] == 'power_lost'
    assert h.c('start', 'none', 'x')['reason'] == 'no_recording'
    open(h.maps + '/old.db', 'w').write('x'); assert h.c('start', 'b1', 'old')['reason'] == 'map_exists'
    assert open(h.maps + '/old.db').read() == 'x' and not os.path.exists(h.maps + '/x.job.json')


def slow(tmp_path):
    h = H(tmp_path, 'slow'); h.c('start', 'b1', 'm')
    h.until(lambda r: os.path.exists(h.h + '/slow') and r['stage'] == 'building' and r['eta_s'] > 300)
    return h


def test_stop_by_the_operator(tmp_path):
    h = slow(tmp_path)
    assert h.c('start', 'b1', 'other')['reason'] == 'build_running'
    r = h.c('stop'); assert r['was_running'] and r['stage'] == 'stopped' and not r['running'], r
    assert not os.path.exists(h.maps + '/.job_m.db') and not os.path.exists(h.maps + '/.build.pid')
    h.c('resume'); assert h.c('status')['stage'] == 'stopped' and h.c('stop')['was_running'] is False


@pytest.mark.parametrize('how', ['shutdown', 'cut'])
def test_power_loss_continues_alone(tmp_path, how):
    h = slow(tmp_path); pid = h.job()['proc'][0]
    os.kill(pid, signal.SIGTERM if how == 'shutdown' else signal.SIGKILL)
    if how == 'cut':
        time.sleep(0.5); assert h.c('status')['reason'] == 'build_died'        # same boot: it really died
    else:
        end = time.time() + 10
        while os.path.exists(h.maps + '/.build.pid') and time.time() < end: time.sleep(0.1)
    subprocess.run(['pkill', '-9', '-f', h.h + '/build'])
    j = h.job(); assert j['state'] == 'running'; j['boot'] = 'before'; json.dump(j, open(h.maps + '/m.job.json', 'w'))
    h.exe('build', 'cp "$HOME/good.db" "$2"')
    h.c('resume'); r = h.c('status'); assert r['stage'] == 'needs_zones', r
    assert h.job()['attempts'] == 2


def test_gives_up_after_three_power_cuts(tmp_path):
    h = H(tmp_path); h.c('start', 'b1', 'm'); h.until(lambda r: not r['running'])
    j = {**h.job(), 'state': 'running', 'boot': 'before', 'attempts': 3}; json.dump(j, open(h.maps + '/m.job.json', 'w'))
    h.c('resume'); r = h.c('status'); assert (r['stage'], r['reason']) == ('failed', 'power_lost')
