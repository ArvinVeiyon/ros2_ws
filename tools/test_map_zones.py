"""map_zones.py and `map_job.py accept` as separate programs in their own HOME, with a made-up 4 x 4 m map."""
import fcntl
import hashlib
import json
import os
import subprocess
import sys
import time

import numpy as np
import pytest
from PIL import Image

T = os.path.dirname(os.path.abspath(__file__))
SQ = [[0.5, 0.5], [1.5, 0.5], [1.5, 1.5], [0.5, 1.5]]


class H:
    def __init__(self, tmp):
        self.h, self.d, self.maps = str(tmp), f'{tmp}/map_export/m', f'{tmp}/rover_data/maps'
        for d in (self.d, self.maps, self.h + '/.nav_manager'):
            os.makedirs(d)
        Image.fromarray(np.full((80, 80), 254, np.uint8)).save(self.d + '/m.png')
        open(self.d + '/m.yaml', 'w').write('image: m.png\nresolution: 0.05\norigin: [-2.0, -2.0, 0.0]\n')
        self.sha = hashlib.sha256(open(self.d + '/m.png', 'rb').read()).hexdigest()
        json.dump({'map': 'm', 'bag': 'b0', 'bag_s': 100, 'started_utc': 'x', 'state': 'done', 'reason': None, 'sha256': self.sha,
                   'cleaned': {'count': 1, 'cells': [[-1.025, -1.025]]}}, open(self.maps + '/m.job.json', 'w'))
        self.env = {**os.environ, 'HOME': self.h, 'LOC_DIR': self.h + '/loc', 'PYTHONDONTWRITEBYTECODE': '1'}
        self.env.pop('NAV_SPOOL', None)

    def run(self, tool, *a, stdin=''):
        p = subprocess.run([sys.executable, f'{T}/{tool}.py', *a], env=self.env, input=stdin, capture_output=True, text=True, timeout=20)
        assert 'Traceback' not in p.stderr, p.stderr
        r = json.loads(p.stdout); assert (p.returncode == 0) == r['ok']; return r

    def put(self, *zones, sha=None, **kw):
        zs = [{'id': i, 'name': i, 'polygon': p} for i, p in zones]
        return self.run('map_zones', 'put', 'm', stdin=json.dumps({'sha256': sha or self.sha, 'zones': zs, **kw}))

    def get(self): return self.run('map_zones', 'get', 'm')
    def stage(self): return self.run('map_job', 'status', 'm')['stage']
    def files(self): return sorted((f, open(f'{self.d}/{f}', 'rb').read()) for f in os.listdir(self.d) if f != '.zones.lock')


@pytest.fixture
def h(tmp_path): return H(tmp_path)


def test_save_and_read_back(h):
    r = h.get(); assert (r['saved'], r['zones'], r['sha256'], r['other_image']) == (False, [], h.sha, False)
    r = h.put(('A', SQ)); assert r['ok'] and r['changed'] and 400 <= r['blocked_cells'] <= 441
    g = h.get(); assert g['saved'] and g['zones'] == [{'id': 'A', 'name': 'A', 'polygon': SQ}] and g['updated_utc'] == r['updated_utc']
    a = np.array(Image.open(h.d + '/nogo_mask.png')); assert a[79 - 60, 60] == 0 and a[79 - 20, 20] == 205 and set(np.unique(a)) == {0, 205}
    assert (a == 0).sum() == r['blocked_cells'] and 'nogo_mask.png' in open(h.d + '/nogo_mask.yaml').read()
    assert not [f for f in os.listdir(h.d) if f.endswith('.tmp')]
    r = h.put(('B', [[-1.9, 0], [-1.5, 0], [-1.5, .4]])); assert [z['id'] for z in h.get()['zones']] == ['B']      # replaces all


def test_no_glass_must_be_said(h):
    assert h.put()['reason'] == 'no_glass_needed' and h.stage() == 'needs_zones'
    assert h.put(no_glass=True)['ok'] and h.stage() == 'ready' and h.get()['no_glass'] is True


@pytest.mark.parametrize('poly', [SQ[:2], [[0, 0], [1, 1], [1, 0], [0, 1]], SQ + SQ[:1], [[0, 0], [1, 0], [2, 0]], [[0, 0], [1, 0], [0.5, 0]],
                                  [[0, 0], [1, None], [1, 1]], [[0, 0], [1, 'x'], [1, 1]], [[0, 0], [1, float('nan')], [1, 1]], [[0, 0, 0]] * 3, 'x', None,
                                  [[9, 9], [10, 9], [10, 10]], [[0, 0], [1, True], [1, 1]], [[i / 60, (i % 2) / 9] for i in range(51)],
                                  [[0, 0], [1, 0], [1, 1], [0.5, 0], [0, 1]]])
def test_bad_polygons_change_nothing(h, poly):
    assert h.put(('ok', SQ))['ok']; before = h.files()
    r = h.put(('good', SQ), ('bad', poly)); assert (r['reason'], r['zone']) == ('bad_polygon', 'bad')
    assert h.files() == before


def test_good_shapes(h):
    L = [[0, 0], [1, 0], [1, .5], [.5, .5], [.5, 1], [0, 1]]
    straight = [[0, 0], [.5, 0], [1, 0], [1, 1]]
    for p in (L, L[::-1], straight, [[-5, -5], [-1.5, -5], [-1.5, -1.5], [-5, -1.5]]):
        r = h.put(('z', p)); assert r['ok'], (p, r)


def test_other_refusals_change_nothing(h):
    h.put(('ok', SQ)); before = h.files()
    assert h.put(('a', SQ), ('a', SQ))['reason'] == 'duplicate_id'
    r = h.put(('a', SQ), sha='0' * 64); assert (r['reason'], r['sha256']) == ('sha_mismatch', h.sha)
    r = h.put(('g', [[-1.2, -1.2], [-1.03, -1.2], [-1.03, -1.03], [-1.2, -1.03]]))
    assert (r['reason'], r['zone'], r['cells']) == ('zone_on_cleaned_cell', 'g', [[-1.025, -1.025]])
    for bad in ('', '[]', '{"zones": 3}', '{"zones": [3]}', '{"zones": [{"id": 5}]}', '{"zones": [], "no_glass": "yes"}', 'x' * 300000):
        assert h.run('map_zones', 'put', 'm', stdin=bad)['reason'] == 'bad_request'
    json.dump({'state': 'running', 'stamp_utc': time.time()}, open(h.h + '/.nav_manager/status.json', 'w'))
    assert h.put(('b', SQ))['reason'] == 'navigation_running'
    assert h.files() == before
    assert h.run('map_zones', 'get', 'none')['reason'] == 'map_not_exported' and h.run('map_zones', 'get', '../m')['reason'] == 'bad_request'


def test_zones_of_an_older_picture(h):
    h.put(('A', SQ)); Image.fromarray(np.full((80, 80), 250, np.uint8)).save(h.d + '/m.png')
    g = h.get(); assert (g['saved'], g['other_image'], len(g['zones'])) == (False, True, 1) and g['zones_sha256'] == h.sha != g['sha256']


def test_accept_and_edit_afterwards(h):
    acc = lambda s=None: h.run('map_job', 'accept', 'm', stdin=json.dumps({'sha256': s or h.sha}))      # noqa: E731
    rel = h.maps + '/m.reloc.json'
    assert acc()['reason'] == 'not_ready'
    h.put(('A', SQ)); assert h.stage() == 'ready'
    db = lambda b: (open(h.maps + '/m.db', 'w').write(b), os.utime(h.maps + '/m.db', (1e9, 1e9)))              # noqa: E731
    db('x'); sha = hashlib.sha256(b'x').hexdigest()
    assert acc()['reason'] == 'map_export_outdated'                                # the picture is of another map file
    json.dump({'db_size': 1, 'db_mtime': 10 ** 9}, open(h.d + '/meta.json', 'w'))
    run = lambda b, y: {'test_bag': b, 'accepted': 99, 'total': 100, 'start_yaw_diff_deg': y}                # noqa: E731
    json.dump({'mode': 'visicp', 'db_sha256': sha, 'runs': [run('t1', 3), run('t2', 175)]}, open(rel, 'w')); assert h.stage() == 'ready'
    assert acc('0' * 64)['reason'] == 'sha_mismatch' and h.run('map_job', 'accept', 'm', stdin='x')['ok'] is False and h.stage() == 'ready'
    assert acc()['stage'] == 'accepted' and acc()['stage'] == 'accepted'
    assert not h.put(('A', SQ))['changed'] and h.stage() == 'accepted'            # saved again unchanged
    assert h.put(('A', SQ), ('B', [[-1, 1], [0, 1], [0, 1.5]]))['changed'] and h.stage() == 'ready'
    assert json.load(open(rel))['operator_accepted_utc'] and len(json.load(open(rel))['runs']) == 2           # position keeps working
    assert acc()['stage'] == 'accepted'
    a = json.load(open(rel))['accepted_revision']
    assert a == {'db_sha256': sha, 'db_size': 1, 'image_sha256': h.sha, 'yaml_sha256': hashlib.sha256(open(h.d + '/m.yaml', 'rb').read()).hexdigest(),
                 'zones_sha256': hashlib.sha256(open(h.d + '/nogo.json', 'rb').read()).hexdigest()}
    y = open(h.d + '/m.yaml').read()
    open(h.d + '/m.yaml', 'w').write(y.replace('0.05', '0.06')); assert h.stage() == 'ready'          # other scale: ask again
    open(h.d + '/m.yaml', 'w').write(y); assert h.stage() == 'accepted'
    db('xy'); assert h.stage() == 'ready'
    db('x'); assert h.stage() == 'accepted'
    q = json.load(open(rel)); del q['accepted_revision']; json.dump(q, open(rel, 'w')); assert h.stage() == 'ready'  # a yes for nothing in particular
    assert h.run('map_job', 'accept', 'zz', stdin='{}')['reason'] == 'unknown_map'


def test_accept_only_the_zones_that_were_seen(h):
    open(h.maps + '/m.db', 'w').write('x')
    json.dump({'db_size': 1, 'db_mtime': int(os.stat(h.maps + '/m.db').st_mtime)}, open(h.d + '/meta.json', 'w'))
    acc = lambda z: h.run('map_job', 'accept', 'm', stdin=json.dumps({'sha256': h.sha, 'zones_id': z}))      # noqa: E731
    seen = h.put(('A', SQ), ('B', [[-1, 1], [0, 1], [0, 1.5]]))['zones_id']
    assert seen == h.get()['zones_id'] and h.put(('A', SQ), ('B', [[-1, 1], [0, 1], [0, 1.5]]))['zones_id'] == seen
    now = h.put(('A', SQ))['zones_id']                          # somebody takes zone B away meanwhile
    r = acc(seen); assert (r['reason'], r['zones_id']) == ('zones_changed', now) and h.stage() == 'ready'
    assert acc(now)['stage'] == 'accepted' and acc(now)['stage'] == 'accepted' and acc(seen)['reason'] == 'zones_changed'


def test_accept_waits_for_a_running_zone_edit(h):
    h.put(('A', SQ))
    open(h.maps + '/m.db', 'w').write('x')
    json.dump({'db_size': 1, 'db_mtime': int(os.stat(h.maps + '/m.db').st_mtime)}, open(h.d + '/meta.json', 'w'))
    with open(h.d + '/.zones.lock', 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        p = subprocess.Popen([sys.executable, T + '/map_job.py', 'accept', 'm'], env=h.env, stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        p.stdin.write(json.dumps({'sha256': h.sha})); p.stdin.close()
        time.sleep(1.5)
        assert p.poll() is None and not os.path.exists(h.maps + '/m.reloc.json')
        z = json.load(open(h.d + '/nogo.json')); z['zones'][0]['name'] = 'edited'
        json.dump(z, open(h.d + '/nogo.json', 'w'))
    assert json.loads(p.stdout.read())['stage'] == 'accepted'
    a = json.load(open(h.maps + '/m.reloc.json'))['accepted_revision']
    assert a['zones_sha256'] == hashlib.sha256(open(h.d + '/nogo.json', 'rb').read()).hexdigest()      # the edited file, not the old one
