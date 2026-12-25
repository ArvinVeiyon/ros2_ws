"""map_job.py test: judging a test drive, with a stand-in for the replay (map_eval.sh). ~15 s."""
import hashlib
import json
import math
import os
import signal
import subprocess
import time

import pytest
from test_map_job import H


class D(H):
    """A finished map `m` with zones; a drive's result is set before it is judged."""
    def __init__(self, d):
        super().__init__(d)
        self.exe('eval', 'mkdir -p "$6/reloc_visicp"; [ -e "$HOME/slow" ] && { touch "$6/reloc_visicp/map.db"; echo x > "$HOME/on"; sleep 60; }\n'
                 '[ -e "$HOME/dies" ] && exit 1\nb=$(basename "$2"); cp "$HOME/res/$b.json" "$6/summary.json";\n'
                 'for f in info info_pose info_odom; do cp "$HOME/res/$b.$f" "$6/reloc_visicp/$f.csv"; done\nsha256sum "$1" > "$6/inputs.sha256"')
        os.makedirs(self.h + '/res')
        self.c('start', 'b1', 'm')
        r = self.until(lambda r: not r['running'])
        self.zones(r['sha256'])

    def zones(self, sha): json.dump({'map_sha256': sha, 'zones': []}, open(self.h + '/map_export/m/nogo.json', 'w'))

    def drive(self, n, frames=200, after=195, fixes=195, start=(1., 2., 0.), sec=100, wrong_first=False, lost=(), localised=2.):
        """The wheels say 0.5 m straight on per match; the drive starts at `start` in the map."""
        self.bag(n, sec)
        r = {'frames': frames, 'fixes': fixes, 'frames_after_first': after, 'first_fix_s': 1., 'gap_after_first_s': 1., 'lost_at_s': list(lost), 'localised_s': localised}
        json.dump({'runs': {'reloc_visicp': r}}, open(f'{self.h}/res/{n}.json', 'w'))
        i, p, o = ['stamp,loop_closure_id,proximity_detection_id'], ['stamp,x,y,yaw'], ['stamp,x,y,yaw', '100,7,7,1']
        for k in range(1, 6 if fixes else 1):
            t, s = 100 + k, .5 * k
            i.append(f'{t},{k},0'); o.append(f'{t},{7 + s * math.cos(1)},{7 + s * math.sin(1)},1')
            x, y, a = start[0] + s * math.cos(start[2]), start[1] + s * math.sin(start[2]), start[2]
            p.append(f'{t},50,50,3' if wrong_first and k == 1 else f'{t},{x},{y},{a}')
        for f, rows in (('info', i), ('info_pose', p), ('info_odom', o)):
            open(f'{self.h}/res/{n}.{f}', 'w').write('\n'.join(rows) + '\n')

    def judge(self, n, **kw):
        self.drive(n, **kw)
        r = self.c('test', n, 'm'); assert r['stage'] == 'testing' or not r['running'], r
        r = self.until(lambda r: not r['running'])
        assert not os.path.exists(self.maps + '/.build.pid')
        return r, next(x for x in r['tests'] if x['bag'] == n)

    def reloc(self): return json.load(open(self.maps + '/m.reloc.json'))

    def accept(self, sha):
        return json.loads(subprocess.run(['python3', os.path.join(os.path.dirname(__file__), 'map_job.py'), 'accept', 'm'], env=self.env,
                                         input=json.dumps({'sha256': sha}), capture_output=True, text=True).stdout)


@pytest.fixture
def d(tmp_path): return D(tmp_path)


def test_two_good_drives_make_it_ready(d):
    r, x = d.judge('t1', start=(1., 2., 0.1))                    # the mapping drive began at -0.5, 0, facing 0
    assert (x['passed'], x['reason'], x['counts'], r['stage'], r['warning']) == (True, None, True, 'ready', None)
    assert (x['start_dist_m'], x['start_yaw_diff_deg']) == (2.5, 5.7)
    r, x = d.judge('t3', start=(-.5, 1., 3.), wrong_first=True)
    assert (r['stage'], x['start_dist_m'], x['start_yaw_diff_deg']) == ('ready', 1.0, 171.9), r
    assert d.accept(r['sha256'])['stage'] == 'accepted'
    q = d.reloc(); assert (q['mode'], q['db_sha256'], q['db_size']) == ('visicp', hashlib.sha256(open(d.maps + '/m.db', 'rb').read()).hexdigest(), os.path.getsize(d.maps + '/m.db'))
    assert d.c('test', 't1', 'm')['reason'] == 'already_judged' and d.c('test', 'b1', 'm')['reason'] == 'own_recording'
    assert d.c('test', 't1', 'x')['reason'] == 'unknown_map' and d.c('test', 'no', 'm')['reason'] == 'no_recording'


@pytest.mark.parametrize('kw,why,acc,total,counts', [
    (dict(after=0, fixes=0), 'never_matched', 0, 200, True), (dict(frames=60, after=0, fixes=0), 'too_few_frames', 0, 60, False),
    (dict(frames=60, after=55, fixes=55), 'too_few_frames', 55, 55, False), (dict(after=100, fixes=79), 'too_many_lost', 79, 100, True),
    (dict(after=115, fixes=95, lost=[63.6, 86.9]), 'position_lost', 95, 115, True),
    (dict(localised=None), 'position_lost', 195, 195, True), (dict(frames=300, after=80, fixes=80), 'too_many_lost', 80, 300, True)])
def test_reasons(d, kw, why, acc, total, counts):
    r, x = d.judge('t1', **kw)
    assert (x['passed'], x['reason'], x['accepted'], x['total'], x['counts'], r['stage'], r['ok']) == \
        (False, why, acc, total, counts, 'ready', True)
    assert r['warning'] == ('weak_recognition' if counts else 'not_tested')
    if not kw.get('fixes', 1):
        assert x['start_dist_m'] is None


def test_exactly_80_of_100_passes(d):
    assert d.judge('t1', after=100, fixes=80)[1]['passed']


def test_the_percent_can_be_changed(d):
    d.judge('t1', after=100, fixes=70); r = d.c('rule'); assert (r['min_percent'], r['default'], r['min'], r['max']) == (80, 80, 50, 100)
    assert d.c('rule', '70')['min_percent'] == 70; r = d.c('status'); assert (r['tests'][0]['passed'], r['warning'], r['min_percent']) == (True, None, 70)
    for v in ('49', '101', 'x', '-5', '70.5'):
        q = d.c('rule', v); assert (q['reason'], q['min_percent']) == ('bad_value', 70)
    d.c('rule', '71'); assert d.c('status')['tests'][0]['reason'] == 'too_many_lost'
    open(d.maps + '/.pass_rule.json', 'w').write('broken'); assert d.c('rule')['min_percent'] == 80


def test_a_drive_judged_under_the_old_rule_is_read_with_the_new_one(d):
    d.judge('t1'); q = d.reloc(); q['runs'][0].update(accepted=149, total=157, reason='too_many_lost')
    json.dump(q, open(d.maps + '/m.reloc.json', 'w')); x = d.c('status')['tests'][0]; assert (x['passed'], x['reason']) == (True, None)


def test_a_failure_only_warns_and_two_later_passes_heal(d):
    d.judge('t1'); r, _ = d.judge('t2', start=(0, 0, 3.)); d.accept(r['sha256'])
    r, _ = d.judge('t3', frames=30, after=30, fixes=30); assert r['stage'] == 'accepted'       # too short says nothing
    assert len(d.reloc()['runs']) == 2
    r, _ = d.judge('t4', after=100, fixes=50); assert (r['stage'], r['warning']) == ('accepted', 'weak_recognition')
    r, _ = d.judge('t5'); assert r['warning'] == 'weak_recognition'
    r, _ = d.judge('t6', start=(0, 0, 3.)); assert (r['stage'], r['warning']) == ('accepted', None) and [x['test_bag'] for x in d.reloc()['runs']] == ['t5', 't6']
    assert [x['bag'] for x in r['tests']] == ['t1', 't2', 't3', 't4', 't5', 't6']


def test_another_map_file_starts_anew(d):
    d.judge('t1'); q = d.reloc(); q['db_sha256'] = 'old'; json.dump(q, open(d.maps + '/m.reloc.json', 'w'))
    r, _ = d.judge('t2'); assert [x['bag'] for x in r['tests']] == ['t2']


def test_a_replay_that_dies_can_be_repeated(d):
    open(d.h + '/dies', 'w').close(); r, x = d.judge('t1')
    assert (r['ok'], r['stage'], x['reason'], x['counts']) == (True, 'ready', 'check_died', False)
    os.remove(d.h + '/dies'); assert d.c('test', 't1', 'm')['stage'] == 'testing'
    r = d.until(lambda r: not r['running']); assert [(x['bag'], x['passed']) for x in r['tests']] == [('t1', True)]


def going(d):
    open(d.h + '/slow', 'w').close(); d.drive('t1'); d.c('test', 't1', 'm')
    r = d.until(lambda r: os.path.exists(d.h + '/on'))
    assert r['running'] and r['stage'] == 'testing' and 0 <= r['progress'] < 1 and 0 < r['eta_s'] <= 160
    return r


def test_stop(d):
    r = going(d)
    assert d.c('start', 'b1', 'z')['reason'] == 'build_running' and d.c('test', 'b1', 'm')['reason'] == 'build_running'
    assert d.accept(r['sha256'])['stage'] == 'testing'
    r = d.c('stop'); assert r['was_running'] and not r['running'] and r['tests'][0]['reason'] == 'stopped', r
    assert not os.path.exists(d.h + '/rover_data/map_eval/test_m_t1/reloc_visicp/map.db') and r['sha256']
    d.c('resume'); assert d.c('stop')['was_running'] is False


def test_power_cut(d):
    going(d); os.kill(d.job()['test']['proc'][0], signal.SIGKILL)
    subprocess.run(['pkill', '-9', '-f', d.h + '/eval']); time.sleep(.5)
    assert d.c('status')['tests'][0]['reason'] == 'check_died'
    j = d.job(); j['test']['boot'] = 'before'; json.dump(j, open(d.maps + '/m.job.json', 'w'))
    os.remove(d.h + '/slow'); d.c('resume'); r = d.c('status')
    assert r['tests'][0]['passed'] and d.job()['test']['attempts'] == 2 and d.job()['state'] == 'done'


def test_weak_spots(tmp_path):
    """2 m straight on, 20 pictures; those between 1 and 2 m are not recognised."""
    import map_job as M
    row = lambda f, h, r: open(tmp_path / f, 'w').write('\n'.join([h, *r]) + '\n')                      # noqa: E731
    row('info.csv', 'stamp,loop_closure_id,proximity_detection_id', [f'{k},{int(k < 10)},0' for k in range(20)])
    row('info_odom.csv', 'stamp,x,y,yaw', [f'{k},{k * .1 + .01},.5,0' for k in range(20)])
    row('info_pose.csv', 'stamp,x,y,yaw', [f'{k},{k * .1 + .01},.5,0' for k in range(10)])
    s, = M.weak_spots(str(tmp_path)); assert (s['x'], s['y'], s['missed'], s['seen']) == (1.46, .5, 10, 10)
    row('info.csv', 'stamp,loop_closure_id,proximity_detection_id', ['1,0,0']); assert M.weak_spots(str(tmp_path)) == []
