"""Decisions of loc_auto.Auto against a fake world, and loc_job's files. No ROS. Run: python3 -m pytest tools/test_loc_auto.py"""
import hashlib
import sqlite3
import json
import os
import time

import loc_auto as A
import loc_job as J

M = {n: (n, 'sha_' + n, 1, 1) for n in 'ABC'}


class W:
    def __init__(self, maps='A', fits='A', first=20):
        self.maps, self.fits, self.first = maps, fits, first
        self.it, self.h, self.run, self.t, self.starts, self.stops, self.refuse = {}, None, None, 0, [], 0, None
        self.die, self.state, self.at, self.seeds = False, None, (None, None, None), []
        self.keep, self.asked = None, 0            # keep = why the running job may not be stopped

    def candidates(self): return [M[n] for n in self.maps]
    def intent(self): return self.it
    def hold(self, now): return self.h
    def busy(self): return None
    def place(self): return self.at
    def guess(self): return 'G'

    def status(self):
        if self.run is None:
            return dict(running=False, map=None, state=None, reason=None)
        if self.die:
            return dict(running=False, map=self.run, state=None, reason='died: rtabmap')
        s = self.state or ('valid' if self.run in self.fits and self.t - self.t0 >= self.first else 'finding')
        return dict(running=True, map=self.run, state=s, reason='x')

    def start(self, m, gen, seed=None):
        self.seeds.append(seed)
        if self.refuse:
            return dict(ok=False, reason=self.refuse)
        self.run, self.t0 = m[0], self.t
        self.starts.append(m[0])
        return dict(ok=True)

    def stop(self):
        self.asked += 1
        if self.keep:
            return dict(ok=False, error='refused', reason=self.keep)
        self.run, self.stops = None, self.stops + 1
        return dict(ok=True)


def go(a, w, n, missing=()):
    seen = []
    for _ in range(n):
        w.t += 1
        p = a.tick(w.t, list(missing))
        key = (p['phase'], p['trying'] or p['map'])
        if not seen or seen[-1] != key:
            seen.append(key)
    return seen


def test_waits_for_wheels_then_finds_the_only_map():
    w = W(); a = A.Auto(w)
    assert go(a, w, 5, ['wheels']) == [('waiting_sensors', None)] and a.line['waiting_for'] == ['wheels'] and not w.starts
    assert go(a, w, 40) == [('searching', 'A'), ('valid', 'A')] and w.starts == ['A'] and a.last_map == 'A'


def test_wrong_place_one_map_says_so_and_keeps_trying():
    w = W(fits=''); a = A.Auto(w)
    assert go(a, w, 200) == [('searching', 'A'), ('no_map_match', 'A')] and w.starts == ['A'] and w.stops == 0
    w.fits = 'A'
    assert go(a, w, 5)[-1] == ('valid', 'A')


def test_several_maps_last_used_first_and_all_compared():
    w = W('ABC', 'B'); a = A.Auto(w, last_map='B')
    s = go(a, w, 400)
    assert w.starts == ['B', 'A', 'C', 'B'] and s[-1] == ('valid', 'B')
    assert ('valid', 'B') not in s[:-1]                                # not announced before the others were tried


def test_two_maps_fit_asks_the_operator():
    w = W('ABC', 'AC'); a = A.Auto(w)
    go(a, w, 400)
    assert a.line['phase'] == 'choose_map' and a.line['fits'] == ['A', 'C'] and w.run is None
    w.it = {'mode': 'manual', 'gen': 5, 'map': list(M['C'])}
    assert go(a, w, 40)[-1] == ('valid', 'C') and a.line['auto'] is False


def test_no_map_fits_rests_then_searches_all_again():
    w = W('AB', ''); a = A.Auto(w)
    go(a, w, 250)
    assert a.line['phase'] == 'no_map_match' and w.run is None and w.starts == ['A', 'B']
    w.fits = 'A'
    go(a, w, 400)
    assert w.starts == ['A', 'B', 'A', 'B', 'A'] and a.line['phase'] == 'valid'


def test_lost_sensor_during_the_search_is_no_verdict():
    w = W('AB', ''); a = A.Auto(w)
    go(a, w, 60); go(a, w, 100, ['lidar'])
    assert a.line['phase'] == 'waiting_sensors' and w.starts == ['A']
    go(a, w, 80)
    assert w.starts == ['A']


def test_clocks_apart_is_waited_for_and_named():
    ok = {k: 100.0 for k in A.SENSORS}
    assert A.missing_of(ok, 0.02, 101.0) == [] and A.missing_of(ok, -1440.0, 101.0) == ['clock'] == A.missing_of(ok, 1440.0, 101.0)
    assert A.missing_of({**ok, 'wheels': 90.0}, 1440.0, 101.0) == ['wheels']      # an old offset proves nothing
    w = W(); a = A.Auto(w)
    go(a, w, 200, ['clock']); assert a.line['waiting_for'] == ['clock'] and not w.starts
    assert go(a, w, 40)[-1] == ('valid', 'A')


def test_last_place_is_tried_first_without_comparing():
    w = W('ABC', 'C', first=5); a = A.Auto(w); w.at = (('C', 'sha_C'), 'last_place', [1, 2, 3])
    assert go(a, w, 20) == [('searching', 'C'), ('valid', 'C')] and w.starts == ['C'] and w.seeds == [[1, 2, 3]]
    assert a.line['start_from'] == 'last_place' and a.line['guess'] is None
    w.at = (('C', 'other image'), 'last_place', [1, 2, 3]); w = W('A'); a = A.Auto(w); w.at = (('A', 'old'), 'last_place', [1, 2, 3])
    go(a, w, 30); assert w.seeds == [None]


def test_wrong_last_place_falls_back_to_the_normal_search():
    w = W('AB', 'B'); a = A.Auto(w); w.at = (('A', 'sha_A'), 'last_place', [1, 2, 3])
    assert go(a, w, 400)[-1] == ('valid', 'B') and w.starts == ['A', 'A', 'B'] and w.seeds == [[1, 2, 3], None, None]
    w = W(fits=''); a = A.Auto(w); w.at = (('A', 'sha_A'), 'last_place', [1, 2, 3])
    assert go(a, w, 300)[-1] == ('no_map_match', 'A') and w.starts == ['A']       # one map: keeps running, the camera may still match


def test_last_place_after_a_pause_and_a_crash():
    w = W(); a = A.Auto(w); go(a, w, 40)
    w.at = (('A', 'sha_A'), 'last_place', [4, 5, 6])
    w.h = 'building'; go(a, w, 5); w.h = None; go(a, w, 40)
    w.die = True; go(a, w, 1); w.die = False; go(a, w, 40)
    assert w.seeds == [None, [4, 5, 6], [4, 5, 6]] and a.line['phase'] == 'valid'


def test_operator_says_where():
    w = W('AB', 'B', first=5); a = A.Auto(w); go(a, w, 3)
    w.run, w.it, w.at = None, {'mode': 'auto', 'gen': 7, 'here': {}}, (('B', None), 'operator', [1, 1, 0])
    assert go(a, w, 20)[-1] == ('valid', 'B') and w.starts[-1] == 'B' and w.seeds[-1] == [1, 1, 0] and a.line['start_from'] == 'operator'


def test_carried_by_the_wheels_only_within_one_session():
    p = {'pose': [1.0, 2.0, 1.5708], 'odom': [0.5, 0.0, 0.0], 'boot': 'b', 'gid': 'g'}
    x, y, a = A.carried(p, 'b', 'g', (1.5, 0.0, 0.1))
    assert abs(x - 1) < 1e-4 and abs(y - 3) < 1e-4 and abs(a - 1.6708) < 1e-4
    for boot, gid, od in (('c', 'g', (0, 0, 0)), ('b', 'h', (0, 0, 0)), ('b', None, (0, 0, 0)), ('b', 'g', None), ('b', 'g', (float('nan'), 0, 0))):
        assert A.carried(p, boot, gid, od) is None
    assert A.carried(None, 'b', 'g', (0, 0, 0)) is None and A.carried({**p, 'gid': None}, 'b', None, (0, 0, 0)) is None


def test_lost_and_back():
    w = W(); a = A.Auto(w); go(a, w, 40)
    w.state = 'estimated'; assert go(a, w, 2) == [('estimated', 'A')]
    w.state = 'invalid'; assert go(a, w, 2) == [('lost', 'A')]
    w.state = None; assert go(a, w, 2) == [('valid', 'A')] and w.starts == ['A']


def test_crash_restarts_then_gives_up_with_the_reason():
    w = W(); a = A.Auto(w); go(a, w, 40)
    w.die = True
    go(a, w, 1); w.die = False
    assert go(a, w, 40)[-1] == ('valid', 'A')
    w.die = True
    go(a, w, 30)
    assert a.line['phase'] == 'not_running' and a.line['reason'] == 'gave_up: died: rtabmap'
    n = len(w.starts); go(a, w, 100); assert len(w.starts) == n
    w.die, w.it = False, {'mode': 'manual', 'gen': 9, 'map': list(M['A'])}
    assert go(a, w, 40)[-1] == ('valid', 'A')


def test_refused_start_names_the_reason_and_passing_ones_only_wait():
    w = W(); a = A.Auto(w); w.refuse = 'nav_manager_running'
    go(a, w, 50); assert a.line['reason'] == 'navigation_running'
    w.refuse = 'map_export_outdated'
    go(a, w, 50); assert a.line['reason'] == 'gave_up: map_export_outdated'


def test_operator_stop_and_recording():
    w = W(); a = A.Auto(w); go(a, w, 40)
    w.h = 'recording'
    assert go(a, w, 5) == [('not_running', None)] and a.line['reason'] == 'recording' and w.run is None
    w.h = None
    assert go(a, w, 40)[-1] == ('valid', 'A')
    w.it = {'mode': 'off', 'gen': 3}
    go(a, w, 50); assert a.line['reason'] == 'operator_stop' and w.run is None


def test_refused_stop_is_not_taken_for_a_stop():
    w = W('AB', 'AB'); a = A.Auto(w); w.keep = 'disarm_first'          # A fits, B is still to be compared
    s = go(a, w, 60)
    assert w.starts == ['A'] and w.run == 'A' and s[-1] == ('searching', 'A') and a.line['reason'] == 'disarm_first'
    assert a.fits == [] and a.queue[0] == M['A'] and w.asked <= 10     # not counted twice, not asked every second
    w.keep = None
    go(a, w, 60); assert w.starts == ['A', 'B'] and a.line['fits'] == ['A', 'B']


def test_refused_stop_keeps_showing_the_map_that_runs():
    w = W('AB', 'A'); a = A.Auto(w); assert go(a, w, 250)[-1] == ('valid', 'A')
    n, w.state, w.keep = len(w.starts), 'invalid', 'px4_unknown'
    assert go(a, w, 400) == [('lost', 'A')] and a.line['reason'] == 'px4_unknown' and len(w.starts) == n
    w.state = None
    assert go(a, w, 5) == [('valid', 'A')] and a.line['reason'] is None
    w.h = 'recording'                                                  # a hold that may not stop it: still shown as running
    assert go(a, w, 8) == [('valid', 'A')] and w.run == 'A'
    w.keep = None
    assert go(a, w, 8)[-1] == ('not_running', None) and w.run is None and a.line['reason'] == 'recording'


def test_refused_stop_of_a_dead_job():
    w = W(); a = A.Auto(w); go(a, w, 40)
    w.die, w.keep = True, 'px4_unknown'
    assert go(a, w, 1, ['lidar']) == [('not_running', None)] and a.line['reason'] == 'px4_unknown'
    w.keep = None; go(a, w, 8, ['lidar']); w.die = False
    assert go(a, w, 40)[-1] == ('valid', 'A')


def test_restarted_service_adopts_the_running_job():
    w = W(); w.run, w.t0 = 'A', -100
    a = A.Auto(w)
    assert go(a, w, 3) == [('valid', 'A')] and w.starts == [] and w.stops == 0


def test_no_maps():
    w = W(''); a = A.Auto(w)
    assert go(a, w, 3) == [('no_map_saved', None)]


def test_candidates_need_everything(tmp_path):
    maps, exp = tmp_path / 'm', tmp_path / 'e'
    maps.mkdir()
    good = {'mode': 'visicp', 'db_size': 3, 'operator_accepted_utc': 'x', 'runs': [{'test_bag': 't', 'accepted': 99, 'total': 100}]}
    cases = {'ok': good, 'untested': {**good, 'runs': []}, 'not_yes': {**good, 'operator_accepted_utc': None}, 'weak': {**good, 'runs': [{'test_bag': 't', 'accepted': 9, 'total': 100}]},
             'lost': {**good, 'runs': [{'test_bag': 't', 'accepted': 99, 'total': 100, 'position_jumps': 1}]}, 'own_bag': {**good, 'runs': [{'test_bag': 'own', 'accepted': 99, 'total': 100}]}, 'rebuilt': {**good, 'db_size': 4}}
    (maps / '.gcontrol_maps').write_text('\n'.join([*cases, 'missing']))
    for n, r in cases.items():
        (maps / f'{n}.db').write_text('abc')
        (maps / f'{n}.reloc.json').write_text(json.dumps(r))
        (maps / f'{n}.source.json').write_text('{"bag":"own"}')
        (exp / n).mkdir(parents=True)
        st = os.stat(maps / f'{n}.db')
        (exp / n / 'meta.json').write_text(json.dumps({'db_size': 3, 'db_mtime': int(st.st_mtime), 'result': {'sha256': 's'}}))
    assert [c[0] for c in A.candidates(str(maps), str(exp))] == ['ok', 'untested', 'weak', 'lost', 'own_bag']      # test drives only warn


def test_report_dead_future_and_foreign_state(tmp_path, monkeypatch):
    monkeypatch.setattr(J, 'SPOOL', str(tmp_path))
    f = tmp_path / 'status.json'
    f.write_text(json.dumps({'position': {'state': 'valid', 'reason': None, 'map': 'A', 'reference_id': 's'}}))
    j = {'map': 'A', 'sha256': 's', 'started_utc': 'u', 'started_t': time.time() - 9, 'alive': {'rtabmap': True, 'manager': True}}
    assert J.report(j)['state'] == 'valid'
    dead = J.report({**j, 'alive': {'rtabmap': False, 'manager': True}})
    assert dead['state'] is None and dead['reason'] == 'died: rtabmap' and not dead['running']
    assert J.report({**j, 'map': 'B'})['state'] is None and J.report({**j, 'started_t': time.time() + 1})['state'] is None
    os.utime(f, (time.time() + 60,) * 2)
    assert J.report(j)['state'] is None


def test_wishes_and_holds_end_with_the_boot(tmp_path, monkeypatch):
    for k in ('INTENT', 'HOLD', 'JOB'):
        monkeypatch.setattr(J, k, str(tmp_path / k))
    J.write(J.INTENT, {'boot': 'old', 'mode': 'off', 'gen': 1})
    J.write(J.HOLD, {'boot': J.boot(), 't': time.time() - 61, 'reason': 'recording'})
    J.write(J.JOB, {'boot': 'old', 'map': 'A', 'procs': {}})
    assert J.intent() == {} and J.hold() is None and J.job() is None
    J.write(J.HOLD, {'boot': J.boot(), 't': time.time(), 'reason': 'recording'})
    assert J.hold() == 'recording'


def test_a_map_file_swapped_after_the_yes_is_not_loaded(tmp_path, monkeypatch):
    """Same name, size and date, other content (Codex 12-25, F3)."""
    class Said(Exception):
        pass

    def say(code, **kw):
        raise Said(kw.get('reason') or kw.get('error'))
    maps, exp, png = tmp_path / 'm', tmp_path / 'e' / 'a', b'picture'
    maps.mkdir(), exp.mkdir(parents=True)
    (exp / 'a.png').write_bytes(png)
    db = maps / 'a.db'
    c = sqlite3.connect(db)
    c.execute('create table Info (parameters text)')
    c.execute("insert into Info values ('Kp/RoiRatios:0 0 0 0;Vis/RoiRatios:0 0 0 0;')")
    c.commit(), c.close()
    for k, v in dict(MAPS=str(maps), EXPORT=str(tmp_path / 'e'), DIR=str(tmp_path / 'd'), say=say, busy=lambda: None, job=lambda: None).items():
        monkeypatch.setattr(J, k, v)
    monkeypatch.setattr(J.subprocess, 'run', lambda *a, **k: type('P', (), {'returncode': 1}))
    monkeypatch.setattr(J.subprocess, 'Popen', lambda *a, **k: (_ for _ in ()).throw(Said('would start')))
    st = os.stat(db)

    def start():
        try:
            J.start('a', hashlib.sha256(png).hexdigest(), st.st_size, int(st.st_mtime))
        except Said as e:
            return str(e)
    yes = {'operator_accepted_utc': 'x', 'db_sha256': hashlib.sha256(db.read_bytes()).hexdigest()}
    (maps / 'a.reloc.json').write_text(json.dumps(yes))
    assert start() == 'would start' and (tmp_path / 'd' / 'a.db').read_bytes() == db.read_bytes()
    b = bytearray(db.read_bytes())
    b[-1] ^= 1
    db.write_bytes(b)
    os.utime(db, (st.st_mtime, st.st_mtime))
    assert start() == 'map_changed_since_accept'
    (maps / 'a.reloc.json').write_text(json.dumps({**yes, 'operator_accepted_utc': None}))       # by hand, to look at it
    assert start() == 'would start'


def test_nav2_waits_for_a_valid_position_on_this_very_map(tmp_path):
    import nav2_when_placed as N
    f = tmp_path / 'status.json'
    put = lambda **p: f.write_text(json.dumps({'position': {'state': 'valid', 'map': 'A', 'reference_id': 's', **p}}))
    assert not N.placed(f, 'A', 's')
    put(); assert N.placed(f, 'A', 's') and not N.placed(f, 'B', 's') and not N.placed(f, 'A', 't')
    assert not N.placed(f, 'A', 's', time.time() + 5)
    put(state='estimated'); assert not N.placed(f, 'A', 's')
