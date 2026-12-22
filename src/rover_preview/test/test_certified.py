"""certified.py -- acceptance of CertifyLayer updates. pytest -q"""

from types import SimpleNamespace as M

from rover_preview.certified import CertifiedTracker

KEY = ('r1', 3, 's1')


def upd(seq, instance='a', gen='g1', rid='r1', epoch=3, session='s1'):
    return M(instance=instance, seq=seq, generation=gen, request_id=rid, epoch=epoch, session_id=session)


def test_replay_and_old_updates_dropped():
    t = CertifiedTracker()
    assert t.accept(upd(5)) and t.latest.seq == 5
    assert not t.accept(upd(5)) and not t.accept(upd(3))      # same / older = replay
    assert t.latest.seq == 5
    assert t.accept(upd(6)) and t.latest.seq == 6


def test_new_instance_starts_its_own_sequence():
    t = CertifiedTracker()
    t.accept(upd(40, instance='a'))
    assert t.accept(upd(1, instance='b')) and t.latest.instance == 'b'   # costmap restarted
    assert not t.accept(upd(39, instance='a'))                            # old instance can't replay


def test_identity_must_match_completely():
    assert CertifiedTracker.is_ours(upd(1), 'g1', KEY)
    for bad in (upd(1, gen='g0'), upd(1, gen=''), upd(1, rid='r2'), upd(1, epoch=4), upd(1, session='s2')):
        assert not CertifiedTracker.is_ours(bad, 'g1', KEY)
    assert not CertifiedTracker.is_ours(None, 'g1', KEY)
    assert not CertifiedTracker.is_ours(upd(1, gen=''), '', KEY)          # no mask written != ours
