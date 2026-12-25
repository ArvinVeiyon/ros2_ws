import math

from rover_nav_manager.localisation import LocMonitor, apart, carry, compose, inverse

O = (0.0, 0.0, 0.0)


def feed(m, poses, t=0.0, odom=None):
    """One accepted match every 0.5 s."""
    for i, p in enumerate(poses):
        m.on_info(t, t, i + 1)
        m.on_match(t, t, p, odom[i] if odom else O)
        t += 0.5
    return t


def test_se2():
    a = (1.0, 2.0, 0.7)
    assert apart(compose(a, inverse(a)), O) < (1e-9, 1e-9)
    assert apart(carry((5.0, 5.0, math.pi / 2), O, (1.0, 0.0, 0.0)), (5.0, 6.0, math.pi / 2))[0] < 1e-9


def test_needs_three_agreeing_matches():
    m = LocMonitor()
    assert m.problem(0.0, O, O) == 'rtabmap_silent'
    feed(m, [O, O])
    assert m.problem(0.6, O, O) == 'confirming'
    m = LocMonitor()
    feed(m, [O, O, O])
    assert m.problem(1.1, O, O) is None and m.losses == 0


def test_three_matches_too_close_in_time_are_not_enough():
    m = LocMonitor()
    for t in (0.0, 0.1, 0.2):
        m.on_info(t, t, 1)
        m.on_match(t, t, O, O)
    assert not m.acquired


def test_disagreeing_matches_never_acquire():
    m = LocMonitor()
    feed(m, [O, (2.0, 0.0, 0.0)] * 5)
    assert not m.acquired
    m = LocMonitor()
    feed(m, [O, (0.0, 0.0, 1.7)] * 5)                                  # right place, wrong heading (seen 12-24)
    assert not m.acquired


def test_agreement_is_judged_through_odometry():
    odom = [(0.0, 0.0, 0.0), (0.5, 0.0, 0.0), (1.0, 0.0, 0.5)]
    m = LocMonitor()
    feed(m, [compose((3.0, 1.0, 2.0), o) for o in odom], odom=odom)     # driving, all consistent
    assert m.acquired
    m = LocMonitor()
    feed(m, [(3.0, 1.0, 2.0)] * 3, odom=odom)                          # odometry moved, the matches did not
    assert not m.acquired


def test_jump_loses_and_latches_then_reacquires():
    m = LocMonitor()
    t = feed(m, [O] * 3)
    far = (1.0, 0.0, 0.0)
    m.on_info(t, t, 9)
    m.on_match(t, t, far, O)
    assert m.losses == 1 and m.problem(t, far, O) == 'confirming' and m.lost_reason == 'position_jump'
    for i in (1, 2):
        m.on_match(t + i * 0.5, t + i * 0.5, far, O)
    assert m.acquired and m.losses == 1


def test_small_corrections_are_followed():
    m = LocMonitor()
    feed(m, [(0.05 * i, 0.0, 0.0) for i in range(20)])
    assert m.acquired and m.losses == 0


def test_restart_forgets_everything():
    for stamp, ref in ((2.0, 1), (0.2, 50)):                           # ref_id back, stamp back
        m = LocMonitor()
        feed(m, [O] * 3)
        m.on_info(1.6, stamp, ref)
        assert not m.acquired and m.losses == 1 and m.problem(1.7, O, O) == 'rtabmap_restarted'


def test_duplicate_frame_is_dropped():
    m = LocMonitor()
    assert m.on_info(0.0, 5.0, 1) and not m.on_info(0.1, 5.0, 1)


def test_tf_must_equal_the_matches():
    m = LocMonitor()
    feed(m, [O] * 3)
    assert m.problem(1.1, (0.5, 0.0, 0.0), O) == 'tf_mismatch'
    assert m.problem(1.1, (0.5, 0.0, 0.0), (0.5, 0.0, 0.0)) is None     # moved, and odometry says so too
    assert m.problem(1.1, None, O) == m.problem(1.1, O, None) == 'tf_mismatch'


def test_silence_and_nan():
    m = LocMonitor()
    feed(m, [O] * 3)
    assert m.problem(3.4, O, O) is None and m.problem(3.6, O, O) == 'rtabmap_silent'
    m = LocMonitor()
    feed(m, [(math.nan, 0.0, 0.0)] * 5)
    assert not m.acquired


def test_matches_that_creep_away_do_not_acquire():                    # Codex 12-24, second review
    m = LocMonitor()
    feed(m, [(0.29 * i, 0.0, 0.0) for i in range(12)])
    assert not m.acquired


def test_silence_voids_the_evidence():
    m = LocMonitor()
    feed(m, [O] * 3)
    m.on_info(4.0, 4.0, 9)                                             # frames are back, without a match
    assert not m.acquired and m.losses == 1 and m.problem(4.0, O, O) == 'rtabmap_silent'
    m.on_info(4.5, 4.5, 10)
    m.on_match(4.5, 4.5, O, O)
    assert m.problem(4.5, O, O) == 'confirming'                        # one match is not enough again


def test_no_match_for_too_long_voids_the_evidence():
    m = LocMonitor()
    feed(m, [O] * 3)
    for i in range(12):
        m.on_info(1.5 + i * 0.5, 1.5 + i * 0.5, 10 + i)
    assert not m.acquired and m.lost_reason == 'match_too_old'


def test_late_older_match_is_dropped():
    m = LocMonitor()
    feed(m, [O] * 3)
    m.on_match(1.2, 0.7, (5.0, 0.0, 0.0), O)
    assert m.acquired and m.losses == 0


def test_old_partial_evidence_does_not_count():                       # Codex 12-24, third review
    m = LocMonitor()
    for i in range(17):                                                # /info never silent, matches at 0, 1 and 8 s
        t = i * 0.5
        m.on_info(t, t, i + 1)
        if t in (0.0, 1.0, 8.0):
            m.on_match(t, t, O, O)
    assert not m.acquired


def wheels(m, poses, t0=2.0, dt=0.1):
    for i, o in enumerate(poses):
        m.on_odom(t0 + i * dt, o)


def test_wheel_restart_voids_the_evidence_at_once():                  # 12-25: stayed valid until the next match
    m, o = LocMonitor(), (5.0, 2.0, 1.0)
    for i in range(4):
        m.on_info(i * 0.5, i * 0.5, i + 1)
        m.on_match(i * 0.5, i * 0.5, O, o)
    wheels(m, [o, o])
    assert m.problem(2.1, O, o) is None
    m.on_odom(2.2, O)
    assert m.problem(2.2, carry(O, o, O), O) == 'odometry_reset' and m.losses == 1


def test_wheel_gap_voids_the_evidence_even_without_a_step():
    m = LocMonitor()
    feed(m, [O] * 3)
    m.on_odom(1.0, O)
    m.on_odom(2.5, O)
    assert not m.acquired and m.lost_reason == 'odometry_reset'


def test_wheel_time_backwards_and_nan_void_the_evidence():
    for bad in ((0.5, O), (1.1, (float('nan'), 0.0, 0.0))):
        m = LocMonitor()
        feed(m, [O] * 3)
        m.on_odom(1.0, O)
        m.on_odom(*bad)
        assert not m.acquired


def test_real_driving_and_turning_do_not_trip_the_wheel_check():
    m = LocMonitor()
    feed(m, [O] * 3)
    wheels(m, [(0.1 * i, 0.0, 0.3 * i) for i in range(40)], t0=1.0)   # 1 m/s and 3 rad/s, over +-pi too
    assert m.acquired and m.losses == 0
