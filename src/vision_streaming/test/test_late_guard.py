"""Late video: restart only when it stays behind, never on a healthy or briefly late stream."""
from vision_streaming.vision_streaming_node import LateGuard


def run(lag, until=120, opening=7.0):
    """First second at which a restart is asked for; the progress line is up to 1 s old."""
    g = LateGuard(100.0)
    for t in range(8, until, 2):
        if g.update(100.0 + t, t - opening - lag(t) - (t % 3) * 0.45):
            return t


def test_healthy_and_short():
    assert run(lambda t: 0) is None
    assert run(lambda t: 1.0 if t > 40 else 0) is None
    assert run(lambda t: 5.0 if 40 < t < 45 else 0) is None


def test_stays_late():
    assert run(lambda t: max(0, (t - 40) * 0.5)) in range(48, 58)
    assert run(lambda t: 18.0 if t > 60 else 0) in range(66, 72)


def test_not_right_after_a_start():
    assert run(lambda t: (t - 8) * 0.5) >= 30
