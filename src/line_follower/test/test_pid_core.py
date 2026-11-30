import math

from line_follower.pid_core import PidCore


def test_centered_line_goes_straight():
    core = PidCore()
    linear, angular = core.update(0.0, 0.0)
    assert linear == 0.15
    assert angular == 0.0


def test_line_on_right_turns_right():
    core = PidCore()
    _, angular = core.update(0.5, 0.0)
    assert angular < 0.0          # +Z = kiri, jadi negatif = belok kanan


def test_line_on_left_turns_left():
    core = PidCore()
    _, angular = core.update(-0.5, 0.0)
    assert angular > 0.0


def test_slows_down_in_curves_but_not_below_min_speed():
    core = PidCore(linear_speed=0.15, min_speed=0.05, slow_gain=1.0)
    linear, _ = core.update(1.0, 0.0)
    assert linear == 0.05


def test_min_speed_never_exceeds_linear_speed():
    core = PidCore(linear_speed=0.03, min_speed=0.05)
    linear, _ = core.update(1.0, 0.0)
    assert linear <= 0.03


def test_angular_is_clamped():
    core = PidCore(kp=100.0, max_angular=2.0)
    _, angular = core.update(1.0, 0.0)
    assert angular == -2.0


def test_short_gap_goes_straight_then_search_towards_last_side():
    core = PidCore(gap_tolerance=0.5, gap_distance=0.0)
    core.update(0.1, 0.0)                         # garis hampir di tengah (celah, bukan tikungan)
    linear, angular = core.update(math.nan, 0.1)
    assert core.state == PidCore.GAP
    assert angular == 0.0 and linear > 0.0
    linear, angular = core.update(math.nan, 0.7)
    assert core.state == PidCore.SEARCH
    assert linear == 0.0 and angular < 0.0        # berputar ke kanan


def test_corner_turns_toward_last_side_not_around():
    core = PidCore()
    core.update(-0.6, 0.0)                        # garis condong ke kiri lalu hilang
    linear, angular = core.update(math.nan, 0.1)
    assert core.state == PidCore.CORNER
    assert 0.0 < linear <= 0.05 and angular > 0.0  # membelok kiri sambil maju pelan
    core.update(0.0, 0.2)                         # garis ketemu lagi
    assert core.state == PidCore.TRACKING


def test_gap_keeps_speed_and_goes_straight_before_search():
    core = PidCore(linear_speed=0.15, gap_distance=0.30)
    core.update(0.0, 0.0)
    lin, ang = core.update(float('nan'), 0.1)
    assert core.state == PidCore.GAP and lin >= 0.14 and ang == 0.0
    core.update(float('nan'), 1.9)          # 0.30 m / 0.15 m/s = 2 s
    assert core.state == PidCore.GAP
    core.update(float('nan'), 2.2)
    assert core.state == PidCore.SEARCH
