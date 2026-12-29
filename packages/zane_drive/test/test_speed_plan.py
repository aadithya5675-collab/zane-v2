import math

import numpy as np

from zane_drive.speed_plan import SpeedPlanner, load_speed, moved_by_scan, save_speed

CFG = dict(start_us=178, min_us=110, cap_us=230, ramp_up_us_per_s=10.0, free_distance=2.0, stop_distance=0.6,
           slow_distance=1.6, min_valid_ratio=0.3, push_lockout=0.6, stuck_window_s=1.5, stuck_steps=3,
           stuck_step_us=30, stuck_max_us=290, give_up_s=2.0)
INF = math.inf


def test_free_ramps_up_from_last_speed_to_cap():
    p = SpeedPlanner(CFG, start_us=200)
    assert p.step(0.0, True, INF, 0.8, None) == 200
    for i in range(1, 11):
        out = p.step(i * 0.5, True, INF, 0.8, None)
    assert out == 230                                     # capped
    assert p.speed_us == 230


def test_slows_near_obstacles_but_keeps_free_speed():
    p = SpeedPlanner(CFG, start_us=178)
    assert p.step(0.0, True, 1.6, 0.8, None) == 178       # at slow_distance: full speed
    assert p.step(0.1, True, 1.1, 0.8, None) == 110 + (178 - 110) * 0.5
    assert p.step(0.2, True, 0.6, 0.8, None) == 110       # at stop_distance: minimum
    assert p.speed_us == 178                              # remembered speed not lowered


def test_no_ramp_when_sun_blind():
    p = SpeedPlanner(CFG, start_us=178)
    p.step(0.0, True, INF, 0.1, None)
    p.step(5.0, True, INF, 0.1, None)
    assert p.speed_us == 178


def test_stuck_pushes_harder_then_gives_up_and_retries():
    p = SpeedPlanner(CFG, start_us=178)
    outs = [p.step(t * 0.1, True, INF, 0.8, False) for t in range(0, 16)]   # 1.5 s not moving
    assert outs[-1] == 178 + 30 and p.state == 'stuck_push_1'
    for t in range(16, 46):
        out = p.step(t * 0.1, True, INF, 0.8, False)
    assert p.boost_steps == 3 and out == min(178 + 90, 290)
    for t in range(46, 61):
        out = p.step(t * 0.1, True, INF, 0.8, False)
    assert out == 0.0 and p.state == 'gave_up'
    assert p.step(8.5, True, INF, 0.8, None) == 178 + 5   # after give_up_s: start again, no boost (one 0.5 s ramp tick)
    assert p.boost_steps == 0


def test_moving_clears_boost_and_no_push_into_obstacle_or_when_blind():
    p = SpeedPlanner(CFG, start_us=178)
    for t in range(0, 16):
        p.step(t * 0.1, True, INF, 0.8, False)
    assert p.boost_steps == 1
    p.step(1.7, True, INF, 0.8, True)
    assert p.boost_steps == 0
    q = SpeedPlanner(CFG, start_us=178)
    for t in range(0, 40):
        q.step(t * 0.1, True, 0.5, 0.8, False)            # obstacle inside push_lockout
        q.step(t * 0.1 + 0.05, True, INF, 0.1, False)     # sun-blind
    assert q.boost_steps == 0


def test_turning_resets_and_returns_zero():
    p = SpeedPlanner(CFG, start_us=178)
    assert p.step(0.0, False, 0.3, 0.8, False) == 0.0 and p.state == 'turning'


def test_speed_file_roundtrip(tmp_path):
    f = str(tmp_path / 'x' / 'speed.json')
    assert load_speed(f, 178) == 178
    save_speed(f, 205.37)
    assert load_speed(f, 178) == 205.4


def test_moved_by_scan():
    a = np.full(100, 2.0)
    assert moved_by_scan(a, a + 0.001, 0.02) is False
    assert moved_by_scan(a, a - 0.10, 0.02) is True
    b = np.full(100, np.inf)
    assert moved_by_scan(b, b, 0.02) is None
    assert moved_by_scan(np.full(155, np.nan), np.full(269, np.nan), 0.02) is None       # lengths of the run of 29 December 13:32
