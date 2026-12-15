from zane_drive.avoid import decide

CFG = {'forward_speed': 0.15, 'turn_rate': 0.6, 'half_width': 0.23, 'side_margin': 0.05, 'front_x': 0.31,
       'stop_distance': 0.60, 'clear_margin': 0.15, 'steer_distance': 0.60, 'steer_rate': 0.3,
       'steer_speed_factor': 0.7, 'swing_radius': 0.60, 'front_swing_radius': 0.42, 'side_window': 1.5}


def test_clear_drives_forward():
    assert decide([(3.0, 0.0), (0.5, 0.9)], CFG, 0) == (0.15, 0.0, 0)


def test_far_obstacle_left_curves_right_while_driving():
    v, w, t = decide([(1.3, 0.1)], CFG, 0)   # in the steer zone, left half
    assert v > 0 and w < 0 and t == 0


def test_near_obstacle_turns_to_open_side_and_never_reverses():
    pts = [(0.75, 0.0)] + [(0.3, -0.8 - i * 0.01) for i in range(10)]   # wall close on the right
    v, w, t = decide(pts, CFG, 0)
    assert v == 0.0 and w > 0 and t == 1


def test_turn_continues_until_clear_with_margin():
    # obstacle just past the stop zone: a fresh decision would only steer, but a running turn keeps turning
    pts = [(0.31 + 0.60 + 0.08, 0.0)]
    assert decide(pts, CFG, 0)[0] > 0          # not turning yet -> steer while driving
    v, w, t = decide(pts, CFG, 1)
    assert v == 0.0 and w > 0 and t == 1       # turning -> finish the turn


def test_waits_if_bucket_would_swing_into_something():
    assert decide([(0.75, 0.0), (-0.5, 0.2)], CFG, 0)[:2] == (0.0, 0.0)


def test_obstacle_ahead_but_outside_front_sweep_still_turns():
    v, w, t = decide([(0.50, 0.0)], CFG, 0)
    assert v == 0.0 and w != 0.0


def test_never_negative_speed():
    import random
    random.seed(1)
    for _ in range(500):
        pts = [(random.uniform(-2, 3), random.uniform(-2, 2)) for _ in range(30)]
        assert decide(pts, CFG, random.choice((-1, 0, 1)))[0] >= 0.0
