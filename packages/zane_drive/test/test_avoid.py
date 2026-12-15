from zane_drive.avoid import decide

CFG = {'forward_speed': 0.12, 'turn_rate': 0.6, 'half_width': 0.23, 'side_margin': 0.05, 'front_x': 0.31,
       'stop_distance': 0.45, 'swing_radius': 0.60, 'front_swing_radius': 0.42,
       'side_window': 1.5}


def test_clear_drives_forward():
    v, w, t = decide([(2.0, 0.0), (0.5, 0.9)], CFG, 0)
    assert (v, w, t) == (0.12, 0.0, 0)


def test_blocked_turns_to_open_side_and_never_reverses():
    pts = [(0.65, 0.0)] + [(0.3, -0.8 - i * 0.01) for i in range(10)]   # wall close on the right
    v, w, t = decide(pts, CFG, 0)
    assert v == 0.0 and w > 0 and t == 1   # turns left


def test_keeps_turn_direction_until_clear():
    pts = [(0.65, 0.0)] + [(0.3, 0.8 + i * 0.01) for i in range(10)]   # now left looks worse
    v, w, t = decide(pts, CFG, 1)
    assert w > 0 and t == 1


def test_waits_if_bucket_would_swing_into_something():
    v, w, t = decide([(0.65, 0.0), (-0.5, 0.2)], CFG, 0)
    assert (v, w) == (0.0, 0.0)


def test_obstacle_ahead_but_outside_front_sweep_still_turns():
    v, w, t = decide([(0.50, 0.0)], CFG, 0)   # 0.5 m ahead: in the strip, beyond the 0.42 m front sweep
    assert v == 0.0 and w != 0.0
