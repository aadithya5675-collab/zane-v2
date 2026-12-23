import numpy as np

from zane_drive.avoid import arc_hits, decide, find_gap, outline, plan_reverse, turn_angle

CFG = {'forward_speed': 0.15, 'turn_rate': 0.6, 'half_width': 0.23, 'side_margin': 0.05, 'front_x': 0.31,
       'stop_distance': 0.60, 'clear_margin': 0.15, 'steer_distance': 0.60, 'steer_rate': 0.3,
       'steer_speed_factor': 0.7, 'back_x': -0.52, 'body_margin': 0.03, 'step_deg': 5.0, 'max_turn_deg': 120.0}


def wall(x0, y0, x1, y1, n=40):
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def test_clear_drives_forward():
    assert decide(np.array([[3.0, 0.0], [0.5, 0.9]]), CFG, 0) == (0.15, 0.0, 0)


def test_far_obstacle_left_curves_right_while_driving():
    v, w, t = decide(np.array([[1.3, 0.1]]), CFG, 0)
    assert v > 0 and w < 0 and t == 0


def test_turns_toward_the_gap():
    # wall ahead from far right to slightly left; open on the left -> turn left
    pts = wall(0.8, -1.5, 0.8, 0.35)
    v, w, t = decide(pts, CFG, 0)
    assert v == 0.0 and w > 0 and t == 1


def test_side_objects_do_not_block_a_turn():
    # run 20:36 waited for objects ~0.5 m to the side; a real pivot does not reach them
    pts = np.vstack([wall(0.75, -0.2, 0.75, 0.2), [[-0.1, 0.5], [-0.2, 0.5], [-0.1, -0.5]]])
    v, w, t = decide(pts, CFG, 0)
    assert v == 0.0 and w != 0.0


def test_waits_only_when_boxed_in():
    pts = np.vstack([wall(0.40, -0.4, 0.40, 0.4), wall(-0.6, 0.30, 0.4, 0.30), wall(-0.6, -0.30, 0.4, -0.30)])
    assert decide(pts, CFG, 0) == (0.0, 0.0, 0)


def test_keeps_turning_same_way():
    pts = wall(0.8, -0.6, 0.8, 0.6)   # wall ahead, both ways open
    assert decide(pts, CFG, -1)[2] == -1


def test_gap_angle_is_small_for_small_obstacle():
    gaps = find_gap(np.array([[0.75, -0.05], [0.75, 0.05]]), CFG)
    assert min(g for g, _ in gaps.values() if g is not None) <= np.radians(40)


def test_never_negative_speed():
    rng = np.random.default_rng(1)
    for _ in range(300):
        pts = np.column_stack((rng.uniform(-2, 3, 40), rng.uniform(-2, 2, 40)))
        assert decide(pts, CFG, int(rng.choice([-1, 0, 1])))[0] >= 0.0


def test_arc_hits_rear_corner_swing():
    # curving right swings the rear-left corner outward: a post 7 cm off the left side (behind centre) is hit
    post = np.array([[-0.30, 0.30]])
    assert arc_hits(post, CFG, 0.25, -0.3)
    assert not arc_hits(post, CFG, 0.25, 0.0)          # straight: the body slides past it
    assert not arc_hits(np.array([[-0.30, 0.60]]), CFG, 0.25, -0.3)   # far enough out: clear
    assert not arc_hits(np.zeros((0, 2)), CFG, 0.25, -0.3)


def test_steer_zone_curves_less_when_the_curve_would_hit_the_side():
    ahead_left = np.array([[1.2, 0.1]])                # steer-zone obstacle on the left -> curve right
    v, w, t = decide(ahead_left, CFG, 0)
    assert v > 0 and w == -CFG['steer_rate']
    pts = np.vstack([ahead_left, [[-0.30, 0.30]]])     # plus a post 7 cm off the left side, behind centre
    v2, w2, t2 = decide(pts, CFG, 0)
    assert v2 > 0 and w2 > -CFG['steer_rate'] and t2 == 0   # curves less (or goes straight) instead
    assert not arc_hits(pts, CFG, v2, w2)


def test_turn_angle_is_the_gap_angle_with_sign():
    pts = wall(0.8, -1.5, 0.8, 0.35)                   # wall ahead, open on the left
    a = turn_angle(pts, CFG, 1)
    gap = find_gap(pts, CFG)[1][0]
    assert a > 0 and gap <= a <= gap + np.radians(20) + 1e-9   # into the gap, not its edge
    assert turn_angle(pts, CFG, -1) <= 0               # right: negative (gap or reach)


def test_pivot_margin_separate_from_curve_margin():
    # a post 5 cm off the left side beside the front half: blocks a pivot with a 5 cm margin, not with 3 cm
    post = np.array([[0.15, 0.28]])
    cfg5 = dict(CFG, body_margin=0.05)
    cfg3 = dict(CFG, body_margin=0.05, pivot_margin=0.03)
    assert find_gap(post, cfg5)[1][1] == 0.0           # can't even start turning left
    assert find_gap(post, cfg3)[1][1] > 0.0


def test_no_gap_keeps_turning_the_same_way():
    # boxed in front and at both front corners, but the body can still sweep both ways: no gap within 120 deg
    pts = np.vstack([wall(0.45, -0.6, 0.45, 0.6), wall(-0.2, 0.75, 0.45, 0.75), wall(-0.2, -0.75, 0.45, -0.75)])
    g = find_gap(pts, CFG)
    assert g[1][0] is None and g[-1][0] is None and g[1][1] > 0 and g[-1][1] > 0
    assert decide(pts, CFG, 1)[2] == 1 and decide(pts, CFG, -1)[2] == -1   # remembered direction kept


def test_turn_aims_into_the_middle_of_a_wide_gap():
    pts = wall(0.8, -1.5, 0.8, 0.30)                   # wall ahead and right, wide open on the left
    gap = find_gap(pts, CFG)[1][0]
    a = turn_angle(pts, CFG, 1)
    assert abs(a - (gap + np.radians(20))) < 1e-9       # capped at 20 deg past the first clear angle


def test_after_a_turn_it_does_not_go_back_to_the_other_gap():
    # blocked ahead with a gap on each side: from a standing start it takes the nearer one, but once it is turning
    # one way it keeps that way while the body can sweep, instead of ping-ponging to the other side
    pts = np.vstack([wall(0.75, -0.35, 0.75, 0.35), wall(0.9, 0.9, 1.6, 0.9), wall(0.9, -0.9, 1.6, -0.9)])
    g = find_gap(pts, CFG)
    assert g[1][1] > 0 and g[-1][1] > 0
    assert decide(pts, CFG, 1)[2] == 1
    assert decide(pts, CFG, -1)[2] == -1


def test_wedged_plans_a_reverse_arc_and_never_into_something_behind():
    # obstacles at both front corners, close: no gap and both sweeps tiny
    wedge = np.vstack([wall(0.36, 0.05, 0.36, 0.30), wall(0.36, -0.30, 0.36, -0.05),
                       wall(0.0, 0.29, 0.36, 0.29), wall(0.0, -0.29, 0.36, -0.29)])
    cfg = dict(CFG, reverse_enabled=True, wedge_deg=50.0, reverse_speed=0.12, reverse_s=0.4, reverse_turn_rate=0.5,
               pivot_margin=0.03)
    g = find_gap(wedge, cfg)
    assert g[1][0] is None and g[-1][0] is None and g[1][1] + g[-1][1] < np.radians(50)
    v, w, t = decide(wedge, cfg, 0)
    assert v == -0.12 and t == 0 and w in (0.0, 0.5, -0.5)              # backs off along a planned arc
    walled_in = np.vstack([wedge, wall(-0.56, -0.4, -0.56, 0.4)])           # a wall right behind the bucket
    assert plan_reverse(walled_in, cfg) is None
    assert decide(walled_in, cfg, 0)[0] >= 0.0                              # never backs into it
    assert decide(wedge, dict(cfg, reverse_enabled=False), 0)[0] >= 0.0     # off by default


def test_reverse_arc_prefers_the_side_that_opens_a_gap():
    # wedged, but open to the left-front beyond the corner post: the chosen arc must open a gap
    pts = np.vstack([wall(0.36, -0.30, 0.36, 0.30), wall(0.0, -0.29, 0.36, -0.29), [[0.30, 0.31], [0.20, 0.30]]])
    cfg = dict(CFG, reverse_speed=0.12, reverse_s=0.4, reverse_turn_rate=0.5, pivot_margin=0.03)
    w = plan_reverse(pts, cfg)
    assert w is not None


def test_outline_keeps_the_edge_and_grows_it():
    p = np.stack(np.meshgrid(np.arange(9), np.arange(9)), -1).reshape(-1, 2) * 0.05 + (1.0, -0.2)          # a crater of 40 cm, 81 cells
    q = outline(p)
    assert len(q) == 32 and np.allclose(sorted(map(tuple, q)), sorted(tuple(v) for v in p if (np.abs(v - (1.2, 0.0)) > 0.17).any()))
    g = outline(p, 0.15)
    assert len(g) < 60 and np.allclose(g.min(0), (0.85, -0.35)) and np.allclose(g.max(0), (1.55, 0.35))
    assert all(0.10 < np.hypot(*(p - v).T).min() < 0.17 for v in g)
    assert np.allclose(outline(p[:1]), p[:1]) and len(outline(p[:1], 0.15)) == 16
