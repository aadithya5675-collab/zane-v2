import math

import numpy as np

from zane_drive.goal import at_goal, goal_distance, goal_step, heading_clear, leg_heading, to_odom

CFG = {'half_width': 0.24, 'side_margin': 0.0, 'front_x': 0.31, 'back_x': -0.54, 'body_margin': 0.0,
       'pivot_margin': 0.03, 'stop_distance': 0.60, 'steer_distance': 0.60, 'step_deg': 5.0,
       'goal_m': 5.8, 'goal_tol': 0.05, 'goal_turn_deg': 15.0, 'goal_align_deg': 5.0, 'goal_gain': 1.0,
       'goal_max_w': 0.15, 'goal_near_m': 1.0, 'arc_horizon_s': 1.5, 'arc_dt': 0.05, 'steer_rate': 0.3}
NONE = np.zeros((0, 2))
START = (0.0, 0.0, 0.0)
A, B = (0.0, 0.0), (5.8, 0.0)          # the goal:=5.8 leg


def test_on_the_line_drives_straight():
    assert goal_step((1.0, 0.0, 0.0), B, NONE, CFG) == ('steer', 0.0)


def test_small_offset_steers_gently_back():
    kind, w = goal_step((1.0, 0.3, 0.0), B, NONE, CFG)    # 0.3 m left of the line, 4.8 m to go
    assert kind == 'steer' and -0.15 <= w < 0


def test_large_offset_turns_toward_goal_when_clear():
    kind, ang = goal_step((3.0, 1.5, 0.0), B, NONE, CFG)  # beside an obstacle, 1.5 m left
    assert kind == 'turn' and math.isclose(ang, math.atan2(-1.5, 2.8), abs_tol=1e-6)


def test_goal_way_blocked_keeps_passing():
    box = np.column_stack((np.linspace(0.6, 1.2, 20), np.full(20, -0.8)))   # obstacle right-ahead, where the goal is
    assert goal_step((3.0, 1.5, 0.0), B, box, CFG) == ('steer', 0.0)


def test_cannot_pivot_into_something_beside():
    beside = np.array([[0.0, -0.30], [-0.3, -0.30]])         # right next to the body: a right turn would hit it
    assert not heading_clear(beside, CFG, math.radians(-40), 1.0)


def test_arrival_within_tolerance_or_past_the_line():
    assert at_goal((5.77, 0.03), A, B, CFG)                  # 4 cm off, as in run 01:56 at 13.5 s
    assert at_goal((5.9, 0.6), A, B, CFG)                    # past the goal line, off to the side
    assert not at_goal((5.6, 0.0), A, B, CFG)
    assert not at_goal((5.77, 0.2), A, B, CFG)               # beside the goal, not past it


def test_no_turn_near_the_goal():
    kind, w = goal_step((5.35, -0.20, math.radians(5)), B, NONE, CFG)   # run 01:56 at 11 s: turned +15 deg
    assert kind == 'steer' and 0 < w <= 0.15


def test_start_heading_is_used():
    start = (1.0, 1.0, math.pi / 2)                          # started facing +y
    b = to_odom(start, (5.8, 0.0))
    assert math.isclose(b[0], 1.0, abs_tol=1e-9) and math.isclose(b[1], 6.8)
    assert goal_step((1.0, 3.0, math.pi / 2), b, NONE, CFG) == ('steer', 0.0)
    assert at_goal((1.0, 6.8), (1.0, 1.0), b, CFG) and not at_goal((1.0, 6.7), (1.0, 1.0), b, CFG)


def test_route_legs_turn_right_then_return():
    # arena route 5.8,0 -> 5.8,-4 -> 0,0 (y left, so -4 is to the right)
    w1, w2, home = to_odom(START, (5.8, 0)), to_odom(START, (5.8, -4)), to_odom(START, (0, 0))
    assert math.isclose(math.degrees(leg_heading(w1, w2)), -90)            # turn 90 deg right after the first leg
    assert at_goal((5.6, -4.05), w1, w2, CFG) and not at_goal((5.8, -3.8), w1, w2, CFG)   # past the y = -4 line
    assert not at_goal((5.8, -4.0), w2, home, CFG)                          # the return leg starts there
    assert at_goal((0.03, 0.02), w2, home, CFG) and at_goal((-0.2, 0.3), w2, home, CFG)


def test_goal_distance():
    assert math.isclose(goal_distance((4.8, 0.0), B), 1.0)


def test_goal_curve_into_a_side_object_goes_straight():
    # run 03:02: home to the left, an object 13 cm outside the strip ahead-left; the left curve hit it
    side = np.column_stack((np.linspace(0.40, 0.70, 10), np.full(10, 0.37)))
    pose, b = (0.0, 0.0, 0.0), (5.0, 1.0)                        # goal ~11 deg left -> wants w > 0
    assert goal_step(pose, b, NONE, CFG, 0.45)[1] > 0            # free: curves
    assert goal_step(pose, b, side, CFG, 0.45) == ('steer', 0.0)  # would touch: straight


def test_crumbs_every_step_and_loops_cut():
    from zane_drive.goal import add_crumb
    c = []
    for x in np.arange(0.0, 2.01, 0.05):
        add_crumb(c, (x, 0.0))
    assert len(c) == 7 and c[-1][0] > 1.7               # one every 0.3 m (float steps: 0, 0.3, 0.6, 0.95, ...)
    for x in np.arange(1.75, 0.9, -0.05):              # escape reversed 0.9 m along the same line
        add_crumb(c, (x, 0.0))
    assert max(p[0] for p in c) < 1.3                  # cut back to where it reversed to
    for x in np.arange(1.0, 3.01, 0.05):               # then drove on
        add_crumb(c, (x, 0.0))
    xs = [p[0] for p in c]
    assert xs == sorted(xs) and xs[-1] > 2.7           # one clean way out, no back-and-forth


def test_simplify_keeps_corners():
    from zane_drive.goal import simplify_path
    path = [(x, 0.0) for x in np.arange(0, 5.81, 0.3)] + [(5.8, -y) for y in np.arange(0.3, 4.01, 0.3)]
    out = simplify_path(path, 0.10)
    assert len(out) == 3 and math.isclose(out[1][0], 5.8, abs_tol=0.31) and math.isclose(out[1][1], 0.0, abs_tol=0.31)
    bump = [(0, 0), (1, 0), (1.5, 0.4), (2, 0), (3, 0)]  # a detour round a box is kept
    assert (1.5, 0.4) in simplify_path(bump, 0.10)


def test_from_odom_inverts_to_odom():
    from zane_drive.goal import from_odom
    start = (1.0, 2.0, 0.7)
    p = to_odom(start, (5.8, -4.0))
    q = from_odom(start, p)
    assert math.isclose(q[0], 5.8) and math.isclose(q[1], -4.0)
