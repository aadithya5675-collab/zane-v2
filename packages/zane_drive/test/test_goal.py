import math

import numpy as np

from zane_drive.goal import at_goal, goal_distance, goal_step, heading_clear

CFG = {'half_width': 0.24, 'side_margin': 0.0, 'front_x': 0.31, 'back_x': -0.54, 'body_margin': 0.0,
       'pivot_margin': 0.03, 'stop_distance': 0.60, 'steer_distance': 0.60, 'step_deg': 5.0,
       'goal_m': 5.8, 'goal_tol': 0.05, 'goal_turn_deg': 15.0, 'goal_align_deg': 5.0, 'goal_gain': 1.0,
       'goal_max_w': 0.15, 'goal_near_m': 1.0}
NONE = np.zeros((0, 2))
START = (0.0, 0.0, 0.0)


def test_on_the_line_drives_straight():
    assert goal_step((1.0, 0.0, 0.0), START, NONE, CFG) == ('steer', 0.0)


def test_small_offset_steers_gently_back():
    kind, w = goal_step((1.0, 0.3, 0.0), START, NONE, CFG)    # 0.3 m left of the line, 4.8 m to go
    assert kind == 'steer' and -0.15 <= w < 0


def test_large_offset_turns_toward_goal_when_clear():
    kind, ang = goal_step((3.0, 1.5, 0.0), START, NONE, CFG)  # beside an obstacle, 1.5 m left
    assert kind == 'turn' and math.isclose(ang, math.atan2(-1.5, 2.8), abs_tol=1e-6)


def test_goal_way_blocked_keeps_passing():
    box = np.column_stack((np.linspace(0.6, 1.2, 20), np.full(20, -0.8)))   # obstacle right-ahead, where the goal is
    assert goal_step((3.0, 1.5, 0.0), START, box, CFG) == ('steer', 0.0)


def test_cannot_pivot_into_something_beside():
    beside = np.array([[0.0, -0.30], [-0.3, -0.30]])         # right next to the body: a right turn would hit it
    assert not heading_clear(beside, CFG, math.radians(-40), 1.0)


def test_arrival_within_tolerance_or_past_the_line():
    assert at_goal((5.77, 0.03), START, CFG)                  # 4 cm off, as in run 01:56 at 13.5 s
    assert at_goal((5.9, 0.6), START, CFG)                    # past the goal line, off to the side
    assert not at_goal((5.6, 0.0), START, CFG)
    assert not at_goal((5.77, 0.2), START, CFG)               # beside the goal, not past it


def test_no_turn_near_the_goal():
    kind, w = goal_step((5.35, -0.20, math.radians(5)), START, NONE, CFG)   # run 01:56 at 11 s: turned +15 deg
    assert kind == 'steer' and 0 < w <= 0.15


def test_start_heading_is_used():
    start = (1.0, 1.0, math.pi / 2)                          # started facing +y
    assert goal_step((1.0, 3.0, math.pi / 2), start, NONE, CFG) == ('steer', 0.0)
    assert at_goal((1.0, 6.8), start, CFG) and not at_goal((1.0, 6.7), start, CFG)


def test_goal_distance():
    assert math.isclose(goal_distance((4.8, 0.0), START, CFG), 1.0)
    assert math.isclose(goal_distance((1.0, 2.0), (1.0, 0.0, math.pi / 2), CFG), 3.8)
