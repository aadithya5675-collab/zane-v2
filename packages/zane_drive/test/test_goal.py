import math

import numpy as np

from zane_drive.goal import goal_step, heading_clear

CFG = {'half_width': 0.24, 'side_margin': 0.0, 'front_x': 0.31, 'back_x': -0.54, 'body_margin': 0.0,
       'pivot_margin': 0.03, 'stop_distance': 0.60, 'steer_distance': 0.60, 'step_deg': 5.0,
       'goal_m': 5.8, 'goal_tol': 0.10, 'goal_turn_deg': 15.0, 'goal_align_deg': 5.0, 'goal_gain': 1.0,
       'goal_max_w': 0.15}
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


def test_at_goal_aligns_then_done():
    kind, ang = goal_step((5.75, 0.02, 0.3), START, NONE, CFG)
    assert kind == 'align' and math.isclose(ang, -0.3)
    assert goal_step((5.75, 0.02, 0.01), START, NONE, CFG) == ('done', 0.0)


def test_past_the_goal_line_stops():
    assert goal_step((5.9, 0.6, 0.0), START, NONE, CFG)[0] == 'done'


def test_start_heading_is_used():
    start = (1.0, 1.0, math.pi / 2)                          # started facing +y
    assert goal_step((1.0, 3.0, math.pi / 2), start, NONE, CFG) == ('steer', 0.0)
    assert goal_step((1.0, 6.8, math.pi / 2), start, NONE, CFG)[0] == 'done'
