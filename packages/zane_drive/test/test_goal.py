import math

import numpy as np

from zane_drive.goal import at_goal, goal_distance, goal_step, heading_clear, leg_heading, to_odom

CFG = {'half_width': 0.24, 'side_margin': 0.0, 'front_x': 0.31, 'back_x': -0.54, 'body_margin': 0.0,
       'pivot_margin': 0.03, 'stop_distance': 0.60, 'steer_distance': 0.60, 'step_deg': 5.0,
       'goal_m': 5.8, 'goal_tol': 0.05, 'goal_turn_deg': 15.0, 'goal_align_deg': 5.0, 'goal_corr_w': 0.35,
       'goal_corr_on_deg': 4.0, 'goal_corr_off_deg': 1.0, 'goal_near_m': 1.0, 'arc_horizon_s': 1.5, 'arc_dt': 0.05,
       'steer_rate': 0.3, 'corner_pass_deg': 20.0, 'corner_blend_deg': 75.0, 'blend_v': 0.28, 'blend_w': 0.45,
       'brake_decel': 0.45, 'brake_latency': 0.12, 'goal_detour_deg': 120.0}
NONE = np.zeros((0, 2))
START = (0.0, 0.0, 0.0)
A, B = (0.0, 0.0), (5.8, 0.0)          # the goal:=5.8 leg


def test_on_the_line_drives_straight():
    assert goal_step((1.0, 0.0, 0.0), B, NONE, CFG) == ('steer', 0.0)


def test_small_offset_holds_heading_larger_corrects():
    assert goal_step((1.0, 0.3, 0.0), B, NONE, CFG) == ('steer', 0.0)        # 3.6 deg off: heading hold
    assert goal_step((1.0, 0.5, 0.0), B, NONE, CFG) == ('steer', -0.35)      # 6 deg off: correct right at 0.35


def test_correction_hysteresis():
    pose = (1.0, 0.2, 0.0)                                                    # 2.4 deg off
    assert goal_step(pose, B, NONE, CFG, correcting=False) == ('steer', 0.0)  # not started below 4 deg
    assert goal_step(pose, B, NONE, CFG, correcting=True) == ('steer', -0.35) # but kept until under 1 deg


def test_large_offset_turns_toward_goal_when_clear():
    kind, ang = goal_step((3.0, 1.5, 0.0), B, NONE, CFG)  # beside an obstacle, 1.5 m left
    assert kind == 'turn' and math.isclose(ang, math.atan2(-1.5, 2.8), abs_tol=1e-6)


def test_goal_way_blocked_turns_just_clear_of_it():
    box = np.column_stack((np.linspace(0.6, 1.2, 20), np.full(20, -0.8)))   # obstacle right-ahead, where the goal is
    kind, ang = goal_step((3.0, 1.5, 0.0), B, box, CFG)                       # goal at -28 deg: blocked
    assert kind == 'turn' and -28 < math.degrees(ang) < -15                    # the clear heading nearest it
    assert heading_clear(box, CFG, ang, 1.2) and not heading_clear(box, CFG, math.atan2(-1.5, 2.8), 1.2)


def test_cannot_pivot_into_something_beside():
    beside = np.array([[0.0, -0.30], [-0.3, -0.30]])         # right next to the body: a right turn would hit it
    assert not heading_clear(beside, CFG, math.radians(-40), 1.0)


def test_arrival_within_tolerance_or_past_the_line():
    assert at_goal((5.77, 0.03), A, B, CFG)                  # 4 cm off, as in run 01:56 at 13.5 s
    assert at_goal((5.9, 0.6), A, B, CFG)                    # past the goal line, off to the side
    assert not at_goal((5.6, 0.0), A, B, CFG)
    assert not at_goal((5.77, 0.2), A, B, CFG)               # beside the goal, not past it


def test_no_turn_near_the_goal():
    # run 01:56 at 11 s: turned +15 deg 0.45 m from the goal; within goal_near_m only heading hold
    assert goal_step((5.35, -0.20, math.radians(5)), B, NONE, CFG) == ('steer', 0.0)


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


def test_corner_kinds():
    from zane_drive.goal import corner_kind
    a, b = (0.0, 0.0), (5.8, 0.0)
    assert corner_kind(a, b, (9.8, 1.0), CFG)[0] == 'pass'                    # 14 deg
    assert corner_kind(a, b, (8.8, -2.5), CFG)[0] == 'blend'                  # -40 deg
    k, d = corner_kind(a, b, (5.8, -4.0), CFG)
    assert k == 'stop' and math.isclose(math.degrees(d), -90)                 # the arena 90 deg right


def test_blend_start_and_braking():
    from zane_drive.goal import blend_start, brake_speed
    assert math.isclose(blend_start(math.radians(60), CFG), 0.28 / 0.45 * math.tan(math.radians(30)))
    assert math.isclose(brake_speed(0.0, 0.2, CFG, 0.22), 0.22)               # at the waypoint: the slowest speed
    assert brake_speed(0.5, 0.45, CFG, 0.22) > 0.45                           # 0.5 m out at cruise: no braking yet
    assert math.isclose(brake_speed(0.15, 0.45, CFG, 0.22), 0.294, abs_tol=0.005)   # 15 cm out: ~0.29 m/s
    assert brake_speed(0.06, 0.45, CFG, 0.22) == 0.22                         # 6 cm out: down to the floor


def test_blocked_goal_way_turns_to_nearest_clear_heading():
    # run 03:44: a line of obstacles across the way to the goal (goal 80 deg left, line 0.7 m out that way)
    from zane_drive.goal import best_heading
    line = np.column_stack((np.linspace(-1.5, 0.9, 40), np.full(40, 0.95)))     # wall on the left, ends at x 0.9
    pose, b = (0.0, 0.0, 0.0), (0.5, 4.0)                                         # goal ~83 deg left, behind the wall
    ang = best_heading(line, CFG, math.atan2(4.0, 0.5), 1.2)
    assert ang is not None and 0 < math.degrees(ang) < 60                         # left, but only round the wall's end
    kind, val = goal_step(pose, b, line, CFG)
    assert kind == 'turn' and math.isclose(val, ang)


def test_no_detour_when_nothing_is_clear():
    from zane_drive.goal import best_heading
    ring = np.column_stack((0.7 * np.cos(np.linspace(0, 2 * np.pi, 120)), 0.7 * np.sin(np.linspace(0, 2 * np.pi, 120))))
    assert best_heading(ring, CFG, 1.0, 1.2) is None


def test_goal_turn_margin_covers_overshoot():
    # 2026-12-22 ping-pong: a heading just clear of an obstacle edge is refused when goal_margin_deg is set
    from zane_drive.goal import clear_with_margin
    box = np.column_stack((np.linspace(0.55, 0.75, 12), np.full(12, 0.30)))   # just outside the left strip edge
    assert heading_clear(box, CFG, 0.0, 1.2)
    assert clear_with_margin(box, dict(CFG, goal_margin_deg=0.0), 0.0, 1.2)
    assert not clear_with_margin(box, dict(CFG, goal_margin_deg=5.0), math.radians(1.0), 1.2)


def test_route_bucket_actions_parse():
    from zane_drive.forward_avoid import ForwardAvoid
    route, actions = ForwardAvoid._parse_route('5.5,0,E;5.5,-4.5,d;back')
    assert route == [(5.5, 0.0, 0.0), (5.5, -4.5, 0.0), ('back',)]
    assert actions == {0: ('EXCAVATE', 0.0), 1: ('DUMP', 0.0)}
    route, actions = ForwardAvoid._parse_route('7,0,E180;7,-5,D180;back')
    assert route == [(7.0, 0.0, 0.0), (7.0, -5.0, 0.0), ('back',)]
    assert actions == {0: ('EXCAVATE', 180.0), 1: ('DUMP', 180.0)}
    route, actions = ForwardAvoid._parse_route('5.5,0;5.5,-4.5,5;back')
    assert route[1] == (5.5, -4.5, 5.0) and actions == {}
