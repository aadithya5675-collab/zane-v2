"""forward_avoid with forward_avoid_arena.yaml: getting out of soft sand (needs rclpy: runs on the Pi / in WSL)."""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray  # noqa: E402
from zane_drive.goal import from_odom, to_odom, wrap  # noqa: E402

CONF = Path(__file__).parent.parent / 'config'
DT = 0.077


class Rover:
    """The node with a made-up clock, a post 1.5 m ahead on the left (so it steers) and wheels that turn without moving it."""
    def __init__(self, *extra):
        from zane_drive.forward_avoid import US_PER_MPS, ForwardAvoid
        args = ['--ros-args', '--log-level', 'fatal']
        for f in ('forward_avoid.yaml', 'forward_avoid_arena.yaml'):
            args += ['--params-file', str(CONF / f)]
        for v in ('fence:=false', 'fence_m:=0.3', 'fence_stop_m:=0.6', 'dig_step_m:=0.0', 'dig_back_m:=1.6', 'first_way:=false', 'back_out_m:=0.5', 'dump_behind_m:=0.0', 'arena_back:=1.0', 'arena_left:=1.0', 'board_fix:=false', 'dig_pick:=false', 'camera_max_speed:=0.355', 'slow_distance:=1.6', 'ramp_up_us_per_s:=10.0', 'free_distance:=2.0'):
            args += ['-p', v]                                  # the operator sets these in the dashboard; the tests were written for these
        rclpy.init(args=args + ['-p', 'speed_file:=/nonexistent'] + [a for e in extra for a in ('-p', e)])
        self.n, self.t, self.x, self.y, self.us, self.scale = ForwardAvoid(), 100.0, 0.0, 0.0, 0.0, US_PER_MPS
        self.log, self.guess, self.post, self.blind = [], False, (1.5, 0.2), False
        self.n._now = lambda: self.t
        self.n.pub = NS(publish=lambda m: self.log.append((self.t, m.linear.x * US_PER_MPS)))
        self.n.turn_pub = NS(publish=lambda m: None)
        t = NS(transform=NS(translation=NS(x=0.0, y=0.0, z=0.27), rotation=NS(x=0.0, y=0.0, z=0.0, w=1.0)))
        self.n.tf = NS(lookup_transform=lambda *a, **k: t)
        self.n.stm_mode = 'A'
        self._position()                                      # it has been coming long before AUTO: the memory has looked round
        self.n.odom_first_t = 0.0
        self.push = self.n.cfg['min_us'] + self.n.cfg['stuck_step_us'] - 1

    def _position(self):
        self.n._on_odom(NS(pose=NS(pose=NS(position=NS(x=self.x, y=self.y), orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0)), covariance=[0.1 * self.guess])))

    def step(self, position=True, v=0.0, creep=0.0):
        n = self.n
        self.t += DT
        self.x += v * DT
        self.y += creep * DT
        n._on_yaw(Float32(data=0.0))
        us = self.log[-1][1] if self.log else 0.0
        n._on_pulses(Int32MultiArray(data=[int(1500 - us)] * 2))
        if position:
            self._position()
        if n.cfg['use_camera']:
            n._on_cam_status(NS(data='ok 0.50 '))
        a = np.radians(np.arange(-180.0, 180.0))
        r = np.full(360, 2.9)
        r[np.abs(a - math.atan2(self.post[1], self.post[0])) < 0.03] = math.hypot(*self.post)
        m = LaserScan()
        m.header.stamp.sec, m.header.stamp.nanosec = int(self.t), int(self.t % 1 * 1e9)
        m.angle_min, m.angle_increment, m.scan_time = -math.pi, math.radians(1.0), DT
        m.range_min, m.range_max = 0.1, 12.0
        m.ranges = (r * math.inf if self.blind else r).tolist()
        n._scan(m)

    def close(self):
        self.n.destroy_node()
        rclpy.shutdown()


@pytest.fixture(params=[(), ('use_camera:=true',)], ids=['lidar', 'camera'])
def rover(request):
    r = Rover(*request.param)
    yield r
    r.close()


def test_a_push_reaches_the_wheels_and_then_it_escapes(rover):
    for _ in range(int(8 / DT)):
        rover.step()
        if rover.n.esc.active:
            break
    us = [u for _, u in rover.log]
    assert us[3] >= rover.n.cfg['min_us'] - 1                 # it steers, but never under what moves it in sand
    assert max(us) >= rover.push                               # the push arrived, past the steer factor and the camera's speed cap
    assert rover.n.esc.active and rover.t < 106               # still there after pushing: escape, not the same again


def test_a_push_that_works_is_kept_for_a_while(rover):
    while not (rover.log and rover.log[-1][1] >= rover.push):
        rover.step()
        assert rover.t < 105
    x0 = rover.x
    while rover.log[-1][1] >= rover.push:                            # free: 0.5 m/s
        rover.step(v=0.5)
        assert rover.t < 110
    assert 0.25 < rover.x - x0 < 0.8 and not rover.n.esc.active


def test_an_escape_move_that_does_not_move_is_pushed_once_and_then_dropped(rover):
    rover.step(v=0.4)
    n = rover.n
    n.esc.enter(rover.t, 0.0, tuple(n.pose))
    for v in (n.cfg['escape_speed'], -n.cfg['escape_speed']):
        n._reset_stuck()
        n.move, t0, k = (tuple(n.pose), 1.0, rover.t + 9.0, v, 0.0), rover.t, len(rover.log)
        while n.move is not None and n.move[3] * v > 0 and n.turn_pending_since is None:
            rover.step()
            assert rover.t < t0 + 2.0                          # was: 9 s, then the same move again
        assert max(abs(u) for _, u in rover.log[k:]) >= rover.push
        n.turn_pending_since = None


def test_where_a_push_failed_is_an_obstacle_for_a_while(rover):
    n = rover.n
    while not n.esc.active:                                    # nothing to be seen ahead, it pushes and does not move
        rover.step()
        assert rover.t < 106
    n.esc.active, n.move, n.turn_pending_since = False, None, None
    body = (n.cfg['back_x'], n.cfg['front_x'], n.cfg['half_width'], 0.05)

    def ahead(t):
        p = n.wm.update(t, (rover.x - 0.3, rover.y, 0.0), np.zeros((0, 2)), body)          # seen from 30 cm further back
        return ((p[:, 0] > n.cfg['front_x']) & (p[:, 0] < n.cfg['front_x'] + 0.5) & (np.abs(p[:, 1]) < 0.25)).sum()
    assert ahead(rover.t + 1) >= 8 and ahead(rover.t + n.cfg['bump_keep_s'] - 2) >= 8 and ahead(rover.t + n.cfg['bump_keep_s'] + 1) == 0


def test_a_blocked_turn_is_not_just_asked_again(rover):
    n, asked = rover.n, []
    n.turn_pub = NS(publish=lambda m: asked.append(m.data))
    rover.step(v=0.4)

    def over(turned, ok, after):
        n.turn_pending_since = rover.t - after
        n._on_turn_done(Float32MultiArray(data=[-0.3, turned, ok]))
    over(-0.28, 1.0, 1.0)
    over(-0.02, 0.0, 1.0)                                             # called off early: the operator took over, nothing is in the way
    assert not n.esc.active and not n.wm.bumps
    for after, state in ((1.0, 'failed'), (2.6, 'blocked')):          # taken over, or given up by the STM32
        n.bucket_state = 'turned'
        over(-0.02, 0.0, after)
        assert n.bucket_state == state and not n.esc.active
    n.bucket_state = None
    over(-0.02, 0.0, 2.6)                                             # the STM32's time was up: something beside the rover
    assert n.esc.active and n.wm.bumps
    k = len(rover.log)
    rover.step()
    assert all(a > 0 for a in asked) and (asked or rover.log[k][1] != 0.0)      # the other way round, or away from there first
    n.esc.enter(rover.t, 0.0, tuple(n.pose))
    n.esc.next_action = lambda now, *a: (n.esc.__dict__.update(active=False, cooldown_until=now + 10.0), ('exit',))[1]
    n.move = n.turn_pending_since = None
    rover.step()
    assert not n.wm.bumps                                             # it found no way at all: it may have shut itself in


def test_taken_over_by_hand_an_escape_move_is_over(rover):
    rover.step(v=0.4)
    n = rover.n
    n.esc.enter(rover.t, 0.0, tuple(n.pose))
    n.move, n.stm_mode = (tuple(n.pose), 1.0, rover.t + 9.0, -0.18, 0.0), 'M'
    rover.step()
    assert n.move is None and not n.esc.active


def test_held_by_the_collision_monitor_while_pushing_it_escapes(rover):
    while not (rover.log and rover.log[-1][1] >= rover.push):
        rover.step()
    t0 = rover.t
    while not rover.n.esc.active:
        rover.n._on_cm(NS(action_type=3))
        rover.step()
        assert rover.t < t0 + 4


def test_a_post_on_open_ground_is_no_tight_spot(rover):
    turns = []
    rover.n.turn_pub = NS(publish=lambda m: turns.append((m.data, rover.n.esc.active)))
    for _ in range(3):
        rover.step(v=0.4)
    rover.post = (0.85, 0.30)
    while not turns:
        rover.step(v=0.4)
        assert rover.t < 105
    assert 0.0 < abs(turns[0][0]) < 1.0 and not turns[0][1]          # a normal turn past it, no escape move


def test_after_an_escape_the_route_waits_too():
    r = Rover("route:='5.0,3.0'")                                      # 31 deg to the left
    try:
        turns, r.post = [], (2.9, 0.0)
        r.n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        r.step()
        r.n.esc.enter(r.t, 0.5, tuple(r.n.pose))                        # stuck facing another way: here it is free, so the escape ends
        while r.n.esc.active:
            r.step()
            assert r.t < 102
        x0 = r.x
        while not turns:
            r.step(v=0.4)
            assert r.t < 110
        assert r.x - x0 > 0.95 * r.n.cfg['goal_commit_m']
    finally:
        r.close()


def test_a_waypoint_with_something_on_it_counts_when_it_is_near(monkeypatch):
    import zane_drive.forward_avoid as fa
    r = Rover("route:='2.5,0.0;2.5,-3.0'", 'route_plan:=true', 'goal_give_m:=1.2')
    try:
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (0.0, True, 0.0))          # here is as near to it as it gets
        r.post = (2.9, 0.0)
        while r.n.leg == 0:
            r.step(v=0.4)
            assert r.x < 1.8
        assert r.x > 1.3 and not r.n.no_way
    finally:
        r.close()


def test_a_waypoint_inside_a_heap_is_given_up_from_further_off(monkeypatch):
    """2026-12-23: it circled the heap to the end of the run, never nearer than 0.9 m."""
    import zane_drive.forward_avoid as fa
    r = Rover("route:='2.5,0.0;2.5,-3.0'", 'route_plan:=true', 'goal_give_m:=0.8')
    try:
        monkeypatch.setattr(fa, 'plan_grid', lambda pts, pose, g, *a: (0.0, abs(g[0] - pose[0]) < 1.5, 0.0))
        while r.x < 1.1:
            r.step(v=0.4)
        for later, given_up in ((0.3, False), (5.0, False), (4.0, True)):    # 1.4 m before it; a plan is kept for 0.25 s
            r.t += later
            r.n._way()
            assert r.n.no_way == given_up
        r.step()
        assert r.n.arrived or r.n.leg == 1
    finally:
        r.close()


def test_straight_on_that_is_no_longer_free_is_planned_anew(monkeypatch):
    """A plan is kept for 0.25 s; in a narrow gap that ended it asked for turns of 0 deg (3-4 on every route, and each one stops it)."""
    import zane_drive.forward_avoid as fa
    r = Rover("route:='5.0,0.0'", 'route_plan:=true')
    try:
        turns, ahead = [], lambda pts: (np.abs(pts[:, 1]) < 0.1) & (np.hypot(*pts.T) < 1.0)
        r.n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        monkeypatch.setattr(fa, 'plan_grid', lambda pts, *a: (0.5 * ahead(pts).any(), False, 0.0))
        r.post = (0.8, 0.34)                                              # beside it: too near for side_margin, not for route_narrow_m
        while not (r.n.way_seen[3] and r.n.way_seen[0] == r.t):           # planned just now: straight on, through there
            r.step(v=0.4)
            assert r.t < 105
        assert not turns and r.log[-1][1] > 0.0
        r.post = (0.75, 0.0)
        while not turns:
            r.step(v=0.4)
        assert turns[0] == 0.5
    finally:
        r.close()


def test_a_turn_just_planned_is_planned_anew_when_something_comes_into_its_way(monkeypatch):
    import zane_drive.forward_avoid as fa
    r = Rover("route:='5.0,0.0'", 'route_plan:=true')
    try:
        asked = []
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: asked.append(a) or (1.0, False, 0.0))
        for _ in range(4):
            r.step()
        r.n.way_seen = (0.0, None, None, False)
        asked.clear()
        assert r.n._way() == r.n._way() == 1.0 and len(asked) == 1        # kept
        r.n.bare_pts = np.array([[0.2, 0.36]])                            # the front corner swings over it
        assert r.n._way() == 1.0 and len(asked) == 2
    finally:
        r.close()


def test_the_heading_it_has_is_favoured_only_right_after_a_turn(monkeypatch):
    """"A bit further, then turn" won every time: 3 m the wrong way with the goal 60 deg to the side (run 175202, 2026-12-27)."""
    import zane_drive.forward_avoid as fa
    r = Rover("route:='5.0,0.0'", 'route_plan:=true')
    try:
        last = []
        monkeypatch.setattr(fa, 'plan_grid', lambda pts, pose, g, cfg, before, *a: last.append(before) or (0.0, False, 0.0))
        for _ in range(4):
            r.step()
        for driven, planned, favoured in ((0.5, 0.0, True), (1.2, 0.0, False), (1.2, 0.6, True)):      # 0.6: a turn it is about to make is kept
            r.n.turned_at, r.n.way_seen = (r.x - driven, r.y), (r.t - 1.0, r.n.leg, planned, False)
            r.n._way()
            assert (last[-1] is not None) == favoured
    finally:
        r.close()


def test_something_right_behind_the_waypoint_is_no_reason_to_go_round_it():
    r = Rover("route:='2.5,0.0;2.5,-3.0'", 'route_plan:=true')
    try:
        while r.n.leg == 0:
            r.post = (2.95 - r.x, 0.0)                                   # it stops 91 cm before it
            r.step(v=0.4)
            assert r.x < 2.2
        assert r.x > 1.9
    finally:
        r.close()


def test_but_the_bucket_does_not_dig_in_front_of_it():
    r = Rover("route:='2.5,0.0,E;2.5,-3.0'", 'route_plan:=true')
    try:
        while r.n.turn_pending_since is None:
            r.post = (2.95 - r.x, 0.0)
            r.step(v=0.4)
            assert r.x < 2.2
        assert r.x > 1.9 and not r.n.arrived and r.n.bucket_state is None
    finally:
        r.close()


def test_a_turning_place_with_a_rock_beside_it_moves():
    """The turn before the bucket was blocked by it, and a blocked turn ends the route (3 of 28 simulated ones, 2026-12-28)."""
    r = Rover("route:='2.5,0.0,E180;0.0,0.0'", 'route_plan:=true')
    try:
        for _ in range(60):
            r.post = (2.5 - r.x, 0.4)
            r.step(v=0.4 if r.x < 1.3 else 0.0)
        x, y = r.n.route[0][:2]
        assert r.n.leg == 0 and math.dist((x, y), (2.5, 0.0)) <= 0.61 and math.dist((x + 0.12, y), (2.5, 0.4)) > 0.53, (x, y, r.x)
    finally:
        r.close()


@pytest.mark.parametrize('behind, straight', [(1.2, False), (1.9, True)])
def test_it_turns_so_that_the_digging_has_room_behind(behind, straight):
    """Digging backed up 1.35 m in run 173424 (2026-12-22); 0.9 m was all that was asked for."""
    r = Rover("route:='1.0,0.0,E180;0.0,0.0'")
    try:
        asked = []
        r.n.turn_pub = NS(publish=lambda m: asked.append(math.degrees(m.data)))
        while r.n.bucket_state is None:
            r.post = (1.0 + 0.55 + behind - r.x, 0.0)
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            assert r.t < 112
        assert asked and (abs(asked[-1]) > 179) == straight and abs(asked[-1]) >= 119, asked
    finally:
        r.close()


@pytest.mark.parametrize('crater', [True, False], ids=['craters', 'low rocks'])
def test_boxed_in_by_craters_it_gives_them_up_for_a_while(crater):
    """A crossed crater costs 20 points, standing there the run (2026-12-28). Rocks stay what they are."""
    r = Rover('use_camera:=true', "route:='4.0,0.0'", 'route_plan:=true')
    try:
        ring, r.post = [q for a in np.radians(np.arange(0, 360, 3)) for q in (0.85 * math.cos(a), 0.85 * math.sin(a))], (9.0, 9.0)
        for k in range(int(8.0 / DT)):
            r.n._on_craters(NS(data=ring if crater and k * DT > 0.6 else []))
            r.n._on_cam_pts(NS(data=ring if k * DT > 0.6 else []))             # first it takes its place on the route
            r.step(v=0.0)
        assert (r.n.cross_t > r.t) == crater and (len(r.n.cam_pts) == 0) == crater, r.n.cross_t
    finally:
        r.close()


def test_without_a_report_of_the_turn_there_is_no_digging():
    """Which way it faces is not known then. It turns once more, and without a report of that either the route goes on without the dig (operator 2026-12-30)."""
    r = Rover("route:='1.0,0.0,E180'")
    try:
        asked, r.post = [], (9.0, 9.0)
        r.n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        while r.n.bucket_state is None:
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            assert r.t < 112
        while r.n.tries < 1:
            r.step(v=0.0)
            assert r.t < 130
        assert not r.n.goal_done and not asked
        while not r.n.goal_done:
            r.step(v=0.0)
            assert r.t < 150
        assert not asked
    finally:
        r.close()


@pytest.mark.parametrize('rock', [False, True], ids=['free behind', 'rock behind'])
def test_a_blocked_turn_before_digging_does_not_end_the_route(rock):
    r = Rover("route:='1.0,0.0,E180;0.0,0.0'")
    try:
        asked, r.post = [], (9.0, 9.0)
        r.n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        while r.n.bucket_state is None:
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            assert r.t < 112
        for _ in range(int(12.2 / DT)):
            r.step()
        r.post = (-1.0, 0.0) if rock else r.post
        r.step()
        r.n._on_turn_done(Float32MultiArray(data=[math.pi, 2.0, 0.0]))
        for _ in range(int(2.0 / DT)):
            r.step()
        assert asked == ([] if rock else ['EXCAVATE']) and r.n.leg == rock and not r.n.goal_done
    finally:
        r.close()


def test_a_turn_only_point_turns_once_and_drives_on_without_the_bucket():
    r = Rover("route:='1.0,0.0,T180;0.0,0.0'")
    try:
        bucket, turns, r.post = [], [], (9.0, 9.0)
        r.n.bucket_pub = NS(publish=lambda m: bucket.append(m.data))
        r.n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        while not turns:
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            assert r.t < 112
        assert abs(turns[0] - math.pi) < 1e-3 and r.n.leg == 0
        r.n._on_turn_done(Float32MultiArray(data=[turns[0], turns[0], 1.0]))
        for _ in range(int(3.0 / DT)):
            r.step(v=0.0)
        assert r.n.leg == 1 and not r.n.goal_done and not bucket
    finally:
        r.close()


def test_after_the_first_turn_of_a_detour_it_drives_a_while(monkeypatch):
    import zane_drive.forward_avoid as fa
    r = Rover("route:='6.0,0.0'", 'route_plan:=true')
    try:
        turns, r.post = [], (2.9, 0.0)
        r.n.turn_pub = NS(publish=lambda m: turns.append(r.x))
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (1.0, False, 0.0))        # the next plan always wants another turn
        while len(turns) < 2:
            r.step(v=0.4)
            if r.n.turn_pending_since is not None:
                r.n._on_turn_done(Float32MultiArray(data=[1.0, 1.0, 1.0]))
            assert r.t < 110
        assert turns[1] - turns[0] > 0.95 * r.n.cfg['goal_commit_m']
    finally:
        r.close()


@pytest.mark.parametrize('side', (1, -1))
def test_something_in_the_way_is_passed_on_the_planners_side(monkeypatch, side):
    import zane_drive.forward_avoid as fa
    r = Rover("route:='6.0,0.0'", 'route_plan:=true')
    try:
        turns, r.post = [], (0.85, 0.0)
        r.n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (side * 1.2, False, 0.0))
        while not turns:
            r.step()
            assert r.t < 105
        assert abs(turns[0] - side * 1.2) < 1e-6 and not r.n.esc.active
    finally:
        r.close()


def test_a_way_straight_on_never_becomes_a_turn_of_nothing(monkeypatch):
    """arena_sim run 33:5: the plan said straight on, the avoider said blocked, and it asked for 1600 turns by 0 deg."""
    import zane_drive.forward_avoid as fa
    r = Rover("route:='6.0,0.0'", 'route_plan:=true')
    try:
        turns, r.post = [], (0.85, 0.0)
        r.n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (0.0, False, 0.0))
        while not turns:
            r.step()
            assert r.t < 105
        assert abs(turns[0]) > 0.1
    finally:
        r.close()


def test_standing_still_in_a_narrow_gap_it_pushes_and_then_escapes(monkeypatch):
    """arena_sim run 33:27: something stood 9 cm beside its way, so it never found out that it was stuck: 65 s in a soft patch."""
    import zane_drive.forward_avoid as fa
    r = Rover("route:='6.0,0.0'", 'route_plan:=true')
    try:
        r.post, r.n.planner.speed_us = (0.7, 0.34), 230.0
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (0.0, False, 0.0))
        while not r.n.esc.active:
            r.step()
            assert r.t < 106
        us = [u for _, u in r.log]
        assert abs(min(u for u in us if u > 0) - r.n.cfg['min_us']) < 1 and max(us) >= r.push       # slowly through there, then harder, then another way
    finally:
        r.close()


def test_the_bucket_never_works_beside_its_waypoint(monkeypatch):
    import zane_drive.forward_avoid as fa
    r = Rover("route:='2.5,0.0,E;2.5,-3.0'", 'route_plan:=true', 'goal_give_m:=1.2')
    try:
        monkeypatch.setattr(fa, 'plan_grid', lambda *a: (0.0, True, 0.0))
        r.post = (2.9, 0.0)
        for _ in range(400):
            r.step(v=0.4)
            if r.x > 2.0:
                break
        assert r.n.no_way and not r.n.arrived and r.n.bucket_state is None
    finally:
        r.close()


def test_guessed_steps_are_no_movement(rover):
    while not (rover.log and rover.log[-1][1] >= rover.push):         # standing; every third position is a guess, 4 cm further on
        rover.guess = not rover.guess and len(rover.log) % 3 == 0
        rover.step(v=0.5 if rover.guess else 0.0)
        assert rover.t < 103


def test_route_without_a_position_stands_still():
    r = Rover("route:='3,0'")
    try:
        for _ in range(20):
            r.step(v=0.4)
        assert r.log[-1][1] > 150
        for _ in range(25):
            r.step(position=False, v=0.4)
        assert r.log[-1][1] == 0.0
    finally:
        r.close()


def test_with_a_covered_lidar_it_stands_still(rover):
    for _ in range(5):
        rover.step(v=0.4)
    assert rover.log[-1][1] > 150
    rover.blind = True
    rover.step(v=0.4)
    assert (rover.log[-1][1] == 0.0) == (not rover.n.cfg['use_camera'])
    rover.blind = False
    rover.step(v=0.1)
    assert rover.log[-1][1] > 150


def test_with_a_covered_lidar_and_a_camera_it_goes_on_slowly():
    r = Rover('use_camera:=true', "route:='4.0,0.0'")
    try:
        r.post, r.blind = (2.9, 1.5), True
        for _ in range(8):
            r.step(v=0.3)
        assert 150 < r.log[-1][1] <= r.n.cfg['camera_max_speed'] / r.n.cfg['mps_per_us'] + 1
        ok, r.n._on_cam_status = r.n._on_cam_status, lambda m: None              # the camera program says nothing any more
        for _ in range(16):
            r.step(v=0.0)
        assert r.log[-1][1] == 0.0
        r.n._on_cam_status = ok
        for _ in range(4):
            r.step(v=0.3)
        assert r.log[-1][1] > 150
        r.n._on_cam_pts(NS(data=[q for y in np.arange(-0.3, 0.31, 0.05) for q in (r.x + 0.31 + 0.12, y)]))     # a rock right in front, only the camera knows it
        r.step(v=0.0)
        assert r.log[-1][1] <= 0.0
    finally:
        r.close()


def test_creeping_sideways_is_not_driving(rover):
    """Run 173944: 1.6 s at a standstill under 181-200 us, the position crept 5 cm sideways per window, no push came."""
    while not (rover.log and rover.log[-1][1] >= rover.push):
        rover.step(creep=0.12)
        assert rover.t < 103


def test_standing_in_manual_is_no_reason_to_push(rover):
    rover.n.stm_mode = 'M'
    for _ in range(int(3 / DT)):
        rover.step()
    rover.n.stm_mode, k = 'A', len(rover.log)
    for _ in range(int(1 / DT)):                               # (the post is remembered where it was: not further)
        rover.step(v=0.45)
    us = [u for _, u in rover.log[k:]]
    assert max(us) < rover.push and min(us) >= rover.n.cfg['min_us'] - 1 and not rover.n.esc.active


def test_a_corner_curve_ends_with_the_camera_and_with_a_takeover():
    r = Rover('use_camera:=true', "route:='1.0,0.0;2.0,1.0'")
    try:
        for ends in (lambda: setattr(r.n, '_camera_ok', lambda now: False), lambda: setattr(r.n, 'stm_mode', 'M')):
            r.n.stm_mode, r.n._camera_ok, r.n.blend = 'A', lambda now: True, (1.0, 1.0, r.t + 5.0)
            r.step(v=0.2)
            assert r.log[-1][1] > 100 and r.n.blend
            ends()
            r.step()
            assert r.n.blend is None and (r.n.stm_mode == 'M' or r.log[-1][1] == 0.0)      # it drove on blind (GPT-6.3 review)
    finally:
        r.close()


def test_a_push_near_an_obstacle_starts_from_the_slow_speed():
    from zane_drive.speed_plan import SpeedPlanner
    c = dict(min_us=180.0, cap_us=230.0, ramp_up_us_per_s=10.0, free_distance=2.0, slow_distance=1.6, stop_distance=0.6, min_valid_ratio=0.3,
             push_lockout=0.6, stuck_window_s=0.3, stuck_steps=1, stuck_step_us=60.0, stuck_max_us=290.0, give_up_s=2.0, start_us=230.0)
    top = {}
    for push_first in (True, False):
        p = SpeedPlanner(dict(c, push_first=push_first), 230.0)
        top[push_first] = max(p.step(k * DT, True, 0.65, 1.0, False) for k in range(8))
    assert top[True] < 245 and top[False] == 290                # was 290 us at 0.65 m in front of something


def test_it_keeps_further_from_what_the_camera_mapped_and_plans_round_it():
    r = Rover('use_camera:=true', "route:='4.0,0.0'", 'route_plan:=true', 'camera_grow_m:=0.15')
    try:
        r.post = (2.9, 1.5)
        r.step()
        r.n._on_cam_pts(NS(data=[2.0, 0.0, 2.0, 0.1, 0.25, 0.30]))         # a crater 2 m ahead that the lidar cannot see, a rock right beside it
        p = r.n._camera_points(r.t)
        assert abs(p[:, 0].max() - 2.15) < 1e-6 and abs(p[:, 1].max() - 0.45) < 1e-6
        assert not ((p[:, 0] > -0.54) & (p[:, 0] < 0.31) & (np.abs(p[:, 1]) < 0.24)).any()          # nothing under itself
        assert p[(p[:, 0] < 1) & (np.abs(p[:, 1]) < 0.12)].size == 0 and len(p[p[:, 0] < 1]) > 9    # what is beside it does not get in front of it
        r.n._on_cam_pts(NS(data=[2.0, 0.0, 2.0, 0.1]))
        for _ in range(4):                                                 # it plans every 0.25 s
            r.step()
        way = r.n._way()
        assert way is not None and abs(way) > 0.1                          # not straight through it, though it is more than 1.2 m away
    finally:
        r.close()


def test_the_ring_round_a_camera_hazard_does_not_hold_it_for_ever():
    """arena_sim run 33:3: a (false) crater 10 cm beside each side, the 8 cm ring touched the rover, and it stood there for 188 s."""
    r = Rover('use_camera:=true', 'camera_grow_m:=0.08')
    try:
        r.post, n = (2.9, 1.5), r.n
        n._on_cam_pts(NS(data=[v for x in np.arange(-0.6, 0.4, 0.05) for y in (0.34, -0.34) for v in (x, y)]))
        r.step()
        n.esc.enter(r.t, 0.0, tuple(n.pose))
        for _ in range(int(2 / DT)):
            r.step()
            if n.move is not None or n.turn_pending_since is not None:
                break
        assert n.move is not None or n.turn_pending_since is not None          # it goes on
    finally:
        r.close()


def test_the_route_is_driven_again_and_again():
    """Dig, dump, back to the start, and again until AUTO is switched off (operator 2026-12-29: no time limit)."""
    r = Rover("route:='3,0,E;1.5,0,D;0,0'", 'loop:=true')
    try:
        bucket, r.post, n = [], (9.0, 9.0), r.n
        n.bucket_pub = NS(publish=lambda m: bucket.append((round(r.t - n.start_t), m.data)))
        def drive(until):
            while not until():
                go = n.goal_start is not None and not n.arrived and not n.goal_done and n._leg()[1][0] - r.x
                if n.bucket_state == 'running' and r.t - n.bucket_t > 5.0:
                    n._on_bucket_done(NS(data=bucket[-1][1] + ' OK'))
                r.step(v=math.copysign(0.3, go) if go and abs(go) > 0.02 else 0.0)
                assert r.t < 1500
        drive(lambda: n.lap == 2)
        assert [b for _, b in bucket] == ['EXCAVATE', 'DUMP'] and abs(r.x) < 0.6 and n.leg == 0 and n.route == n.plan
        n.route[0] = (2.8, 0.0, 0.0)                              # moved for its room: only for this round
        drive(lambda: n.lap == 3)
        assert n.route[0] == (3.0, 0.0, 0.0) and not n.asked_for
        drive(lambda: r.t - n.start_t > 660)                      # past the 10 minutes it used to stop at
        assert not n.goal_done and n.lap > 10
    finally:
        r.close()


def test_the_fence_stands_where_the_glass_wall_is():
    """Operator 2026-12-29: the arena's walls are glass. Known size and own position only."""
    r = Rover("route:='7,0'", 'fence:=true', 'arena_left:=0.8')
    try:
        r.post, r.blind = (9.0, 9.0), True                        # the lidar gets nothing back at all
        r.step()
        r.step()
        p = r.n.bare_pts
        assert not len(p)                                         # and without any echo it still counts as blind
        r.blind = False
        r.step()
        p = r.n.bare_pts
        assert abs(p[:, 1].max() - 0.5) < 0.01 and abs(p[:, 0].min() + 0.7) < 0.01
    finally:
        r.close()


def test_a_waypoint_near_the_fence_is_moved_to_where_it_can_get():
    route = "route:='7.2,0,E90;0,-2.85,D-112;0,0'"
    r = Rover(route)
    try:
        assert r.n.route == r.n.plan                              # nothing without the fence
    finally:
        r.close()
    r = Rover(route, 'fence:=true')
    try:
        n, c = r.n, r.n.cfg
        x0, x1, y0, y1 = 0.3 - 1.0, 9.0 - 1.0, 1.0 - 5.0 + 0.3, 1.0 - 0.3
        assert n.plan[0] == (7.2, 0.0, 0.0)                       # the angles of the bucket go by the way as given
        for x, y, _ in n.route:
            assert min(x - x0, x1 - x, y - y0, y1 - y) > c['front_x'] + c['stop_distance']
        assert n.route[0][0] > 6.5 + 0.5 and max(math.dist(a[:2], b[:2]) for a, b in zip(n.route, n.plan)) < 0.6           # still in the excavation zone
    finally:
        r.close()


def test_the_fence_moves_no_waypoint():
    r = Rover("route:='7.3,0,E90;0,-2.85,D-112;0,0'", 'fence:=true')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        n.esc = None                                              # its grid does not follow a jump
        for r.x, r.y, n.leg in ((6.0, 0.0, 0), (1.2, -2.6, 1)):
            for _ in range(20):
                r.step()
            assert len(n.bare_pts) and not n.asked_for
    finally:
        r.close()


@pytest.mark.parametrize('rock, moved, other_way', [((9.0, 9.0), False, False), ((7.0, 0.3), True, False)])
def test_it_picks_a_dig_point_with_room(rock, moved, other_way):
    r = Rover("route:='7,0,E90;0,0'", 'dig_pick:=true')
    try:
        r.post, r.x, n = (99.0, 99.0), 0.0, r.n
        r.step()
        r.x = 5.0
        r._position()
        n.cam_seen = np.array([(rock[0] - 5.0 + a, rock[1] + b) for a in (-0.1, 0.0, 0.1) for b in (-0.1, 0.0, 0.1)])
        n._make_room(n._rpose())
        x, y, _ = n.route[0]
        assert (0 in n.asked_for) == moved and (0 in n.other_way) == other_way
        if moved:
            assert math.dist((x, y), rock) > 0.55 and 6.8 < x < 7.25 and math.dist((x, y), (7, 0)) < 1.5
            k = n.route[0]
            n._make_room(n._rpose())
            assert n.route[0] == k                                # it stays with that
    finally:
        r.close()


def test_it_digs_the_other_way_where_only_that_fits():
    r = Rover("route:='7,0,E90;0,0'", 'dig_pick:=true')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        r.x, r.y = 5.5, -1.0
        r._position()
        # two posts it cannot turn between, but back up between, and a row across 2 m to the right
        rocks = [(6.65, 0.4), (7.45, 0.4)] + [(x, -2.0) for x in np.arange(6.0, 8.0, 0.1)]
        n.cam_seen = np.array(rocks) - (r.x, r.y)
        n._make_room(n._rpose())
        x, y, _ = n.route[0]
        assert n.other_way == {0} and 6.5 < x < 7.7 and y + 1.5 + 0.55 < 0.71           # facing right, its crawl ends inside the wall at the left
    finally:
        r.close()


def test_the_other_way_is_a_turn_to_the_other_side():
    turns = {}
    for other in (False, True):
        r = Rover("route:='7,-1.5,E102;0,0'")
        try:
            r.post, n = (99.0, 99.0), r.n
            r.step()
            n.turn_pub = NS(publish=lambda m: turns.setdefault(other, m.data))
            n.other_way = {0} if other else set()
            r.x, r.y = n._leg()[1]
            for _ in range(20):
                r.step()
        finally:
            r.close()
    assert abs(math.degrees(turns[False]) - 90) < 15 and abs(math.degrees(turns[True]) + 90) < 15


@pytest.mark.parametrize('angle, turn', [(180, 90), (90, None)])
def test_the_turn_before_the_bucket_counts_from_the_leg(angle, turn):
    """Not from the way it came in: after a rock that was up to 60 deg off, and the bucket worked outside its zone (simulated 2026-12-28)."""
    r = Rover(f"route:='1,0;1,-1,D{angle}'")                     # the helper always looks along x: 90 deg left of the second leg
    try:
        turns, bucket, r.post, n = [], [], (9.0, 9.0), r.n
        n.turn_pub, n.bucket_pub = NS(publish=lambda m: turns.append(math.degrees(m.data))), NS(publish=lambda m: bucket.append(m.data))
        while not turns and not bucket:
            r.step(v=0.4 * (n.leg == 0), creep=-0.4 * (n.leg == 1 and not n.arrived))
            assert r.t < 130
            turns = [a for a in turns if n.leg == 1 and n.arrived]           # not the one towards the second leg
        assert (abs(turns[0] - turn) < 1 and not bucket) if turn else (bucket == ['DUMP'] and not turns), (turns, bucket)
    finally:
        r.close()


def test_what_its_own_bucket_left_is_no_obstacle():
    """In the second round it kept 0.8 m away from its own berm (simulated 2026-12-28), and backed out before the hollow of its turn there (16:53, 2026-12-30)."""
    r = Rover('use_camera:=true', "route:='1,0,D;3,0'")
    try:
        r.post, n = (9.0, 9.0), r.n
        left = lambda: n._camera_points(r.t) is not None and {round(float(q[0] + r.x)) for q in n.cam_seen}
        while n.bucket_state != 'running':
            r.step(v=0.4 * (not n.arrived))
            assert r.t < 130
            if n.bucket_state is None:
                n._on_cam_pts(NS(data=[0.4, 0.4, 1.3, 0.3, 2.3, 0.4]))    # beside where the bucket will be, where it turns, and somewhere else
                assert n.arrived or left() == {0, 1, 2}
        assert left() == {2}
    finally:
        r.close()


def test_after_the_turn_the_bucket_stands_on_its_waypoint():
    """The turn goes round pivot_x and carried it 10 to 37 cm away from the dump (2026-12-30)."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0,0'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        assert n.route[1][:2] == (0.0, -3.3)                      # and the fence does not move it
        for n.leg, th in ((0, 0.1), (1, -2.9)):
            n.odom_pose = (3.0, -2.0, th)
            (x, y), h, p = n._leg()[1], n._facing(False), n.cfg['pivot_x']
            x, y = x + p * math.cos(th) - p * math.cos(h), y + p * math.sin(th) - p * math.sin(h)            # turned from th to h round that point
            off = np.subtract((x, y), n.route[n.leg][:2])
            assert abs(off[1]) < 0.01 and (-0.1 if n.leg == 0 else -1e-6) < off[0] < 1e-6 and p < 0, off       # the dig: as far as the far wall lets it
    finally:
        r.close()


def test_it_aims_no_nearer_to_the_fence_than_its_front_can_get():
    """Coming straight at the wall it had to stop 24 cm behind the dump point, 9 cm from the fence: it circled there for minutes (simulated 2026-12-30)."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0,0'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        n.leg, front = 1, n.cfg['front_x']
        for deg in (-90, -120, -162):
            n.odom_pose = (0.5, -2.0, math.radians(deg))
            y, u, v = n._leg()[1][1], math.cos(math.radians(deg)), math.sin(math.radians(deg))
            free = min((-3.95 - y - s * u) / v for s in (-0.36, 0.36)) - front                    # what the strip ahead has up to the fence at -3.95
            assert 0.25 <= free < 0.35, (deg, y, free)
    finally:
        r.close()


def test_only_the_bucket_comes_nearer_to_the_fence():
    """The way back to the start ended 28 cm from the fence too, in front of the board: up to five back-outs there (simulated 2026-12-30)."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0.05,0.05'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85')
    try:
        assert r.n.within[1][:2] == (0.0, -3.3) and r.n.within[2][1] == pytest.approx(0.65 - 0.32 - 0.6 - 0.05)
    finally:
        r.close()


def test_a_dig_place_it_left_stays_left():
    """Two places blocked in turn by marks that come and go, and one echo of the sand far ahead: it changed for each (simulated 2026-12-30)."""
    r = Rover("route:='6.6,-1.15,E90;0,0'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85', 'dig_step_m:=0.5', 'dig_back_m:=0.7')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        r.x, r.y = 4.6, -1.0
        r._position()
        n.cam_seen, n.bare_pts = np.zeros((0, 2)), np.array([(2.0, -0.15)])
        n._make_room(n._rpose())
        assert n.route[0][:2] == n.within[0][:2]                  # one echo 2 m off is no thing
        places = [n.route[0][:2]]
        for k in range(16):
            n.cam_seen = np.array([n.route[0][:2]]) - (r.x, r.y) + (0.0, 0.05)                        # where it wants to dig now there is a mark, elsewhere none
            n._make_room(n._rpose())
            places.append(n.route[0][:2])
        assert len(set(places)) == len([a for a, b in zip(places, places[1:]) if a != b]) + 1, places          # never back to one it left
    finally:
        r.close()


def test_the_dig_place_does_not_jump_while_it_drives_up():
    """With no really free place it changed between two of them, every half second (simulated 2026-12-30)."""
    r = Rover("route:='6.6,-1.15,E90;0,0'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85', 'dig_step_m:=0.5', 'dig_back_m:=0.7')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        rng, places = np.random.default_rng(3), []
        things = np.array([(x, y) for x in np.arange(5.6, 7.6, 0.55) for y in np.arange(-3.9, 0.7, 0.55)])
        n.dug = [(6.5, -2.0)]
        for k in range(12):                                       # what it sees shakes by 3 cm
            r.x, r.y = 4.6 + 0.1 * k, -1.0 - 0.05 * k
            r._position()
            n.cam_seen = things + rng.normal(0, 0.03, things.shape) - (r.x, r.y)
            n._make_room(n._rpose())
            places.append(n.route[0][:2])
        assert len(set(places)) <= 2, places
    finally:
        r.close()


def test_the_bumper_comes_nearer_to_the_fence_than_to_a_thing():
    r = Rover("route:='0,-3.3'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_left:=0.85')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        for x, y, h, at in ((0.0, 0.0, math.pi / 2, 0.65 + 0.35), (6.0, 0.0, 0.0, 2.0),           # to the wall at the left; the far one is the glass itself;
                            (3.0, 0.25, math.radians(4.0), 1.52)):                                # and along the fence: beside it, it keeps away as from a thing
            n.odom_pose, r._position = (x, y, h), lambda: None
            r.step()
            p = n.bare_pts[(np.abs(n.bare_pts[:, 1]) < 0.3) & (n.bare_pts[:, 0] > 0.0)]
            assert abs(p[:, 0].min() - at) < 0.02, (p[:, 0].min(), at)
    finally:
        r.close()


def test_each_pit_is_a_step_from_the_others():
    """Operator 2026-12-30: about 0.5 m from where it dug first, so that it digs evenly in all rounds."""
    r = Rover("route:='6.6,-1.15,E90;0,0'", 'fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85', 'dig_step_m:=0.5', 'dig_back_m:=0.7')
    try:
        r.post, n = (99.0, 99.0), r.n
        r.step()
        r.x, r.y = 5.0, -1.0
        r._position()
        n.bare_pts, spots = np.zeros((0, 2)), []
        for lap in range(4):
            n.route, n.asked_for, n.other_way = list(n.within), set(), set()
            n._make_room(n._rpose())
            spots.append(n.route[0][:2])
            n.dug.append(n._pit(spots[-1], n._facing(0 in n.other_way)))
        assert spots[0] == n.within[0][:2] and 0.45 < math.dist(*spots[:2]) < 0.75                        # the first where it was told to
        assert min(math.dist(a, b) for i, a in enumerate(n.dug) for b in n.dug[:i]) > 0.45, n.dug
        assert min(math.dist((x, y - 0.12), k) for i, (x, y) in enumerate(spots[:3]) for k in n.dug[:i]) > 0.5, spots                       # standing on fresh sand
        assert all(6.1 < x < 7.2 and -3.4 < y < 0.1 for x, y in spots)
    finally:
        r.close()


def test_faster_only_on_its_own_clear_track_of_an_earlier_round():
    """Operator 2027-01-01: later rounds faster where one before found nothing."""
    r = Rover("route:='6,0;0,0'", 'loop:=true', 'first_way:=true', 'use_camera:=true', 'known_speed:=0.45')
    try:
        n, r.post = r.n, (99.0, 99.0)
        for _ in range(3):
            r.step()
        n.been = {(1, n.leg): [(0.3 * k, 0.0) for k in range(14)]}                    # up to 3.9 m
        slow, fast = n.cfg['camera_max_speed'], n.cfg['known_speed']
        assert n._top_speed() == slow                                                # the first round
        n.lap = 2
        assert n._top_speed() == fast
        n.been = {(2, n.leg): n.been[1, n.leg]}; assert n._top_speed() == slow         # only this round's own track
        n.lap = 3; assert n._top_speed() == fast                                     # the second round's counts in the third
        r.step(); assert r.log[-1][1] > 1.1 * slow / n.cfg['mps_per_us']              # it reaches the wheels
        for name, value in (('cam_bad', 1.0), ('cam_seen', np.array([[1.2, 0.4]])), ('bare_pts', np.array([[1.5, -0.3]])), ('odom_pose', (1.0, 0.4, 0.0)),
                            ('odom_pose', (1.0, 0.0, 0.5)), ('odom_pose', (3.2, 0.0, 0.0)), ('been', {})):      # blind, a mark, an echo, beside it, turned off it, its end, none
            old = getattr(n, name)
            setattr(n, name, value); assert n._top_speed() == slow, name
            setattr(n, name, old); assert n._top_speed() == fast, name
    finally:
        r.close()


def test_the_second_round_keeps_to_the_way_of_the_first(monkeypatch):
    """Operator 2026-12-30: in the first run it has the path without obstacles, after that it should follow it."""
    from zane_drive import forward_avoid as fa
    r, lanes = Rover("route:='3,0,E;0,0'", 'loop:=true', 'first_way:=true', 'route_plan:=true'), {}
    monkeypatch.setattr(fa, 'plan_grid', lambda *a: (lanes.setdefault((r.n.lap, r.n.leg), a[7] + (r.x, 0.0)), (0.0, False, 0.0))[1])
    try:
        n, r.post = r.n, (99.0, 99.0)
        n.bucket_pub = NS(publish=lambda m: None)
        while len(lanes) < 4:
            go = n.goal_start is not None and not n.arrived and n._leg()[1][0] - r.x
            if n.bucket_state == 'running':
                n._on_bucket_done(NS(data='EXCAVATE OK'))
            r.step(v=math.copysign(0.4, go) if go and abs(go) > 0.02 else 0.0)
            assert r.t < 200
        assert not len(lanes[1, 0]) and not len(lanes[1, 1])      # none in the first round
        for p in (lanes[2, 0], lanes[2, 1]):
            assert len(p) > 7 and np.abs(p[:, 1]).max() < 0.01 and p[:, 0].min() < 0.9 and 2.3 < p[:, 0].max() < 3.1, p
    finally:
        r.close()


def test_people_behind_the_glass_are_no_hazards():
    r = Rover("route:='7,0'", 'use_camera:=true', 'fence:=true', 'arena_left:=0.8', 'first_way:=true')
    try:
        n, r.post = r.n, (99.0, 99.0)
        for _ in range(60):
            r.step(v=0.4)
        crater = [(1.6 + 0.05 * i, -0.2 - 0.05 * j) for i in range(4) for j in range(6)]                  # reaches out of its way
        rock, legs = [(0.8, 0.1)], [(2.0, 1.0), (2.05, 1.0)]
        n._on_craters(NS(data=np.ravel(crater).tolist()))
        n._on_cam_pts(NS(data=np.ravel(crater + rock + legs).tolist()))
        near = lambda q: len(n.cam_pts) and np.hypot(*(n.cam_pts - q).T).min() < 0.01
        assert not near(legs[0]) and near(crater[0]) and near(crater[-1]) and near(rock[0]) and n.dips
        zone = [(0.6, -0.9), (8.2, -0.5)]                         # no craters by the start and where it digs: hollows beside heaps
        n._on_craters(NS(data=np.ravel(crater + zone).tolist()))
        n._on_cam_pts(NS(data=np.ravel(crater + zone + rock).tolist()))
        assert not near(zone[0]) and not near(zone[1]) and near(crater[0]) and near(rock[0])
        hole = [(r.x + 1.0 + 0.05 * i, 0.0) for i in range(4)]    # on the map when it drives over it: no free way for the next rounds
        for _ in range(60):
            n._on_craters(NS(data=np.ravel(hole).tolist()))
            n._on_cam_pts(NS(data=np.ravel(hole).tolist()))
            r.step(v=0.4)
        assert r.x > hole[-1][0] + 0.5 and np.abs(np.array(n.trail[0])[:, 0] - hole[1][0]).min() > 0.3 and len(n.holes) == 4
    finally:
        r.close()


def test_a_crater_stays_on_the_map_for_the_whole_run():
    """The map forgets after a minute and the camera misses about every other one: it drove over the same crater in every round (17:33 on 2026-12-30)."""
    r = Rover("route:='7,0'", 'use_camera:=true', 'keep_craters:=true', 'felt_deg:=12.0', *ARENA)
    try:
        n, r.post = r.n, (99.0, 99.0)
        seen = [(1.5 + 0.05 * i, -0.6 + 0.05 * j) for i in range(4) for j in range(4)]

        def look(marks, far=0.0):
            while True:
                for on in n._on_craters, n._on_cam_pts:
                    on(NS(data=np.ravel(marks).tolist()))
                if r.x >= far:
                    return
                r.step(v=0.4)
        near = lambda x, y: np.hypot(*(n.holes - (x, y)).T).min(initial=9.0) < 0.1
        r.step()
        look(seen, 3.3)
        look([])
        assert near(1.5, -0.6) and not near(1.0, 0.0)
        n._on_serial(NS(data='ms=1,mode=A,most=8.0'))             # sand
        assert not n.felt
        n._on_serial(NS(data='ms=1,mode=A,nose=-15.0,side=4.0'))
        at = r.x - 0.12
        look([])
        assert len(n.felt) == 1 and not near(at, 0.0)             # still on it: that would only wedge it
        look([], at + 1.3)
        assert near(at, 0.0)
        look([(x, y + 0.2) for x, y in seen])                     # there again, seen a little beside: that one, not both
        assert near(1.5, -0.4) and not near(1.5, -0.6) and near(at, 0.0)
        n._on_flat(NS(data=[1.55, -0.35]))                        # the TF-Luna saw flat sand there (camera_hazards, luna_act): forgotten, the other one stays
        look([])
        assert not near(1.5, -0.4) and near(at, 0.0)
    finally:
        r.close()


@pytest.mark.parametrize('ahead, beside, out', [(0.60, None, 0.10), (0.53, None, 0.20), (0.55, (0.15, 0.42), 0.35), (0.55, (0.02, 0.42), 0.50)])
def test_it_backs_out_as_little_as_it_has_to(ahead, beside, out):
    """10 or 20 cm were enough for 15 of the 19 back-outs of 2026-12-30, one needed 50: with 35 at most it drove across the crater it stood at."""
    r = Rover("route:='5,0'", 'use_camera:=true')
    try:
        said, disc = [], lambda x, y, a: [(x + i * 0.04, y + j * 0.04) for i in range(-9, 10) for j in range(-9, 10) if math.hypot(i, j) * 0.04 <= a]
        r.n.get_logger = lambda: NS(**{k: lambda m, **_: said.append(m) for k in ('info', 'warn', 'error', 'debug')})
        hole = disc(ahead, 0.0, 0.2) + ([q for e in (-1, 1) for q in disc(beside[0], e * beside[1], 0.1)] if beside else [])
        r.post, hole = (99.0, 99.0), np.ravel(hole).tolist()
        while r.t < 103 and not any('backing out' in m for m in said):
            r.n._on_craters(NS(data=hole))
            r.n._on_cam_pts(NS(data=hole))
            r.step()
        assert any(f'backing out {out:.2f} m' in m for m in said), said
    finally:
        r.close()


@pytest.mark.parametrize('asked, stops', [(0.1, 0.05), (0.35, 0.27)])
def test_backing_out_ends_before_it_rolls_on(asked, stops):
    """In the sand it rolled on 8 cm: 0.20 asked, 0.19 to 0.33 driven (2026-12-30)."""
    r = Rover()
    try:
        n, r.post = r.n, (99.0, 99.0)
        r.step()
        n.esc.lead(r.t, 0.0, tuple(n.pose), [('R', asked, 0.0)])
        n._escape(r.t, 0.0)
        while n.move is not None:
            r.step(v=-0.1)
            assert r.t < 120
        assert abs(-r.x - stops) < 0.02, r.x
    finally:
        r.close()


ARENA = ('fence:=true', 'fence_m:=0.2', 'fence_stop_m:=0.25', 'arena_back:=1.4', 'arena_left:=0.85')


def test_the_dump_point_is_where_the_sand_lands():
    """The judges give the middle of the berm. The rover stood there and the sand landed 55 cm behind it, on the edge of what counts (2026-12-30)."""
    berm = (-0.4, -3.4)
    r = Rover(f"route:='6.6,-1.1,E90;{berm[0]},{berm[1]},D-112;0.05,0.05'", 'loop:=true', 'dump_behind_m:=0.55', *ARENA)
    try:
        n, r.post, turns, r._position = r.n, (99.0, 99.0), [], lambda: None
        n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        r.step()
        n.leg = 1
        h, stand = n._facing(False), np.array(n.within[1][:2])
        end = stand - 0.55 * np.array((math.cos(h), math.sin(h)))
        assert math.dist(end, berm) < 0.03, (stand, end)
    finally:
        r.close()


@pytest.mark.parametrize('off, rock', [(-0.26, None), (-0.12, None), (0.0, None), (0.12, None), (0.26, None), (0.2, -0.75), (-0.2, 0.45)])
def test_turned_for_the_dump_it_drives_the_bucket_over_the_place(off, rock):
    """It stood 8 to 26 cm too far ahead or back, along the way it faced (simulated 2026-12-30). rock: something stands where it would drive: then it dumps as it is."""
    r = Rover("route:='6.6,-1.1,E90;-0.4,-3.4,D-112;0.05,0.05'", 'loop:=true', 'dump_behind_m:=0.55', *ARENA)
    try:
        n, asked, r._position = r.n, [], lambda: None
        r.post = (99.0, 99.0)
        r.step()
        n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        n.leg, n.arrived, n.bucket_state = 1, True, 'turned'
        h, at, v, t0, went = n._facing(False), off, 0.0, r.t, 0.0
        u, stand = np.array((math.cos(h), math.sin(h))), np.array(n.within[1][:2])
        r.post = (rock, 0.0) if rock else r.post
        r.log.append((r.t, 0.0))                                  # it stands
        while not asked:
            us = r.log[-1][1]
            v += (math.copysign(0.32, us) * (abs(us) > 185) - v) * DT / 0.25              # it takes a while to get going and rolls on
            at, went = at + v * DT, max(went, abs(at - off))
            n.odom_pose, n.odom_t = (*(stand + at * u), h), r.t
            r.step()
            assert r.t < t0 + 6.0
        assert asked == ['DUMP'] and (went < 0.01 if rock or not off else abs(at) < 0.06), (at, went)
    finally:
        r.close()


@pytest.mark.parametrize('sees, wrong', [(True, False), (False, False), (False, True)])
def test_a_tag_on_a_board_puts_the_dump_right(sees, wrong):
    """Two dumps were 60 and 75 cm apart (1 January, midday, the lidar saw nothing). Turned to the left wall it waits for a look at the tag there, 1.5 s at most, and then
    drives the bucket over the real place. wrong: one it cannot believe is no look."""
    r = Rover("route:='6.6,-1.1,E90;-0.4,-3.4,D-112;0.05,0.05'", 'loop:=true', 'dump_behind_m:=0.55', 'tag_cm:=18.0', 'board_left_1:=0.6', 'board_left_off:=0.3', *ARENA)
    try:
        n, asked, r._position = r.n, [], lambda: None
        r.post = (99.0, 99.0)
        r.step()
        n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        n.leg, n.arrived, n.bucket_state, n.turned_t = 1, True, 'turned', r.t
        h, off, v, t0, start = n._facing(False), 0.4, 0.0, r.t, n.goal_start
        u, stand = np.array((math.cos(h), math.sin(h))), np.array(n.within[1][:2])
        board = np.array((n.cfg['board_left_1'] - n.cfg['arena_back'], n.cfg['arena_left'] - n.cfg['board_left_off']))
        n.tags.then, n.tags.odo = r.t - 100.0, tuple(n.goal_start)          # 100 s without a look
        r.log.append((r.t, 0.0))
        true = stand + off * u                                    # really 40 cm nearer to the left wall than it thinks
        if wrong:
            n._on_tags(Float32MultiArray(data=[*stand, h, 21.0, 9.0, 9.0]))
        while not asked:
            us = r.log[-1][1]
            v += (math.copysign(0.32, us) * (abs(us) > 185) - v) * DT / 0.25
            true = true + v * DT * u
            n.odom_pose, n.odom_t = (*(true - 0.4 * u), h), r.t
            if sees and r.t > t0 + 0.6:
                d = board - true
                n._on_tags(Float32MultiArray(data=[*n.odom_pose, 21.0, float(d @ u), float(d @ (-u[1], u[0]))]))
            r.step()
            assert r.t < t0 + 6.0
        went = float((true - stand) @ u)
        assert asked == ['DUMP'] and (abs(went) < 0.10 if sees else abs(went - 0.4) < 0.01 and 1.4 < r.t - t0 < 1.9), (went, r.t - t0)
        assert sees == (math.dist(n.goal_start[:2], start[:2]) > 0.25)
    finally:
        r.close()


def test_beside_its_place_the_bucket_is_turned_to_it():
    """The look at the tag after the dump turn often shows that it stands beside its place, and it can only go ahead and back (simulated 2027-01-01: 11 cm off, 1 dump in 10 more than 23 cm)."""
    r = Rover("route:='6.6,-1.1,E90;-0.4,-3.4,D-112;0.05,0.05'", 'loop:=true', 'dump_behind_m:=0.55', 'dump_aim_deg:=8.0', 'tag_cm:=18.0', *ARENA)
    try:
        n, asked, turns, r._position = r.n, [], [], lambda: None
        r.post = (99.0, 99.0)
        r.step()
        n.bucket_pub, n.turn_pub = NS(publish=lambda m: asked.append(m.data)), NS(publish=lambda m: turns.append(m.data))
        n.leg, n.arrived, n.bucket_state, n.turned_t, n.tag_t = 1, True, 'turned', r.t, r.t
        h, heap, px, t0, made = n._facing(False), n._heap(), n.cfg['pivot_x'], r.t, 0
        u = lambda: np.array((math.cos(h), math.sin(h)))
        at = np.array(n.within[1][:2]) + 0.2 * np.array((-math.sin(h), math.cos(h)))                # 20 cm beside it
        while not asked:
            if len(turns) > made:
                at, h, made = at + px * u(), h + turns[made], made + 1
                at = at - px * u()                                # it turns round a point behind the lidar
                n.odom_pose, n.odom_t = (*at, h), r.t
                n._on_turn_done(Float32MultiArray(data=[turns[-1], turns[-1], 1.0]))
            n.odom_pose, n.odom_t = (*at, h), r.t
            r.step()
            assert r.t < t0 + 6.0
        assert made == 1 and math.dist(at - 0.55 * u(), heap) < 0.07, (turns, at - 0.55 * u(), heap)
    finally:
        r.close()


def test_a_turn_it_stopped_for_is_made():
    """The way was 15.2 deg off, it stopped, then it was 14.6: it drove on, 0.3 s later the same. 19 of 23 such stops at 17:33 on 2026-12-30 (eight of them within 3 s),
    and in the simulator most of the escapes with 'not moving' came right after them."""
    r = Rover("route:='6.6,-1.1;0,0'", 'fence:=false')
    try:
        n, r.post, turns, off = r.n, (99.0, 99.0), [], [15.2]
        n.turn_pub = NS(publish=lambda m: turns.append(math.degrees(m.data)))
        n._way = lambda *a, **k: math.radians(off[0])
        r.step(v=0.3)
        assert n.waiting_still and not turns                      # it stops first
        off[0] = 14.6
        for _ in range(20):
            r.step()
            if turns:
                break
            assert r.log[-1][1] == 0.0, r.log[-1]
        assert abs(turns[0] - 14.6) < 0.1
        n.turn_pending_since = None
        n._on_turn_done(Float32MultiArray(data=[math.radians(14.6)] * 2 + [1.0]))
        k = len(turns)
        for _ in range(20):                                       # 14.6 deg off while it drives is nothing to stop for
            r.step(v=0.3)
        assert len(turns) == k and r.log[-1][1] > 0.0
        n.waiting_still = True                                    # reached the point while it stopped: the next leg begins with the usual limit
        n._next_leg()
        assert not n.waiting_still
    finally:
        r.close()


def test_a_turn_sees_what_stands_between_the_fence_and_the_glass():
    """A board 10 cm in front of the glass is behind the fence line: the line took its place in the scan, and a turn checked against the glass alone would touch it."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0.05,0.05'", *ARENA)
    try:
        n, r.post = r.n, (0.1, 0.75)                              # the line is at 0.65, the glass at 0.85
        r.step()
        assert np.hypot(*(n._round(n._rpose()) - (0.1, 0.75)).T).min() < 0.03
    finally:
        r.close()


def test_a_dump_turn_that_would_touch_something_is_not_made():
    """It was made all the same, into the glass if need be. The way it stands the sand lands in the zone too."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0.05,0.05'", *ARENA)
    try:
        n, r.post, turns, did = r.n, (99.0, 99.0), [], []
        n.turn_pub, n.bucket_pub = NS(publish=lambda m: turns.append(m.data)), NS(publish=lambda m: did.append(m.data))
        r.step()
        n.leg, n.arrived, n._still = 1, True, lambda now: True
        n._round = lambda rp: np.array([(-0.42, 0.33), (-0.42, -0.33), (0.18, 0.33), (0.18, -0.33)])
        for _ in range(5):
            r.step()
        assert not turns and did == ['DUMP']
    finally:
        r.close()


def test_shut_in_beside_the_fence_it_turns_round():
    """37 cm from the fence line, craters on the other side and ahead: turning on the spot takes 50 cm. It only went back and forth, once for 7 minutes, to the end
    of the run (simulated 2026-12-30). The line stands 20 cm inside the glass: that is room to turn."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0.05,0.05'", 'use_camera:=true', *ARENA)
    try:
        n, r.post, h, turns, r._position = r.n, (99.0, 99.0), 0.0, [], lambda: None
        n.turn_pub = NS(publish=lambda m: turns.append(m.data))
        r.step()
        n.leg, x, y, back = 1, 4.0, -3.58, 0.0
        n.odom_pose, n.arrived = (x, y, 0.0), True
        assert n._turn_round(n._rpose()) is None                 # nowhere to go at this moment: no turn, and no crash
        n.arrived = False
        things = np.array([(a, b) for a in np.arange(3.2, 6.6, 0.05) for b in (-2.98, -2.9)] + [(5.1 + a, b) for a in (0.0, 0.08) for b in np.arange(-3.95, -2.9, 0.05)])
        while r.t < 160:
            c, s = math.cos(h), math.sin(h)
            n._on_odom(NS(pose=NS(pose=NS(position=NS(x=x, y=y), orientation=NS(x=0.0, y=0.0, z=math.sin(h / 2), w=math.cos(h / 2))), covariance=[0.0])))
            n._on_yaw(Float32(data=h))
            q = (things - (x, y)) @ np.array(((c, -s), (s, c)))
            n.cam_things = q
            n._camera_points = lambda now, q=q: setattr(n, 'cam_seen', q[np.hypot(*q.T) < 2.0]) or n.cam_seen
            r.step()
            v = r.log[-1][1] / r.scale
            x, y, back = x + 1.9 * v * DT * c, y + 1.9 * v * DT * s, back - min(1.9 * v * DT, 0.0)
            if turns:                                             # done at once, round the turning point
                a = turns.pop()
                x, y, h = x - 0.12 * (c - math.cos(h + a)), y - 0.12 * (s - math.sin(h + a)), h + a
                n._on_yaw(Float32(data=h))
                n._on_turn_done(Float32MultiArray(data=[a, a, 1.0]))
            assert min(y + a * math.sin(h) + b * math.cos(h) for a in (-0.55, 0.32) for b in (-0.24, 0.24)) > -4.13          # never against the glass
            if x < 3.0 and abs(wrap(h - math.pi)) < 1.0:
                break
        assert x < 3.0 and back < 1.0, (x, y, h, r.t, back)
    finally:
        r.close()


def test_the_planner_knows_the_fence_further_than_it_looks():
    """The fence is no thing to remember, so the way round something is planned with the line from the map: not between it and the glass, or behind that."""
    r = Rover("route:='6.6,-1.1,E90;0,-3.3,D-112;0.05,0.05'", *ARENA)
    try:
        n, r.post = r.n, (99.0, 99.0)
        for _ in range(3):
            r.step()
        n.leg = 1
        n.odom_pose = (4.2, -2.6, math.pi)
        wall = [(1.45, b) for b in np.arange(-1.3, 0.9, 0.05)]                      # 1.45 m ahead, from the fence line to 1.3 m on the other side
        n.bare_pts, n.way_seen = np.zeros((0, 2)), (-9.0, 0, None, False)
        n.wm.known = lambda *a: np.array(wall)
        way = n._way()
        assert way is not None and way < math.radians(-25), way                    # round its open end: to the right of a rover facing back, away from the line
    finally:
        r.close()


def test_a_crater_beside_its_own_pit_stays_a_crater():
    """It dug half a metre from one, forgot that one together with its own pit, and drove into it on the way out (simulated 2026-12-31)."""
    r = Rover('use_camera:=true', "route:='7.0,0.0;0.0,0.0'", 'arena_long:=9.0', 'arena_back:=1.4')
    try:
        r.post = (9.0, 9.0)
        for _ in range(5):
            r.step(v=0.0)
        put = lambda *q: [float(v) for p in q for v in to_odom(r.n.goal_start, p)]
        marks = put(*[(x, y) for x in (5.8, 5.85, 6.4, 6.45) for y in (-0.05, 0.0, 0.05)])
        r.n.worked = [to_odom(r.n.goal_start, (6.15, 0.0))]            # the excavation zone begins at 6.1
        r.n._on_craters(NS(data=marks))
        r.n._on_cam_pts(NS(data=marks))
        r.n._camera_points(r.t)
        me = from_odom(r.n.goal_start, r.n.odom_pose[:2])
        x = r.n.cam_seen[:, 0] + me[0]
        assert len(x) and x.min() < 5.9 and x.max() < 6.1, x           # the crater stays, its own pit does not count
    finally:
        r.close()
