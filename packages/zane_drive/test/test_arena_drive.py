"""forward_avoid with forward_avoid_arena.yaml: getting out of soft sand (needs rclpy: runs on the Pi / in WSL)."""
import math
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray  # noqa: E402

CONF = Path(__file__).parent.parent / 'config'
DT = 0.077


class Rover:
    """The node with a made-up clock, a post 1.5 m ahead on the left (so it steers) and wheels that turn without moving it."""
    def __init__(self, *extra):
        from zane_drive.forward_avoid import US_PER_MPS, ForwardAvoid
        args = ['--ros-args', '--log-level', 'fatal']
        for f in ('forward_avoid.yaml', 'forward_avoid_arena.yaml'):
            args += ['--params-file', str(CONF / f)]
        for v in ('fence:=false', 'board_fix:=false', 'dig_pick:=false', 'camera_max_speed:=0.355', 'slow_distance:=1.6', 'ramp_up_us_per_s:=10.0', 'free_distance:=2.0'):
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
        assert r.n.leg == 0 and math.dist((x, y), (2.5, 0.0)) <= 0.61 and math.dist((x - 0.12, y), (2.5, 0.4)) > 0.53, (x, y, r.x)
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
    r = Rover("route:='1.0,0.0,E180'")
    try:
        asked, r.post = [], (9.0, 9.0)
        r.n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        while r.n.bucket_state is None:
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            assert r.t < 112
        for _ in range(int(14.0 / DT)):
            r.step(v=0.0)
        assert r.n.bucket_state == 'failed' and r.n.goal_done and not asked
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
        n.bare_pts = np.array([(rock[0] - 5.0 + a, rock[1] + b) for a in (-0.1, 0.0, 0.1) for b in (-0.1, 0.0, 0.1)])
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
        n.bare_pts = np.array(rocks) - (r.x, r.y)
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
            r.x, r.y = 7.0, -1.5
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
    """In the second round it kept 0.8 m away from its own berm (simulated 2026-12-28)."""
    r = Rover('use_camera:=true', "route:='1,0,D;3,0'")
    try:
        r.post, n = (9.0, 9.0), r.n
        left = lambda: n._camera_points(r.t) is not None and {round(float(q[0] + r.x)) for q in n.cam_seen}
        while n.bucket_state != 'running':
            r.step(v=0.4 * (not n.arrived))
            assert r.t < 130
            if n.bucket_state is None:
                n._on_cam_pts(NS(data=[0.4, 0.4, 2.3, 0.4]))              # beside where the bucket will be, and somewhere else
                assert n.arrived or left() == {0, 2}
        assert left() == {2}
    finally:
        r.close()
