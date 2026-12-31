"""No failure may end the run (operator 2026-12-30): each one is made here on purpose, and the rover has to go on or stand (needs rclpy: runs on the Pi / in WSL)."""
import json
import math
import os
from types import SimpleNamespace as NS

import numpy as np
import pytest

pytest.importorskip('rclpy')
from test_arena_drive import ARENA, DT, Rover  # noqa: E402
from zane_drive import state  # noqa: E402

ROUTE = "route:='6.6,-1.1,E90;-0.4,-3.4,D-112;0.05,0.05'"
LOOP = ('loop:=true', 'start_cross_m:=0.3', 'dump_ahead:=true', 'dump_behind_m:=0.55', 'dig_step_m:=0.5', 'first_way:=true')


@pytest.fixture(autouse=True)
def own_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(state, 'DIR', str(tmp_path / 'zane'))


def test_a_fault_in_one_scan_stops_it_for_that_scan():
    r = Rover("route:='6.0,0.0'", 'keep_state:=true')
    try:
        r.post, bad, room = (99.0, 99.0), [], r.n._make_room
        r.n._make_room = lambda rp: room(rp) if not bad else 1 / 0
        r.n._scan = state.guard(r.n, r.n._scan, r.n._halt)
        for _ in range(20):
            r.step(v=0.3)
        assert r.log[-1][1] > 100
        bad.append(1)
        for _ in range(5):
            r.step(v=0.3)
            assert r.log[-1][1] == 0.0
        bad.clear()
        for _ in range(20):
            r.step(v=0.3)
        assert r.log[-1][1] > 100
        bad.append(1)
        with pytest.raises(ZeroDivisionError):                     # nothing else for a second: the program ends and is started again
            for _ in range(20):
                r.step(v=0.3)
    finally:
        r.close()


def test_started_again_in_the_second_round_it_goes_on_there(monkeypatch):
    def drive(route=ROUTE, keep='true'):
        return Rover(route, f'keep_state:={keep}', 'board_fix:=true', *LOOP, *ARENA)
    r = drive()
    try:
        r.x, r.y, r.post = 3.0, 1.0, (99.0, 99.0)                 # where the odometry happens to be when AUTO comes
        r.step()
        n = r.n
        start = n.goal_start
        n.lap, n.leg, n.dug, n.worked, n.trail = 2, 1, [(6.6, -1.6)], [(9.5, 0.0)], {0: [(0.0, 0.0), (0.4, 0.1)], 1: [(6.0, -1.5)]}
        n.boards.x[1:], n.boards.P[1, 1], n.boards.known = (math.radians(1.2) / 60, 0.01), 1e-9, True
        for _ in range(12):
            r.step()
    finally:
        r.close()

    def after(**k):
        q = drive(**k)
        try:
            q.x, q.y, q.post = 3.4, 1.0, (99.0, 99.0)
            q._position()
            q.step()
            q.step()
            m = q.n
            return m.lap, m.leg, m.goal_start, m.dug, m.worked, m.trail, m.boards.x, m.boards.P[1, 1], m.boards.known
        finally:
            q.close()
    lap, leg, begin, dug, worked, trail, x, sure, known = after()
    assert (lap, leg, dug, worked) == (2, 1, [(6.6, -1.6)], [(9.5, 0.0)]) and math.dist(begin[:2], start[:2]) < 0.02
    assert trail == {0: [(0.0, 0.0), (0.4, 0.1)], 1: [(6.0, -1.5)]} and known and abs(x[1] - math.radians(1.2) / 60) < 1e-9 and x[2] == 0.01 and 0.0 < sure < 1.5e-9
    assert after(keep='false')[:2] == (1, 0) and after(route="route:='6.6,-1.1,E90;0.05,0.05'")[:2] == (1, 0)         # nobody asked for it; another route
    assert after()[0] == 1                                        # that other route's run is the last one now
    r = drive()
    try:
        r.step()
        for _ in range(12):
            r.step()
    finally:
        r.close()
    monkeypatch.setattr(state, 'KEEP_S', 0.0)                     # long ago
    assert after()[2][0] == pytest.approx(3.4, abs=0.02)
    monkeypatch.undo()


def test_a_program_that_ends_at_the_same_place_again_and_again_leaves_that_waypoint_out():
    r = Rover(ROUTE, 'keep_state:=true', *LOOP, *ARENA)
    r.step()
    r.close()
    legs = []
    for _ in range(4):
        r = Rover(ROUTE, 'keep_state:=true', *LOOP, *ARENA)
        r.step()
        legs.append(r.n.leg)
        r.n._keep(r.t)
        r.close()
    assert legs == [0, 0, 0, 1], legs


@pytest.mark.parametrize('result', ['ABORT', 'NOREPORT', None])
def test_a_dig_that_fails_is_done_once_more_and_then_left_out(result):
    """It ended the run: 'stopped at waypoint 1: EXCAVATE did not finish'."""
    r = Rover("route:='1.0,0.0,E;0.0,0.0'", 'bucket_wait_s:=5.0')
    try:
        asked, r.post = [], (9.0, 9.0)
        r.n.bucket_pub = NS(publish=lambda m: asked.append(m.data))
        since = 0
        while r.n.leg == 0:
            r.step(v=0.4 if r.n.last_v > 0.0 else 0.0)
            since = since + 1 if r.n.bucket_state == 'running' else 0
            if result and since == int(2.0 / DT):
                r.n._on_bucket_done(NS(data=f'EXCAVATE {result}'))
            assert r.t < 140 and not r.n.goal_done
        assert asked == ['EXCAVATE'] * 2
    finally:
        r.close()


def test_without_a_camera_it_waits_and_then_goes_on_with_the_lidar():
    r = Rover("route:='6.0,0.0'", 'use_camera:=true', 'camera_wait_s:=15.0')
    try:
        r.post, status = (99.0, 99.0), r.n._on_cam_status
        for _ in range(20):
            r.step(v=0.3)
        assert r.log[-1][1] > 100
        r.n._on_cam_status = lambda m: status(NS(data=f'nodata {r.t - t0 + 0.5:.2f} camera stopped'))
        t0 = r.t
        while r.log[-1][1] > 0.0 or r.t < t0 + 1.0:
            r.step()
        assert 1.0 < r.t - t0 < 3.5
        while r.log[-1][1] == 0.0:
            r.step()
            assert r.t - t0 < 25.0
        assert r.t - t0 > 15.0
        r.n._on_cam_status = status                                # it is back
        for _ in range(5):
            r.step()
        r.n._on_cam_status = lambda m: status(NS(data='nodata 9.00 camera stopped'))
        for _ in range(5):
            r.step()
        assert r.log[-1][1] == 0.0                                # and the next time it waits again
    finally:
        r.close()


def test_state_is_never_half_a_file_and_needs_no_folder(monkeypatch):
    assert state.load('x') == {}
    state.save('x', a=1.5)
    assert state.load('x')['a'] == 1.5
    with open(os.path.join(state.DIR, 'x'), 'w') as f:
        f.write('{"a": 1.')
    assert state.load('x') == {}
    state.clear()
    assert not os.path.exists(state.DIR)
    state.clear()
    monkeypatch.setattr(state, 'DIR', '/proc/zane')               # cannot be written: that must not end the program either
    state.save('x', a=1.5)


def test_the_pis_clock_may_jump_in_the_middle_of_a_run(monkeypatch):
    """Without a network it starts with the time it was switched off at; the network's comes hours later than that."""
    from rclpy.time import Time
    from zane_drive.forward_avoid import ForwardAvoid
    r = Rover("route:='6.0,0.0'")
    try:
        t = r.n.get_clock().now().nanoseconds * 1e-9
        assert abs(ForwardAvoid._now(r.n) - t) < 0.05
        monkeypatch.setattr(r.n, 'get_clock', lambda: NS(now=lambda: Time(seconds=t + 9999.0)))
        assert abs(ForwardAvoid._now(r.n) - t) < 0.5
    finally:
        r.close()


def test_the_report_of_a_dump_that_ended_while_it_was_away_counts():
    """The bridge keeps its last report for whoever comes later. The one of the dig before is not the one of this dump."""
    r = Rover(ROUTE, 'keep_state:=true', *LOOP, *ARENA)
    try:
        r.n.bucket_state = 'running'
        r.n.leg = next(i for i, a in r.n.actions.items() if a[0] == 'DUMP')
        for report, then in (('EXCAVATE OK', 'running'), ('EXCAVATE ABORT', 'running'), ('DUMP OK', 'done')):
            r.n._on_bucket_done(NS(data=report))
            assert r.n.bucket_state == then, report
        assert all(s.qos_profile.durability.name == 'TRANSIENT_LOCAL' for s in r.n.subscriptions if s.topic_name == '/bucket_done')
    finally:
        r.close()


def test_a_damaged_memory_costs_only_the_memory():
    r = Rover(ROUTE, 'keep_state:=true', *LOOP, *ARENA)
    try:
        r.step()
        n = r.n
        n.lap, n.leg, n.pits, n.felt = 2, 1, np.array([(3.0, -1.0)]), [[2.0, -2.0, True]]
        n._keep(n._now())
    finally:
        r.close()
    for broken in False, True:
        if broken:
            with open(state.DIR + '/route') as f:
                d = json.load(f)
            with open(state.DIR + '/route', 'w') as f:
                json.dump(dict(d, trail=5), f)
        r = Rover(ROUTE, 'keep_state:=true', *LOOP, *ARENA)
        try:
            assert (r.n.lap, r.n.leg) == (2, 1) and (broken or r.n.pits.tolist() == [[3.0, -1.0]] and r.n.felt == [[2.0, -2.0, True]])
        finally:
            r.close()
