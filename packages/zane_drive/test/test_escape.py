import math

import numpy as np

from zane_drive.escape import (HeadingTabu, LocalGrid, apply_move, corridor_clear, footprint, plan_escape, search)


def line(x0, y0, x1, y1, n=60):
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def grid_with(pts, scans=3):
    g = LocalGrid()
    for k in range(scans):
        g.update(k * 0.08, (0.0, 0.0, 0.0), pts)
    return g


def test_grid_marks_hits_keeps_them_without_returns_and_fades():
    g = grid_with(line(0.8, -0.5, 0.8, 0.5))
    occ = g.occupied()
    ix, iy = g.cell(0.8, 0.0)
    assert occ[ix, iy]
    g.update(0.5, (0.0, 0.0, 0.0), np.zeros((0, 2)))       # sun: nothing came back -> still known
    assert g.occupied()[ix, iy]
    g.update(30.0, (0.0, 0.0, 0.0), np.zeros((0, 2)))      # long ago -> faded
    assert not g.occupied()[ix, iy]


def test_grid_follows_the_rover_pose():
    g = LocalGrid()
    for k in range(3):
        g.update(k * 0.08, (1.0, 0.5, math.pi / 2), np.array([[0.6, 0.0]]))   # rover facing +y: point is at (1, 1.1)
    ix, iy = g.cell(1.0, 1.1)
    assert g.occupied()[ix, iy]


def test_footprint_respects_the_outline():
    g = grid_with(np.array([[0.2, 0.25]]))
    fp = footprint(g.res, 0.03)
    occ = g.occupied()
    assert fp.hits(occ, 0.0, 0.0, 0.0, g.ox, g.oy)                       # 2 cm off the left side: inside the margin
    g2 = grid_with(np.array([[0.2, 0.40]]))
    assert not fp.hits(g2.occupied(), 0.0, 0.0, 0.0, g2.ox, g2.oy)
    g3 = grid_with(np.array([[-0.50, 0.0]]))                             # under the bucket
    assert fp.hits(g3.occupied(), 0.0, 0.0, 0.0, g3.ox, g3.oy)


def test_moves_geometry():
    assert apply_move((0, 0, 0), ('F', 0.5), 5)[-1] == (0.5, 0.0, 0.0)
    x, y, th = apply_move((0, 0, 0), ('R', 0.4, math.radians(20)), 8)[-1]
    assert x < -0.35 and abs(th - math.radians(20)) < 1e-9
    assert apply_move((0, 0, 0), ('P', math.radians(30)), 6)[-1][2] == math.radians(30)


def stuck_tabu():
    t = HeadingTabu()
    t.mark(0.0, 0.0, (0.0, 0.0))                          # the heading it got stuck at (the controller does this)
    return t


def test_search_gets_out_toward_the_open_side():
    # wall across the front and on the right, open on the left; turning left 30 deg on the spot would swing the
    # bucket into the right wall, so the way out needs more than one move, ending facing left
    pts = np.vstack([line(0.45, -1.0, 0.45, 0.35), line(-0.6, -0.45, 0.45, -0.45)])
    g = grid_with(pts)
    moves, margin = plan_escape(g, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0)
    assert moves is not None
    turned = sum(m[1] for m in moves if m[0] == 'P') + sum(m[2] for m in moves if m[0] == 'R')
    assert turned >= math.radians(30) - 1e-9                  # ends turned toward the open (left) side


def test_search_backs_out_of_a_pocket():
    # narrow pocket: walls close on both sides and a wall ahead; no pivot fits -> it must reverse first
    pts = np.vstack([line(0.42, -0.4, 0.42, 0.4), line(-0.5, 0.32, 0.42, 0.32), line(-0.5, -0.32, 0.42, -0.32)])
    g = grid_with(pts)
    moves, margin = plan_escape(g, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0)
    assert moves is not None and moves[0][0] == 'R'


def test_search_never_returns_a_colliding_sequence():
    pts = np.vstack([line(0.42, -0.4, 0.42, 0.4), line(-0.5, 0.32, 0.42, 0.32), line(-0.5, -0.32, 0.42, -0.32)])
    g = grid_with(pts)
    moves, margin = plan_escape(g, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0)
    fp = footprint(g.res, margin)
    p = (0.0, 0.0, 0.0)
    for m in moves:
        n = max(1, int(abs(m[1]) / math.radians(5))) if m[0] == 'P' else max(2, int(m[1] / 0.05))
        path = apply_move(p, m, n)
        assert not any(fp.hits(g.occupied(), q[0], q[1], q[2], g.ox, g.oy) for q in path)
        p = path[-1]
    assert corridor_clear(g.occupied(), g.ox, g.oy, g.res, p[0], p[1], p[2], 0.9, 0.26)


def test_more_clearance_is_tried_first_and_dropped_where_it_does_not_fit():
    wall = grid_with(line(0.55, -1.0, 0.55, 0.35))
    assert plan_escape(wall, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0)[1] == 0.03                 # indoors: as before
    assert plan_escape(wall, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0, clear=0.09)[1] == 0.09
    pocket = grid_with(np.vstack([line(0.42, -0.4, 0.42, 0.4), line(-0.5, 0.32, 0.42, 0.32), line(-0.5, -0.32, 0.42, -0.32)]))
    moves, margin = plan_escape(pocket, (0.0, 0.0, 0.0), 0, stuck_tabu(), 0.0, clear=0.09)
    assert moves is not None and margin <= 0.03


def test_tabu_blocks_a_heading_until_timeout_or_moving_away():
    t = HeadingTabu(hold_s=15.0, clear_dist=0.8)
    t.mark(0.0, 0.0, (0.0, 0.0))
    assert t.blocked(1.0, math.radians(10)) and not t.blocked(1.0, math.radians(90))
    assert not t.blocked(16.0, 0.0)
    t.mark(20.0, 0.0, (0.0, 0.0))
    t.update(21.0, (1.0, 0.0))
    assert not t.blocked(21.0, 0.0)


def test_controller_triggers():
    from zane_drive.escape import EscapeController
    e = EscapeController()
    assert not e.check_turn(0.0, (0, 0), 1, True, math.radians(120))       # normal turn with a gap: stays reactive
    e.turned(0.0, math.radians(40))
    assert e.check_turn(1.0, (0, 0), -1, True, math.radians(120))          # against the committed direction
    assert EscapeController().check_turn(0.0, (0, 0), 1, False, math.radians(120))   # no gap: end of sweep
    assert EscapeController().check_turn(0.0, (0, 0), 1, True, math.radians(60))     # window < 70 deg


def test_controller_held_by_monitor():
    from zane_drive.escape import EscapeController
    e = EscapeController()
    assert not e.held(0.0, (0.0, 0.0))
    assert not e.held(1.0, (0.01, 0.0))
    assert e.held(2.5, (0.02, 0.0))                                        # asked to drive, < 5 cm in 2 s
    assert not e.held(3.0, (0.5, 0.0))


def test_controller_escapes_and_hands_back():
    from zane_drive.escape import EscapeController
    # open to the left only: escape must turn left, then hand back once the way ahead is clear
    pts = np.vstack([line(0.45, -1.0, 0.45, 0.35), line(-0.6, -0.45, 0.45, -0.45)])
    g = grid_with(pts)
    e = EscapeController()
    e.enter(0.0, 0.0, (0.0, 0.0))
    pose = [0.0, 0.0, 0.0]
    for k in range(10):
        act = e.next_action(1.0 + k, g, tuple(pose))
        if act[0] == 'exit':
            break
        if act[0] == 'turn':
            pose[2] += act[1]
        elif act[0] in ('drive', 'reverse'):
            s = 1 if act[0] == 'drive' else -1
            pose[0] += s * act[1] * math.cos(pose[2])
            pose[1] += s * act[1] * math.sin(pose[2])
    assert act[0] == 'exit' and pose[2] > math.radians(20)


def test_giving_up_is_forgotten_at_the_next_place():
    from zane_drive.escape import EscapeController
    for retry in (False, True):
        e = EscapeController()
        e.retry, e.cooldown_until, e.attempts, e.since_pos = retry, 110.0, 21, (0.0, 0.0)      # it gave up here at t = 100
        e.drove_on((0.3, 0.0))
        assert not e.check_turn(102.0, (0.3, 0.0), 1, False, 0.4)                              # still the same place
        e.drove_on((0.8, 0.0))
        assert e.check_turn(104.0, (0.8, 0.0), 1, False, 0.4) == retry                         # was: swinging to and fro until 110 s


def test_arena_right_beside_rocks_it_backs_out_straight():
    """2026-12-23: 0.5-4 cm beside it, rounded outward to 5 cm cells, they lay in the way of every move: it waited to the end of the run, or turned into them."""
    from zane_drive.escape import EscapeController
    for heading in (0, 20, -127):
        for gap in (0.245, 0.265, 0.28):
            pose = (0.02, 0.03, math.radians(heading))
            g = LocalGrid()
            g.pivot_x = -0.12
            for k in range(3):
                g.update(k * 0.08, pose, np.vstack((line(-0.5, -gap, 0.0, -gap), line(-0.5, gap, 0.0, gap), line(0.6, -0.8, 0.6, 0.8))))
            e = EscapeController()
            e.retry = True                                  # escape_retry: the sand arena's settings
            e.enter(0.0, pose[2], pose[:2])
            act = e.next_action(0.1, g, pose)
            assert act == (('drive', 0.1) if (heading, gap) == (-127, 0.28) else ('reverse', 0.25, 0.0)), (heading, gap, act)      # no turn, no waiting
