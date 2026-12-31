"""arena.py: the fence by the arena's known size and the start corrected by the flat boards (numpy only)."""
import math

import numpy as np
import pytest

from zane_drive import arena
from zane_drive.goal import wrap

C = {'arena_back': 1.0, 'arena_left': 1.0, 'arena_long': 9.0, 'arena_wide': 5.0, 'board_back_1': 0.7, 'board_back_2': 1.7, 'board_left_1': 0.8, 'board_left_2': 1.8,
     'board_back_off': 0.0, 'board_left_off': 0.0}
TWO = dict(C, arena_back=1.4, arena_left=0.85, board_back_1=0.75, board_back_2=0.0, board_left_1=0.94, board_left_2=0.0, board_back_off=0.54, board_left_off=0.19)      # 30 December
FOUR = dict(TWO, board_back_1=0.35, board_back_2=1.55, board_left_1=0.70, board_left_2=1.80, board_back_off=0.10, board_left_off=0.10)               # 31 December, 25 cm wide


def test_fence():
    d = arena.fence(arena.box(C, 0.3), 0.0, 0.0, np.radians([0, 90, 180, -90, 45]))
    assert np.allclose(d, [7.7, 0.7, 0.7, 3.7, 0.7 * math.sqrt(2)])
    assert arena.fence(arena.box(C, 0.3), 0.0, 0.8, np.radians([90.0]))[0] > 1000        # beyond it already: nothing that way


def scan(pose, extra=(), c=C, wide=0.25):
    """What the lidar sees of the boards (parallel to their walls) and of round things (x, y, r), rover frame."""
    n, h = sum(c[k] > 0 for k in ('board_back_1', 'board_back_2')), wide / 2
    walls = [((x - h * (i >= n), y - h * (i < n)), (x + h * (i >= n), y + h * (i < n))) for i, (x, y, _) in enumerate(arena.places(c))]
    out = []
    for a in np.radians(np.arange(0, 360, 0.45)):
        u = np.array((math.cos(a + pose[2]), math.sin(a + pose[2])))
        r = [np.inf]
        for p, q in walls:
            e, f = np.subtract(q, p), np.subtract(p, pose[:2])
            n = u[0] * e[1] - u[1] * e[0]
            if abs(n) > 1e-9:
                t, v = (f[0] * e[1] - f[1] * e[0]) / n, (f[0] * u[1] - f[1] * u[0]) / n
                r += [t] if t > 0 and 0 < v < 1 else []
        for x, y, s in extra:
            f = np.subtract((x, y), pose[:2])
            t = f @ u
            r += [t - math.sqrt(s * s - f @ f + t * t)] if t > 0 and f @ f - t * t < s * s else []
        if np.isfinite(min(r)):
            out.append((min(r) * math.cos(a), min(r) * math.sin(a)))
    return np.array(out).reshape(-1, 2)


@pytest.mark.parametrize('pose', [(0.0, 0.0, 0.0), (0.3, -1.2, 2.0), (-0.2, -2.8, 1.5)])
def test_boards_put_the_start_right(pose):
    start = (2.0, 1.0, 0.5)                                       # where it really is in the odometry frame; believed 25 cm and 4 deg off
    odo = (*(np.array(start[:2]) + arena.rot(start[2]) @ np.array(pose[:2])), start[2] + pose[2])
    b, s, p = arena.Boards(C), (2.2, 0.85, 0.5 + math.radians(4)), scan(pose, [(1.8, -2.0, 0.15)])
    for i in range(30):
        s = b.look(100 + 0.077 * i, s, odo, p) or s
    assert b.known and math.dist(s[:2], start[:2]) < 0.04 and abs(s[2] - start[2]) < math.radians(1.5)


def test_two_boards_put_the_place_right():
    assert np.allclose(arena.places(TWO)[:, :2], [(-0.86, 0.10), (-0.46, 0.66)])          # 31 cm behind the bucket, 42 cm beside the wheel
    for wide in (0.20, 0.35):
        for pose in [(0.0, 0.0, 0.0), (0.4, -0.3, 0.9), (0.1, -1.5, 2.4), (1.0, -2.2, 1.9)]:
            b, s, p = arena.Boards(TWO), (0.2, -0.15, 0.0), scan(pose, [(1.8, -2.0, 0.15)], TWO, wide)
            for i in range(30):
                s = b.look(100 + 0.077 * i, s, pose, p) or s
            assert b.known and math.hypot(*s[:2]) < 0.05 and abs(math.degrees(s[2])) < 0.2, (wide, pose, s)
    b, rock = arena.Boards(TWO), scan((3.0, -1.0, 0.3), [(-0.6, 0.3, 0.13)], dict(TWO, board_left_1=0.0))      # from far off, one hidden, a rock near it
    b.known = True
    assert all(b.look(100 + 0.077 * i, (0.0, 0.0, 0.0), (3.0, -1.0, 0.3), rock) is None for i in range(30))


def test_two_boards_take_out_what_the_gyro_drifts():
    """1.1 deg a minute at 17:33 on 30 December. The boards do not stand exactly where they are said to: here 5 cm off, their line 4 deg."""
    real, b, s, off = dict(TWO, board_back_1=0.80), arena.Boards(TWO), (0.0, 0.0, 0.0), []
    for visit in range(5):                                        # every 110 s from the dump to the start zone (the first time out of it)
        for i in range(60):
            t, y = 110.0 * visit + 0.2 * i, -1.3 - 1.6 * (i if visit == 0 else 60 - i) / 60
            drift = math.radians(1.1 * t / 60.0)
            odo = (*(arena.rot(drift) @ np.array((0.2, y))), 1.5 + drift)          # its position is counted along the wrong heading too
            s = b.look(100 + t, s, odo, scan((0.2, y, 1.5), (), real)) or s
        off.append(abs(math.degrees(wrap(s[2] - drift))))
        place = arena.rot(-s[2]) @ (np.array(odo[:2]) - s[:2])
        assert math.dist(place, (0.2, y)) < 0.15, (visit, place, y)
    assert max(off) < 2.5 and off[0] < 1.0, off


def test_four_boards_are_not_taken_for_each_other():
    """From 6 m off one thing as wide as a board was enough: the place jumped by 20 to 57 cm. And two of the four, one of them a rock, turned the start by up to 15 deg
    (simulated 2026-12-30)."""
    far, near, start = (3.0, -1.2, 0.2), (0.2, -1.4, 1.5), (0.0, 0.0, 0.0)
    b, none = arena.Boards(FOUR), dict(FOUR, board_back_1=0.0, board_back_2=0.0, board_left_1=0.0, board_left_2=0.0)
    assert not len(arena.flat_things(scan(far, [(-0.9, -0.75, 0.13), (2.0, 0.5, 0.15)], none)))      # rocks: as wide as a board, but round
    b.known, p = True, scan(far, (), dict(none, board_back_2=1.15))                                  # none of the boards, a thing like one 40 cm beside where one should be
    assert len(arena.flat_things(p)) == 1 and all(b.look(100 + 0.077 * i, start, far, p) is None for i in range(30))
    b, p = arena.Boards(FOUR), scan(near, [(-1.26, 0.41, 0.07)], dict(none, board_back_2=1.55))      # one of them and a leg 9 cm beside the place of another
    for i in range(40):
        s = b.look(100 + 0.077 * i, start, near, p)
        assert s is None or abs(math.degrees(s[2])) < 1.0 and math.hypot(*s[:2]) < 0.10, s


def test_only_all_four_boards_can_say_that_it_is_quite_somewhere_else():
    """Three things behind the glass stood like three of them, 12 deg turned: one look turned the start, and the rover drove into the glass (simulated 2026-12-30)."""
    odo, there, s = (0.2, -1.4, 1.5), (0.5, -1.1, 1.5 + math.radians(12)), (0.0, 0.0, 0.0)
    for seen, ends in ((dict(FOUR, board_left_2=0.0), odo), (FOUR, there)):
        b, s = arena.Boards(FOUR), (0.0, 0.0, 0.0)
        for i in range(120):                                      # it knows where it is; then, a minute later, the scans from there
            t, p = (100 + 0.1 * i, scan(odo, (), FOUR)) if i == 0 else (t + (60.0 if i == 60 else 0.1), p if i != 60 else scan(there, (), seen))
            s = b.look(t, s, odo, p) or s
        me = arena.rot(-s[2]) @ (np.array(odo[:2]) - s[:2])
        assert math.dist(me, ends[:2]) < 0.05 and abs(wrap(odo[2] - s[2] - ends[2])) < math.radians(1.5), (seen, me, s)


@pytest.mark.parametrize('c, rate', [(TWO, 1.4), (FOUR, -1.4)])
def test_the_boards_teach_how_fast_the_gyro_drifts(c, rate):
    """1.4 deg a minute, 30 December: 2.7 deg after a round, 30 cm at the dig a minute later, and the glass is 20 cm behind the fence. From the second time through
    the start zone on the way it faces is right in between too, though the boards stand 2 cm from where they are said to."""
    real, b, s, off = dict(c, **{'board_back_1': c['board_back_1'] + 0.02}), arena.Boards(c), (0.0, 0.0, 0.0), []
    for i in range(int(4 * 110 / 0.2)):
        t = 0.2 * i
        visit, u = divmod(t, 110.0)
        near, y = u < 12.0, -1.3 - 1.6 * (u if visit == 0 else 12.0 - u) / 12.0
        drift = math.radians(rate * t / 60.0)
        odo = (*(arena.rot(drift) @ np.array((0.2, y))), 1.5 + drift) if near else (*(arena.rot(drift) @ np.array((6.0, -2.0))), drift)
        s = b.drifted(100 + t, s, odo)
        if near:
            s = b.look(100 + t, s, odo, scan((0.2, y, 1.5), (), real)) or s
        elif abs(u - 60.0) < 0.1:
            off.append(abs(math.degrees(wrap(s[2] - drift))))
    assert max(off[1:]) < 1.2 and abs(math.degrees(b.x[1]) * 60 - rate) < 0.4, (off, math.degrees(b.x[1]) * 60)


def test_nothing_like_a_board_changes_nothing():
    b, wall = arena.Boards(C), np.column_stack((np.full(200, 1.0), np.linspace(-2, 2, 200)))
    assert all(b.look(100 + 0.077 * i, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), p) is None for i, p in enumerate([wall, np.zeros((0, 2)), scan((9, 9, 0))[:2]] * 10))


def test_from_far_off_the_boards_correct_only_the_place():
    b, s, p = arena.Boards(C), (0.2, -0.15, 0.0), scan((3.0, -1.0, 0.3))
    assert all(b.look(0.077 * i, s, (3.0, -1.0, 0.3), p) is None for i in range(30))        # not before it has seen them from near
    b.known = True
    for i in range(30):
        s = b.look(100 + 0.077 * i, s, (3.0, -1.0, 0.3), p) or s
    assert math.hypot(*s[:2]) < 0.05 and abs(s[2]) < 1e-9
    b, rock = arena.Boards(C), scan((3.0, -1.0, 0.3), [(2.0, -1.0, 0.13)])
    b.known = True
    rock = rock[np.hypot(*rock.T) < 3.0]                          # a rock as wide as a board, but not where one is
    assert len(rock) >= 3 and all(b.look(100 + 0.077 * i, (0.0, 0.0, 0.0), (3.0, -1.0, 0.3), rock) is None for i in range(30))
