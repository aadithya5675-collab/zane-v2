"""arena.py: the fence by the arena's known size and the start corrected by the flat boards (numpy only)."""
import math

import numpy as np
import pytest

from zane_drive import arena

C = {'arena_back': 1.0, 'arena_left': 1.0, 'arena_long': 9.0, 'arena_wide': 5.0, 'board_back_1': 0.7, 'board_back_2': 1.7, 'board_left_1': 0.8, 'board_left_2': 1.8}


def test_fence():
    d = arena.fence(arena.box(C, 0.3), 0.0, 0.0, np.radians([0, 90, 180, -90, 45]))
    assert np.allclose(d, [7.7, 0.7, 0.7, 3.7, 0.7 * math.sqrt(2)])
    assert arena.fence(arena.box(C, 0.3), 0.0, 0.8, np.radians([90.0]))[0] > 1000        # beyond it already: nothing that way


def scan(pose, extra=()):
    """What the lidar sees of the four boards (25 cm wide, flat on the walls) and of round things (x, y, r), rover frame."""
    walls = [((x - 0.125 * (i > 1), y - 0.125 * (i < 2)), (x + 0.125 * (i > 1), y + 0.125 * (i < 2))) for i, (x, y) in enumerate(arena.places(C))]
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


def test_nothing_like_a_board_changes_nothing():
    b, wall = arena.Boards(C), np.column_stack((np.full(200, 1.0), np.linspace(-2, 2, 200)))
    assert all(b.look(100 + 0.077 * i, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), p) is None for i, p in enumerate([wall, np.zeros((0, 2)), scan((9, 9, 0))[:2]] * 10))


def test_from_far_off_the_boards_correct_only_the_place():
    b, s, p = arena.Boards(C), (0.2, -0.15, 0.0), scan((4.5, -1.0, 0.3))
    assert all(b.look(0.077 * i, s, (4.5, -1.0, 0.3), p) is None for i in range(30))        # not before it has seen them from near
    b.known = True
    for i in range(30):
        s = b.look(100 + 0.077 * i, s, (4.5, -1.0, 0.3), p) or s
    assert math.hypot(*s[:2]) < 0.05 and abs(s[2]) < 1e-9
    b, rock = arena.Boards(C), scan((4.5, -1.0, 0.3), [(2.0, -1.0, 0.13)])
    b.known = True
    rock = rock[np.hypot(*rock.T) < 3.0]                          # a rock as wide as a board, but not where one is
    assert len(rock) >= 3 and all(b.look(100 + 0.077 * i, (0.0, 0.0, 0.0), (4.5, -1.0, 0.3), rock) is None for i in range(30))
