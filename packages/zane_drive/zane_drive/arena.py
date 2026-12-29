"""The arena by its known size (operator 2026-12-29: its walls are glass, the lidar does not see them). Everything in the route's frame: x ahead, y left of
where AUTO started, facing the excavation zone, with the corner of the start zone behind it on the left. No wall is measured here:
the fence comes from the arena's size and the rover's own position, the boards are the team's own markers in the start zone."""
import math
from collections import deque
from itertools import combinations, permutations

import numpy as np

from zane_drive.goal import wrap


def box(c, margin=0.0):
    """(least x, most x, least y, most y) of the arena, margin m inside its walls"""
    return margin - c['arena_back'], c['arena_long'] - c['arena_back'] - margin, c['arena_left'] - c['arena_wide'] + margin, c['arena_left'] - margin


def edge(c, more=0.0):
    """box() for the fence: fence_m inside the walls, but at the far one, behind the excavation zone, on the wall itself. It stops stop_distance short of the
    fence anyway, and with fence_m on top of that 7 of 10 digs began before the zone (simulated 2026-12-29)."""
    x0, x1, y0, y1 = box(c, c['fence_m'] + more)
    return x0, x1 + c['fence_m'], y0, y1


def fence(edge, x, y, a):
    """How far it is from (x, y) in the directions a (rad) to the edge = box(...); inf where it stands beyond that edge already."""
    ux, uy = np.cos(a), np.sin(a)
    with np.errstate(divide='ignore', invalid='ignore'):
        d = np.array([np.where(ux < 0, (edge[0] - x) / ux, (edge[1] - x) / ux), np.where(uy < 0, (edge[2] - y) / uy, (edge[3] - y) / uy)])
    return np.where(d > 0, d, np.inf).min(0)


def places(c):
    """The middles of the four boards: two on the wall behind the start, two on the wall at its left, each measured from the corner."""
    x, _, _, y = box(c)
    return np.array([(x, y - c['board_back_1']), (x, y - c['board_back_2']), (x + c['board_left_1'], y), (x + c['board_left_2'], y)])


def flat_things(p, gap=0.10):
    """The middles of what is 12 to 35 cm wide in a scan (points in the order of the beams, rover frame, lidar near the origin). From end to end: that is right
    for a flat board from every side."""
    if len(p) < 3:
        return np.zeros((0, 2))
    r = np.hypot(*p.T)
    cut = np.flatnonzero(np.hypot(*(np.roll(p, -1, axis=0) - p).T) > gap + 0.02 * r)
    out = []
    for i, j in zip(np.roll(cut, 1) + 1, cut):
        i %= len(p)
        n = (j - i) % len(p) + 1
        if n >= 3 and 0.12 < math.dist(p[i], p[j]) < 0.35:
            out.append((p[i] + p[j]) / 2)
    return np.array(out).reshape(-1, 2)


def rot(h):
    return np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]])


def fit(a, b):
    """x, y, h that bring the points a onto b"""
    p, q = a - a.mean(0), b - b.mean(0)
    h = math.atan2((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum(), (p * q).sum())
    return (*(b.mean(0) - rot(h) @ a.mean(0)), h)


def locate(seen, boards, prior, gate=0.8, tol=0.10):
    """The pose near prior on which most boards (two at least) fall on a thing seen, or None."""
    best = None
    for i, j in permutations(range(len(seen)), 2):
        for a, b in combinations(range(len(boards)), 2):
            if abs(math.dist(seen[i], seen[j]) - math.dist(boards[a], boards[b])) > tol:
                continue
            t = fit(seen[[i, j]], boards[[a, b]])
            if math.dist(t[:2], prior[:2]) > gate or abs(wrap(t[2] - prior[2])) > math.radians(20):
                continue
            d = np.hypot(*((seen @ rot(t[2]).T + t[:2])[:, None] - boards[None]).transpose(2, 0, 1))
            k, ok = d.argmin(0), d.min(0) < tol
            if ok.sum() < 2:
                continue
            t = fit(seen[k[ok]], boards[ok])
            e = float(np.sqrt(np.mean(np.sum((seen[k[ok]] @ rot(t[2]).T + t[:2] - boards[ok]) ** 2, 1))))
            if best is None or (ok.sum(), -e) > best[0]:
                best = (ok.sum(), -e), t
    return None if best is None else best[1]


class Boards:
    """Where the start is in the odometry frame, corrected by the boards: the middle of the looks of 2.5 s, 8 of them at least, every 0.5 s."""
    def __init__(self, cfg):
        self.at, self.looks, self.last, self.known = places(cfg), deque(maxlen=40), -9.0, False

    def look(self, now, start, odo, p):
        """start, odo: poses in the odometry frame, p: the scan's points in the rover's. -> the new start or None"""
        me = (*(rot(-start[2]) @ (np.array(odo[:2]) - start[:2])), wrap(odo[2] - start[2]))
        far = np.hypot(*(self.at - me[:2]).T).mean()
        seen = flat_things(p)
        seen = seen[np.hypot(*seen.T) < far + 1.8]
        if far > 3.5 and not self.known:                          # never recognised from near (sun, or not put up): what is out there is a rock
            return None
        if far > 3.5:                                             # from far off they only say where it is, the gyro says which way it faces
            d = seen @ rot(me[2]).T + me[:2] - self.at[:, None]              # boards x things x 2
            k = np.hypot(d[..., 0], d[..., 1])
            ok = k.min(1, initial=9.0) < 0.6
            if not ok.any():
                return None
            pose = (*(np.array(me[:2]) - d[ok, k[ok].argmin(1)].mean(0)), me[2])
        else:
            pose = locate(seen, self.at, me)
            if pose is None:
                return None
        a = wrap(odo[2] - pose[2])
        self.looks.append((now, *(np.array(odo[:2]) - rot(a) @ np.array(pose[:2])), a, *odo[:2]))
        c = np.array([v for v in self.looks if now - v[0] < 2.5])
        if len(c) < 8 or now - self.last < 0.5:
            return None
        self.last = now
        self.known |= far <= 3.5
        a = c[-1, 3] + float(np.median([wrap(v - c[-1, 3]) for v in c[:, 3]]))
        # each look's own angle and place belong together: its place again with the middle angle
        here = [np.array(v[4:]) - rot(a) @ rot(-v[3]) @ (v[4:] - v[1:3]) for v in c]
        return (*np.median(here, 0), wrap(a))
