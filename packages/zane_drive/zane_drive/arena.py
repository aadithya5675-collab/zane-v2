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


def lines(edge, q, reach):
    """The four lines of an edge() or a box() as far as reach m round the pose q (x, y, heading), as points in the rover frame."""
    s = np.arange(-reach, reach, 0.04)
    p = np.vstack([np.column_stack((np.full_like(s, x), q[1] + s)) for x in edge[:2]] + [np.column_stack((q[0] + s, np.full_like(s, y))) for y in edge[2:]]) - q[:2]
    return p[np.hypot(*p.T) < reach] @ rot(q[2])


def in_open(c, p):
    """Which of p (N, 2) lie in the obstacle zone: between the start and construction zones, 2 m deep, and the excavation zone, the last 1.5 m"""
    return (p[:, 0] > 2.0 - c['arena_back']) & (p[:, 0] < c['arena_long'] - c['arena_back'] - 1.5)


NUMBERS = {11: 'board_back_1', 12: 'board_back_2', 21: 'board_left_1', 22: 'board_left_2'}          # which printed tag (tags.py) goes on which board


def places(c):
    """The middles of the boards and which way they run (rad): up to two along the wall behind the start, board_back_off in front of it, and up to two along the
    wall at its left, each measured from the corner; 0 = there is none."""
    x, _, _, y = box(c)
    return np.array([(x + c['board_back_off'], y - c[k], math.pi / 2) for k in ('board_back_1', 'board_back_2') if c[k]]
                    + [(x + c[k], y - c['board_left_off'], 0.0) for k in ('board_left_1', 'board_left_2') if c[k]]).reshape(-1, 3)


def flat_things(p, gap=0.10, flat=0.03):
    """What is 12 to 40 cm wide in a scan and flat (points in the order of the beams, rover frame, lidar near the origin): its middle, from end to end, that is
    right for a flat board from every side, and which way it runs (rad)."""
    if len(p) < 3:
        return np.zeros((0, 3))
    r = np.hypot(*p.T)
    cut = np.flatnonzero(np.hypot(*(np.roll(p, -1, axis=0) - p).T) > gap + 0.02 * r)
    out = []
    for i, j in zip(np.roll(cut, 1) + 1, cut):
        i %= len(p)
        q = p[np.arange(i, i + (j - i) % len(p) + 1) % len(p)]
        if len(q) >= 3 and 0.12 < math.dist(q[0], q[-1]) < 0.40:
            (x, y), across = np.linalg.svd(q - q.mean(0), full_matrices=False)[2]
            if np.abs((q - q.mean(0)) @ across).max() < flat:
                out.append((*(q[0] + q[-1]) / 2, math.atan2(y, x)))
    return np.array(out).reshape(-1, 3)


def alike(a, b):
    """Do they run the same way, to 30 deg? The boards of 30 December did in 90 to 100 % of the scans up to 3.5 m away, everything else in 23 to 50 %."""
    return np.abs((a - b + math.pi / 2) % math.pi - math.pi / 2) < math.radians(30)


def rot(h):
    return np.array([[math.cos(h), -math.sin(h)], [math.sin(h), math.cos(h)]])


def fit(a, b):
    """x, y, h that bring the points a onto b"""
    p, q = a - a.mean(0), b - b.mean(0)
    h = math.atan2((p[:, 0] * q[:, 1] - p[:, 1] * q[:, 0]).sum(), (p * q).sum())
    return (*(b.mean(0) - rot(h) @ a.mean(0)), h)


def locate(seen, boards, prior, turned, turn, gate, tol=0.10):
    """The pose on which most boards (two at least) fall on a thing seen, and which boards those are; or None. Seen from prior, their middle is up to gate m off, and
    they face up to turn rad another way than turned; but all four boards are never something else: up to 80 cm and 20 deg. People and tables behind the glass
    stand like three of four now and then: 12 deg and 50 cm off (simulated 2026-12-30)."""
    best = None
    for i, j in permutations(range(len(seen)), 2):
        for a, b in combinations(range(len(boards)), 2):
            if abs(math.dist(seen[i, :2], seen[j, :2]) - math.dist(boards[a, :2], boards[b, :2])) > tol:
                continue
            t = fit(seen[[i, j], :2], boards[[a, b], :2])
            if math.dist(t[:2], prior[:2]) > 1.0 or abs(wrap(t[2] - prior[2] + turned)) > math.radians(20):
                continue
            d = np.hypot(*((seen[:, :2] @ rot(t[2]).T + t[:2])[:, None] - boards[None, :, :2]).transpose(2, 0, 1))
            d = np.where(alike(seen[:, None, 2] + t[2], boards[None, :, 2]), d, 9.0)
            k, ok = d.argmin(0), d.min(0) < tol
            p, q = seen[k[ok], :2], boards[ok, :2]
            shift = math.dist(rot(prior[2]) @ p.mean(0) + prior[:2], q.mean(0)) if len(p) else 9.0
            if len(p) < 2 or len(p) < 4 and (abs(wrap(t[2] - prior[2] + turned)) > turn or shift > gate):
                continue
            t = fit(p, q)
            e = float(np.mean(np.sum((p @ rot(t[2]).T + t[:2] - q) ** 2, 1))) / 0.03 ** 2 + (3 * shift / gate) ** 2
            if best is None or (ok.sum(), -e) > best[0]:
                best = (ok.sum(), -e), (*t, ok)
    return None if best is None else best[1]


class Boards:
    """Where the start is in the odometry frame, corrected by the boards. Its place: the middle of the looks of 2.5 s, 6 of them at least that agree, every 0.5 s.
    Which way it faces: a Kalman filter of that, of how fast it turns (the gyro's drift, 1.1 to 1.4 deg a minute on 30 December) and of how far the boards stand
    turned from where they were measured: every look counts by how well it can know."""
    def __init__(self, cfg):
        self.at, self.looks, self.last, self.known = places(cfg), deque(maxlen=40), -9.0, False
        self.x, self.P, self.then, self.was = None, None, 0.0, (-9.0, 0.0)          # the filter and until when it is; when and which way the rover faced at the last look
        self.odd = []                                             # when all four boards said it is quite somewhere else: how far off, rad and m
        self.v = 0.1 ** 2                                         # how far off the place can be (variance, m2): it is put down to 10 cm

    def drifted(self, now, start, odo):
        """The start turned round the rover to where it faces now: the rover's place stays, and the way it faces is right between two looks at the boards too.
        Without it 4 deg were off at the dig, and the glass is 20 cm behind the fence (simulated 2026-12-30)."""
        if self.x is None:                                        # how straight it is put down, how fast it drifts, how straight the boards stand: two, 70 cm
            self.x, self.then = np.array((start[2], 0.0, 0.0)), now              # apart and measured to 2 cm, are good to 2.5 deg
            self.P = np.diag(np.radians((5.0, 1.5 / 60, 0.8) if len(self.at) > 2 else (2.0, 1.5 / 60, 2.5)) ** 2)
        dt, self.then = max(now - self.then, 0.0), now
        F = np.array(((1.0, dt, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))
        self.x, self.P = F @ self.x, F @ self.P @ F.T + np.diag(np.radians((0.1, 0.35 / 60, 0.0)) ** 2) * dt / 60          # the drift itself changes slowly
        self.v += 0.02 ** 2 * dt                                  # 22 cm in a round of 2 minutes
        a = wrap(self.x[0] - start[2])
        return (*(np.array(odo[:2]) + rot(a) @ (np.array(start[:2]) - odo[:2])), wrap(start[2] + a))

    def _learn(self, e, noise, H):
        K = self.P @ H / noise
        self.x, self.P = self.x + K * e, self.P - np.outer(K, H @ self.P)

    def look(self, now, start, odo, p):
        """start, odo: poses in the odometry frame, p: the scan's points in the rover's. -> the new start or None"""
        start = self.drifted(now, start, odo)
        me = (*(rot(-start[2]) @ (np.array(odo[:2]) - start[:2])), wrap(odo[2] - start[2]))
        far = np.hypot(*(self.at[:, :2] - me[:2]).T).mean()
        turning, self.was = abs(wrap(odo[2] - self.was[1])) / max(now - self.was[0], 0.01), (now, odo[2])
        if far > 4.5 or far > 3.5 and not self.known:             # from further off they are not seen (17:33 on 30 December: 1 to 3 % of the scans); never recognised
            return None                                           # from near (sun, or not put up): what is out there is a rock
        seen, turns = flat_things(p), False
        seen = seen[np.hypot(*seen[:, :2].T) < far + 1.8]
        gate = min(3 * math.sqrt(self.v + 0.05 ** 2), 0.8)
        if far > 3.5:                                             # from far off they only say where it is
            d = seen[:, :2] @ rot(me[2]).T + me[:2] - self.at[:, None, :2]              # boards x things x 2
            near, same = np.argwhere((np.hypot(d[..., 0], d[..., 1]) < min(gate, 0.6)) & alike(seen[:, 2] + me[2], self.at[:, None, 2])), {}
            for i, j in near:                                     # both of two, three of four, and off by the same, or it is a rock
                same = max(same, {a: d[a, b] for a, b in near if np.abs(d[a, b] - d[i, j]).max() < 0.15}, key=len)
            if len(same) < min(len(self.at), 3):
                return None
            place = np.array(me[:2]) - np.mean(list(same.values()), 0)
        else:
            H = np.array((1.0, 0.0, 1.0))
            found = locate(seen, self.at, me, self.x[2], 3 * math.sqrt(H @ self.P @ H) + math.radians(4), gate)
            if found is None:
                return None
            *place, h, ok = found
            boards = self.at[ok, :2]
            m = boards.mean(0)
            # two of four, perhaps one of them a leg, do not say which way it faces; nor do two from near
            turns = turning < math.radians(5) and (len(boards) > 2 or len(self.at) < 3 and far > 1.6)
            e = wrap(odo[2] - h - H @ self.x)
            noise = H @ self.P @ H + 3 * 0.02 ** 2 / ((boards - m) ** 2).sum()             # each middle to 2 cm; and looks one after the other are off by the same
            off = rot(wrap(me[2] - h)) @ (m - place) + me[:2] - m
            if turns and e * e > 9 * noise or len(boards) == 4 and (e * e > 9 * noise or np.hypot(*off) > gate):
                self.odd = [v for v in self.odd if now - v[0] < 5.0] + [(now, 5 * e, *off)] * (len(boards) == 4)
                if len(self.odd) < 3 or np.ptp(self.odd, 0)[1:].max() > 0.3:          # one of them was something else
                    return None
                self.P[0, 0] += e * e                             # four of them, three times: the gyro has jumped, or the wheels have slipped far
                self._learn(e, noise + e * e, H)
                self.v = 0.4 ** 2
                self.looks.clear()
                self.odd, turns = [], False
            place = m + rot(wrap(odo[2] - self.x[0]) - h) @ (np.array(place) - m)          # seen facing the way the filter says: the place turns round their middle
        self.looks.append((now, *place, *odo[:2]))
        c = np.array([v for v in self.looks if now - v[0] < 2.5])
        c = c[:, 3:] - c[:, 1:3] @ rot(self.x[0]).T
        off = np.hypot(*(c - np.median(c, 0)).T)
        if len(c) < 6 or np.mean(off < 0.15) < 0.6:               # they do not agree: people, not boards
            return None
        if turns and off[-1] < 0.15:
            self._learn(e, noise, H)
        if now - self.last < 0.5:
            return None
        self.last, self.v = now, 1 / (1 / self.v + 1 / 0.15 ** 2)          # step by step: the first could have been something else
        self.known |= bool(far <= 3.5)
        return (*np.median(c, 0), wrap(self.x[0]))


class Tags:
    """Where the start is in the odometry frame, corrected by the numbered tags the camera reads on the boards (tags.py, operator 2027-01-01): a Kalman filter of
    the rover's place and heading in the route's frame. The way driven makes them less sure, every tag surer, each by how well a picture can tell."""
    def __init__(self, cfg):
        self.at = dict(zip([n for n, k in NUMBERS.items() if cfg[k]], places(cfg)[:, :2]))
        self.P, self.then, self.odo, self.odd = np.diag((0.5, 0.5, math.radians(5))) ** 2, None, None, 0         # started again in the middle of a run: it may be anywhere

    def begin(self, now, odo):
        """AUTO starts: it was put down by hand, to 10 cm and 3 deg."""
        self.P, self.then, self.odo = np.diag((0.1, 0.1, math.radians(3))) ** 2, now, odo

    def look(self, now, start, odo, seen):
        """start, odo: poses in the odometry frame, odo when the picture was taken; seen: [(number, m ahead, m left)]. -> the new start or None"""
        me = np.array((*(rot(-start[2]) @ np.subtract(odo[:2], start[:2])), wrap(odo[2] - start[2])))
        if self.then is not None:                                 # 60 cm off after a round of 2 minutes (1 January), and 2 deg a minute
            dx, dy = rot(-start[2]) @ np.subtract(odo[:2], self.odo[:2])
            F = np.array(((1.0, 0.0, -dy), (0.0, 1.0, dx), (0.0, 0.0, 1.0)))
            self.P = F @ self.P @ F.T + np.diag((0.055, 0.055, math.radians(0.25))) ** 2 * max(now - self.then, 0.0)
        self.then, self.odo, moved = now, tuple(odo), False
        for n, *z in seen:
            if n not in self.at:
                continue
            turn = rot(-me[2])
            at, far = turn @ (self.at[n] - me[:2]), math.hypot(*z)
            H = np.column_stack((-turn, (at[1], -at[0])))
            u = np.array(z) / far                                 # its distance by its size, to 7 cm at 3 m; its direction to 1.5 deg: how the camera and the board are mounted
            R = (0.02 + 0.01 * far + 0.003 * far ** 2) ** 2 * np.outer(u, u) + (0.02 + 0.025 * far) ** 2 * (np.eye(2) - np.outer(u, u))
            e, S = z - at, np.linalg.inv(H @ self.P @ H.T + R)
            if e @ S @ e > 14.0:                                  # not where it can be: another one, or the board fell over; five in a row are right after all
                self.odd += 1
                if self.odd < 5:
                    continue
                self.P = self.P * 10.0
                S = np.linalg.inv(H @ self.P @ H.T + R)
            K = self.P @ H.T @ S
            me, self.P, self.odd, moved = me + K @ e, (np.eye(3) - K @ H) @ self.P, 0, True
        if not moved:
            return None
        h = wrap(odo[2] - me[2])
        return (*(np.array(odo[:2]) - rot(h) @ me[:2]), h)
