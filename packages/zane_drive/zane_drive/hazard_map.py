"""Map of the craters and low rocks the camera sees (operator 2026-12-23: "cam should precisely map craters and small obstacles", "strictly
derive from depth model"). Pure numpy + OpenCV, no ROS; used by camera_hazards.

craters()   reads them off the heights of one depth picture. A crater's rim lies at ground level, so its outline in the picture, laid on the
            flat ground, is its true place and size, even where the bottom is hidden. (Rocks come from cam_detect: height and a steep face.)
whole()     a rock from its front, all that is in view: round, as deep as it is wide.
HazardMap   5 cm cells in the odometry frame. Every frame votes on the cells it sees: hazard +1, bare ground -0.7, or less where it often misses
            one that is there (BARE). A cell counts from `need` votes on, and every hit then leaves it 0.7 above that, so one wrong frame makes no
            hazard and one blind frame removes none. A crater that reads deeper than `sure` has two votes: with the crater rule of 2026-12-23 158 of 186
            such sightings were true, of the shallower ones 74 of 167 (bench/cam_approach.py; not counted again since craters must be closed all round).
things()    the map as a list: what, where, how wide, how deep or high.
Straight    the TF-Luna (luna.py): the camera finds a crater, it confirms it, or takes it off the map when it is flat there."""
import collections
import math

import cv2
import numpy as np

from zane_drive import tof

CRATER, ROCK, HOLE = 0, 1, 2                    # HOLE: a crater a distance sensor looked into (tof.py)
BARE = (0.6, 0.8, 1.0, 1.2, 1.4)            # m from the lens the votes for bare ground are given for (camera_hazards bare_votes)


def cells(x, y, cell):
    return np.unique(np.stack((np.round(x / cell), np.round(y / cell)), 1).astype(np.int32), axis=0)


def lines(n):
    """Lines n cells long in four directions, for cv2.morphologyEx"""
    k, d = np.zeros((4, n, n), np.uint8), np.arange(n)
    k[0, n // 2], k[1, :, n // 2] = 1, 1
    s = d[n // 2 - int(n / 2 ** 1.5):n // 2 + int(n / 2 ** 1.5) + 1]
    k[2, s, s], k[3, s, n - 1 - s] = 1, 1
    return k


def craters(Hl, g, cfg, inside, dips=None):
    """Hl: height of every pixel over the ground (m), levelled, inside: where there is picture (both from cam_detect.detect).
    A crater is closed all round: on every line through it there is higher ground to both sides within pit_span. A slope, the ground behind a crest, a
    valley between heaps and a dip wider than that are open in one direction. Its depth is how far it lies under the lowest of these rims; pit_area m2
    deeper than pit_deep are a crater, and it reaches as far as it is pit_rim of its own depth.
    dips: a list that gets (x, y, height) of what is only pit_dip deep, for the distance sensors to confirm.
    -> [(CRATER, points (N, 2) ahead of and left of the camera, height)], bare ground (N, 2) seen in this picture, the craters' pixels."""
    c, mid, (x0, x1) = 0.025, Hl.shape[1] // 2, cfg['map_x']
    X, Y = np.arange(x0, x1 + 0.4, c), np.arange(-1.3, 1.3, c)             # the sand as a map, a little further for the rims behind
    r = np.nonzero((g.Xg[:, mid] > 0) & (g.Xg[:, mid] < 8))[0][::-1]
    v, f = np.interp(X, g.Xg[r, mid], r), np.interp(X, g.Xg[r, mid], g.forward[r, mid])
    u = np.interp(-Y * f[:, None] / X[:, None], g.a[0], np.arange(Hl.shape[1]), left=-9, right=-9).astype(np.float32)
    v = np.repeat(v[:, None], len(Y), 1).astype(np.float32)
    seen = (u >= 0) & (cv2.remap(inside.astype(np.float32), u, v, cv2.INTER_LINEAR) > 0.5)
    H = np.minimum(cv2.remap(np.where(inside, Hl, 0).astype(np.float32), u, v, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), cfg['pit_top'])
    for row, s in zip(H, seen):                              # beside the view it goes on as the last that was seen
        s = np.nonzero(s)[0]
        if len(s):
            row[:s[0]], row[s[-1] + 1:] = row[s[0]], row[s[-1]]
    n = int(cfg['pit_span'] / c) | 1
    P = np.pad(H, n, mode='edge')
    D = np.min([cv2.morphologyEx(P, cv2.MORPH_CLOSE, k) for k in lines(n)], axis=0)[n:-n, n:-n] - H
    low = cv2.morphologyEx(((D > cfg['pit_deep'] * cfg['pit_rim']) & seen).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab = cv2.connectedComponents(low, connectivity=8)
    found, pits = [], np.zeros(H.shape, np.uint8)
    for i in range(1, n):
        m = lab == i
        deep = float(np.percentile(D[m], 90))
        big = (D[m] > cfg['pit_deep']).sum() * c * c >= cfg['pit_area']
        if not big and (dips is None or (D[m] > cfg['pit_dip']).sum() * c * c < cfg['pit_area']):
            continue
        m &= D > deep * cfg['pit_rim']
        ij = np.nonzero(m)
        if np.ptp(ij[1]) * c < cfg['pit_width'] or np.ptp(ij[0]) * c < 0.6 * cfg['pit_width']:
            continue
        m[X > x1] = False
        if m.sum() >= 3:
            ij = np.nonzero(m)
            if not big:
                dips.append((float(X[ij[0]].mean()), float(Y[ij[1]].mean()), -deep))
                continue
            found.append((CRATER, np.stack((X[ij[0]], Y[ij[1]]), 1), -deep))
            pits |= m
    Xp, Yp = g.Xg, -g.a * g.Xg / np.maximum(g.forward, 1e-3)
    view = inside & (Xp >= x0) & (Xp <= x1)
    bare = view & (np.abs(Hl) < cfg['pit_edge'])
    at = ((np.where(view, q, -9) - q0) / c for q, q0 in ((Yp, Y[0]), (Xp, x0)))
    return found, np.stack((Xp[bare], Yp[bare]), 1), cv2.remap(pits, *(q.astype(np.float32) for q in at), cv2.INTER_NEAREST) > 0


def whole(q, cam_x, most=0.5):
    """The foot line of a rock as cam_detect gives it (from one side to the other, rover's frame), filled up to a round rock behind it. With
    the front alone the rover did not know what it swung its side into later (bench/arena_sim.py)."""
    d, across = q - (cam_x, 0.0), min(float(np.hypot(*(q[-1] - q[0]))), most)
    deep = across * np.sqrt(1 - np.linspace(-1, 1, len(q)) ** 2)
    d = d / np.maximum(np.hypot(*d.T), 1e-6)[:, None]
    return np.vstack([q] + [q[deep >= s] + s * d[deep >= s] for s in np.arange(0.04, across + 1e-6, 0.04)])


class HazardMap:
    def __init__(self, cell=0.05, size=24.0, need=2.0, most=4.0, off=0.7, bare=(0.7,) * 5, side=1.0, lens=0.23, sure=9.0):
        self.cell, self.n, self.need, self.most, self.off = cell, int(size / cell), need, most, off
        self.bare, self.side, self.lens, self.sure = bare, side, lens, sure                   # side: no such votes further to the side of the lens than this * the distance ahead
        self.v = np.zeros((3, self.n, self.n), np.float32)                   # votes now
        self.t = np.zeros((3, self.n, self.n))                               # last seen
        self.h = np.zeros((3, self.n, self.n), np.float32)                   # its depth or height
        self.ever = np.zeros((3, self.n, self.n), bool)                      # counted at least once: for the map of the whole run
        self.mid = np.zeros(2)                                               # where its middle lies in the odometry frame

    def _index(self, pts, pose):
        c, s, pose = math.cos(pose[2]), math.sin(pose[2]), np.array(pose[:2]) - self.mid
        ij = cells(pose[0] + c * pts[:, 0] - s * pts[:, 1], pose[1] + s * pts[:, 0] + c * pts[:, 1], self.cell) + self.n // 2
        return ij[((ij >= 0) & (ij < self.n)).all(1)].T

    def add(self, t, pose, found, bare, near=0.75):
        """One frame: found and bare as craters() gives them but in the rover's frame, pose (x, y, yaw) when it was taken. Something first seen
        nearer than `near` counts at once: there is no time for a second look."""
        go = np.round((np.array(pose[:2]) - self.mid) / self.cell).astype(int)
        if np.abs(go).max() > self.n // 2 - 3 / self.cell:                   # 3 m from its edge, driven there by hand say: its middle goes along
            self.mid = self.mid + go * self.cell
            for a in (self.v, self.t, self.h, self.ever):
                (k, i, j), was = np.nonzero(a), a[a != 0]
                a[:], i, j = 0, i - go[0], j - go[1]
                q = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
                a[k[q], i[q], j[q]] = was[q]
        hit = np.zeros((2, self.n, self.n), bool)
        for kind, pts, h in found:
            i, j = self._index(pts, pose)
            hit[kind, i, j] = True
            v = self.v[kind, i, j] + (2 if kind == CRATER and h < -self.sure else 1)
            counts = (v >= self.need) | (pts[:, 0].min() < near)
            self.v[kind, i, j] = np.where(counts, np.clip(v, self.need + self.off, self.most), v)
            self.h[kind, i, j] = np.where(self.t[kind, i, j] > 0, .7 * self.h[kind, i, j] + .3 * h, h)
            self.t[kind, i, j] = t
        if len(bare):
            i, j = self._index(bare, pose)
            x, y = (np.stack((i, j)) - self.n // 2) * self.cell + (self.mid - pose[:2])[:, None]
            x, y = math.cos(pose[2]) * x + math.sin(pose[2]) * y - self.lens, math.cos(pose[2]) * y - math.sin(pose[2]) * x
            votes = np.interp(np.hypot(x, y), BARE, self.bare) * (np.abs(y) < self.side * x)
            for kind in (CRATER, ROCK):
                q = ~hit[kind, i, j]
                self.v[kind, i[q], j[q]] = np.maximum(self.v[kind, i[q], j[q]] - votes[q], 0)
        self.ever |= self.v >= self.need

    def hole(self, t, pose, spot, r=0.2, near=0.35, depth=0.05):
        """A ToF sensor looks into a hole at `spot` (x, y in the rover's frame): as big as the camera sees it, if that has a crater within `near` m of there,
        else a round one of radius r that begins there (rule of zane v1). The camera's votes for bare ground do not take it away. -> True: sized by the camera"""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        at = lambda x, y: (np.array([pose[0] + c * x - s * y, pose[1] + s * x + c * y]) - self.mid) / self.cell + self.n // 2
        cam = np.argwhere(self.v[CRATER] > 0)
        d = np.hypot(*(cam - at(*spot)).T) * self.cell
        sized = bool(len(d)) and d.min() <= near
        if sized:
            lab = cv2.connectedComponents((self.v[CRATER] > 0).astype(np.uint8), connectivity=8)[1]
            m = lab == lab[tuple(cam[d.argmin()])]
        else:
            m = np.hypot(*(np.indices((self.n, self.n)) - at(spot[0] + r - 0.05, spot[1])[:, None, None])) * self.cell <= r         # 5 cm: driven on while it made sure
        self.v[HOLE][m], self.t[HOLE][m], self.h[HOLE][m] = self.most, t, -depth
        self.ever[HOLE] |= m
        return sized

    def points(self, kind, now=None, keep=np.inf, pose=None, near=0.9):
        """Cells that count, odometry frame (N, 2); older than keep s only while the rover is within `near` m of them, else they are given up."""
        i, j = np.nonzero(self.v[kind] >= self.need)
        p = (np.stack((i, j), 1) - self.n // 2) * self.cell + self.mid
        if now is None:
            return p
        ok = now - self.t[kind, i, j] < keep
        if pose is not None:
            ok |= np.hypot(p[:, 0] - pose[0], p[:, 1] - pose[1]) < near
            self.v[kind, i[~ok], j[~ok]] = 0
        return p[ok]

    def things(self, least=3):
        """[{kind, x, y, width, across, height}, ...] in m, odometry frame. A crater's height is what was seen of it: at least that deep. by: 'tof' if a ToF sensor found it."""
        out = []
        for kind, name in ((CRATER, 'crater'), (ROCK, 'rock'), (HOLE, 'crater')):
            n, lab, stats, mid = cv2.connectedComponentsWithStats(cv2.dilate(self.ever[kind].astype(np.uint8), np.ones((3, 3), np.uint8)), connectivity=8)
            for k in range(1, n):
                i, j = np.nonzero((lab == k) & self.ever[kind])
                if len(i) < (least if kind == ROCK else 3 * least):
                    continue
                p = (np.stack((i, j), 1) - self.n // 2) * self.cell + self.mid
                _, (a, b), _ = cv2.minAreaRect(p.astype(np.float32))
                out.append(dict(kind=name, x=round(float(p[:, 0].mean()), 2), y=round(float(p[:, 1].mean()), 2), width=round(max(a, b) + self.cell, 2),
                                across=round(min(a, b) + self.cell, 2), height=round(float(np.median(self.h[kind, i, j])), 2), **({'by': 'tof'} if kind == HOLE else {})))
        return out

    def picture(self, track=(), scale=4):
        """The map from above, x up, y left: craters blue, those a ToF sensor found purple, rocks red, the driven track (x, y) grey, a line every metre."""
        img = np.full((self.n, self.n, 3), 255, np.uint8)
        m = round(1 / self.cell)
        img[self.n // 2 % m::m] = img[:, self.n // 2 % m::m] = 225
        for x, y in np.reshape(track, (-1, 2)) - self.mid:
            i, j = int(round(x / self.cell)) + self.n // 2, int(round(y / self.cell)) + self.n // 2
            if 0 <= i < self.n and 0 <= j < self.n:
                img[i, j] = 120
        img[self.ever[CRATER]], img[self.ever[HOLE]], img[self.ever[ROCK]] = (255, 120, 0), (200, 0, 160), (0, 0, 230)
        i, j = np.nonzero((img != 255).any(2) & (img != 225).any(2))
        a, b, c, d = (max(i.min() - m, 0), i.max() + m, max(j.min() - m, 0), j.max() + m) if len(i) else (0, self.n, 0, self.n)
        return cv2.resize(img[a:b, c:d][::-1, ::-1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)


class Straight:
    """The TF-Luna looks at one line in the middle of the way, 33 cm before the bumper, and helps the camera (operator 2027-01-01): it only speaks of craters the camera has found. One it sees deep is
    confirmed, only said and recorded. One with its middle flat and nothing deep in it was none. How deep: under the sand the wheels stand on, by the gyro board's angle (tof.deeper), against what it
    usually finds. In the five runs of that morning the line would have met 3 of the 13 craters that came up in the way. Not tried on sand."""
    DOWN = math.radians(tof.DOWN['luna'])
    LENS = tof.BEAMS['luna'][0] - tof.BEAMS['luna'][2] / 100 * math.cos(DOWN)            # m ahead of base_link
    FLAT, SURE, LEAST, MOST = 3.5, 100, 6, 0.75             # cm: nearer to the usual than this is sand; readings before the usual is known, and in the middle of a crater, 1 cm of way each; so many of these flat: none

    def __init__(self, deep=6.0):
        self.limit, self.usual, self.votes, self.mid, self.told = deep, collections.deque(maxlen=1500), None, None, set()

    def look(self, rows, noses, odom, hmap):
        """The readings (t, cm) of a moment, with the rover's rows (t, angle of the nose, rad up) and (t, x, y, yaw) from about then"""
        r, q, o = np.array(rows), np.array(noses), np.array(odom)
        nose, (x, y, h) = np.interp(r[:, 0], *q.T), (np.interp(r[:, 0], o[:, 0], v) for v in (o[:, 1], o[:, 2], np.unwrap(o[:, 3])))
        low = np.array([tof.deeper('luna', cm, n) for cm, n in zip(r[:, 1], nose)])
        if math.dist((x[0], y[0]), (x[-1], y[-1])) > 0.02:                     # standing, it would take one spot for the usual sand
            self.usual.extend(low)
        if len(self.usual) < self.SURE:
            return
        low -= np.median(self.usual)
        ahead = self.LENS + r[:, 1] / 100 * np.cos(self.DOWN - nose)
        P = np.column_stack((x + np.cos(h) * ahead, y + np.sin(h) * ahead))
        if self.votes is None or not np.array_equal(self.mid, hmap.mid):       # the map's middle has moved along
            self.votes, self.mid = np.zeros((3, hmap.n, hmap.n), np.int32), hmap.mid.copy()
        for votes, p in zip(self.votes, (P, P[np.abs(low) < self.FLAT])):
            np.add.at(votes, tuple(np.clip(np.round((p - hmap.mid) / hmap.cell).astype(int) + hmap.n // 2, 0, hmap.n - 1).T), 1)        # every reading, not each cell once
        self.votes[2] += cv2.dilate(self._on(hmap, P[low > self.limit]), np.ones((5, 5), np.uint8))           # the camera may have it 10 cm off

    def keep(self, hmap, p, act=True):
        """The craters p of the camera (N, 2) without those that are none; and [(x, y, is it one)] of those it speaks of for the first time"""
        if self.votes is None or not len(p):
            return p, []
        i, j = np.round((p - hmap.mid) / hmap.cell).astype(int).T + hmap.n // 2
        lab, ok, new = cv2.connectedComponents(self._on(hmap, p), connectivity=8)[1][i, j], np.ones(len(p), bool), []
        for k in np.unique(lab):                                               # a whole crater goes or stays
            m = lab == k
            mid = p[m].mean(0)
            near = np.hypot(*(p[m] - mid).T) <= max(0.5 * math.sqrt(m.sum() / math.pi), 1.0) * hmap.cell                    # its middle half
            (seen, flat), deep = self.votes[:2, i[m][near], j[m][near]].sum(1), self.votes[2, i[m], j[m]].max()
            if deep < 2 and (deep or seen < self.LEAST or flat <= self.MOST * seen):
                continue
            ok[m] = deep > 1
            if all(math.dist(mid, q) > 0.4 for q in self.told):
                self.told.add(tuple(mid))
                new.append((*mid, deep > 1))
        return p[ok] if act else p, new

    def _on(self, hmap, p):
        """The points as cells of the map"""
        B = np.zeros((hmap.n, hmap.n), np.uint8)
        if len(p):
            B[tuple(hmap._index(p, (0.0, 0.0, 0.0)))] = 1
        return B
