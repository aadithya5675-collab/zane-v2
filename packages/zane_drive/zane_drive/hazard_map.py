"""Map of the craters and low rocks the camera sees (operator 2026-12-23: "cam should precisely map craters and small obstacles", "strictly
derive from depth model"). Pure numpy + OpenCV, no ROS; used by camera_hazards.

craters()   reads them off the heights of one depth picture. A crater's rim lies at ground level, so its outline in the picture, laid on the
            flat ground, is its true place and size, even where the bottom is hidden. (Rocks come from cam_detect: height and a steep face.)
whole()     a rock from its front, all that is in view: round, as deep as it is wide.
HazardMap   5 cm cells in the odometry frame. Every frame votes on the cells it sees: hazard +1, bare ground -0.7, or less where it often misses
            one that is there (BARE). A cell counts from `need` votes on, and every hit then leaves it 0.7 above that, so one wrong frame makes no
            hazard and one blind frame removes none. A crater that reads deeper than `sure` has two votes: of such sightings 158 of 186 are true, of the
            shallower ones 74 of 167 (bench/cam_approach.py, 2026-12-23).
things()    the map as a list: what, where, how wide, how deep or high."""
import math

import cv2
import numpy as np

CRATER, ROCK = 0, 1
BARE = (0.6, 0.8, 1.0, 1.2, 1.4)            # m from the lens the votes for bare ground are given for (camera_hazards bare_votes)


def cells(x, y, cell):
    return np.unique(np.stack((np.round(x / cell), np.round(y / cell)), 1).astype(np.int32), axis=0)


def craters(Hl, g, cfg, inside):
    """Hl: height of every pixel over the ground (m), levelled, inside: where there is picture (both from cam_detect.detect). A hollow with
    pit_core pixels deeper than pit_deep is a crater, and it reaches as far as it is pit_edge deep.
    -> [(CRATER, points (N, 2) ahead of and left of the camera, height)], bare ground (N, 2) seen in this picture, the craters' pixels."""
    X, Y = g.Xg, -g.a * g.Xg / np.maximum(g.forward, 1e-3)
    view = inside & (X >= cfg['map_x'][0]) & (X <= cfg['map_x'][1])
    low = cv2.morphologyEx(((Hl < -cfg['pit_edge']) & view).astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, lab, stats, _ = cv2.connectedComponentsWithStats(low, connectivity=8)
    core, found, pits = np.bincount(lab[Hl < -cfg['pit_deep']], minlength=n), [], np.zeros(Hl.shape, bool)
    for i in range(1, n):
        m = lab == i
        if core[i] < cfg['pit_core'] or stats[i][4] < cfg['pit_area'] or np.ptp(np.percentile(Y[m], (3, 97))) < cfg['pit_width']:
            continue
        found.append((CRATER, np.stack((X[m], Y[m]), 1), float(np.percentile(Hl[m], 10))))
        pits |= m
    bare = view & (np.abs(Hl) < cfg['pit_edge'])
    return found, np.stack((X[bare], Y[bare]), 1), pits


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
        self.v = np.zeros((2, self.n, self.n), np.float32)                   # votes now
        self.t = np.zeros((2, self.n, self.n))                               # last seen
        self.h = np.zeros((2, self.n, self.n), np.float32)                   # its depth or height
        self.ever = np.zeros((2, self.n, self.n), bool)                      # counted at least once: for the map of the whole run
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
        """[{kind, x, y, width, across, height}, ...] in m, odometry frame. A crater's height is what was seen of it: at least that deep."""
        out = []
        for kind, name in ((CRATER, 'crater'), (ROCK, 'rock')):
            n, lab, stats, mid = cv2.connectedComponentsWithStats(cv2.dilate(self.ever[kind].astype(np.uint8), np.ones((3, 3), np.uint8)), connectivity=8)
            for k in range(1, n):
                i, j = np.nonzero((lab == k) & self.ever[kind])
                if len(i) < (least if kind == ROCK else 3 * least):
                    continue
                p = (np.stack((i, j), 1) - self.n // 2) * self.cell + self.mid
                _, (a, b), _ = cv2.minAreaRect(p.astype(np.float32))
                out.append(dict(kind=name, x=round(float(p[:, 0].mean()), 2), y=round(float(p[:, 1].mean()), 2), width=round(max(a, b) + self.cell, 2),
                                across=round(min(a, b) + self.cell, 2), height=round(float(np.median(self.h[kind, i, j])), 2)))
        return out

    def picture(self, track=(), scale=4):
        """The map from above, x up, y left: craters blue, rocks red, the driven track (x, y) grey, a line every metre."""
        img = np.full((self.n, self.n, 3), 255, np.uint8)
        m = round(1 / self.cell)
        img[self.n // 2 % m::m] = img[:, self.n // 2 % m::m] = 225
        for x, y in np.reshape(track, (-1, 2)) - self.mid:
            i, j = int(round(x / self.cell)) + self.n // 2, int(round(y / self.cell)) + self.n // 2
            if 0 <= i < self.n and 0 <= j < self.n:
                img[i, j] = 120
        img[self.ever[CRATER]], img[self.ever[ROCK]] = (255, 120, 0), (0, 0, 230)
        i, j = np.nonzero((img != 255).any(2) & (img != 225).any(2))
        a, b, c, d = (max(i.min() - m, 0), i.max() + m, max(j.min() - m, 0), j.max() + m) if len(i) else (0, self.n, 0, self.n)
        return cv2.resize(img[a:b, c:d][::-1, ::-1], None, fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
