"""Position in the open sand arena (operator 2026-12-22): heading = the STM32 gyro, distance = lidar.

Why: in the arena few rays return, and yalio (no motion hint, no limit on a bad step) lost its heading by 99-280 deg and
jumped up to 1.2 m, so routes turned the wrong way. Here each scan is only shifted (never rotated): every shift the wheels
could have made since the last scan is tried on the key scans of the last metre, and the best fit is taken. Sand can slow
the rover down but not push it: a step is never longer than the same motor power gives on a hard floor (+ 20 %).
The scan matching keeps nothing older than the last `keys` key scans. On top of it (marks, 2026-12-24) the middles of rocks, heaps and posts are kept as
landmarks for the whole run: the rover rocks by +-2 deg while it drives, the level scan then cuts domes and heaps higher or lower, and matching their rims
is off by that much. 13 arena bags, distance driven compared with the walls (looked at only for this check), median / 90 %: after 3 s 5.1/18 -> 4.0/13 cm,
after 10 s 8.8/52 -> 5.4/16 cm (the check itself is good to about 3/9 cm); simulator, true position: 3.0/9 -> 1.5/5 cm after 3 s (each axis).
Something that walks past with few rocks in view takes the position along, with or without landmarks: nobody in the arena while it drives by itself.
19 bags of 2026-12-22 (bench/gyro_odom_replay.py): room 2 cm off yalio after 5 s, 4 cm after 10 s; arena, how well a scan
lands on those of 2-8 s before: 5 cm, yalio 13 cm. Tried and rejected: kinematic-icp, Cartographer, csm, yalio at 8 m, and
matching point to point.

With fusion (arena test 4, 2026-12-24) the camera measures the way too (cam_odom.py, /camera/motion): the own track is bent to it, and where the lidar sees too
little it alone says how far the rover went.

/scan, /stm/yaw, /esc/pulse_us -> /odom_gyro. Goes silent (whoever needs the position must stop) when
  - no scan has fitted the key scans for max_lost_s (nor the camera measured anything): fewer than min_pts points, or under min_share of them within 6 cm of the map
    (sand: half of a scan fits, 95 % of the scans over 17 %; room: 90 %). Once it stands, its guess of where that is counts
  - the lidar keeps contradicting the gyro (gyro fault: once, run 20261222_010450, the yaw was plainly wrong; there 10 checks in a row
    disagree without walls, 75 with; at most 1 and 3 in 22 good runs). For 3 s: it was for good, and one false alarm would have ended the run.
"""
import math
import time
from collections import deque

import cv2
import numpy as np

RES = 0.02                              # m, matching grid
PAD = 14                                # cells round the scan: more than one step can move it
FLOOR_K, FLOOR_DEAD = 0.0034, 63.0      # hard floor, m/s = K * (us - DEAD): 0.10 at 93 us, 0.55 at 225 (6 room bags)
SAND_K, SAND_DEAD = 0.0037, 104.0       # sand (15 arena bags): 0.01 m/s at 93 us, 0.17 at 155, 0.45 at 225


def on_wall(p, long=1.5, jump=1.2, rng=np.random.default_rng(0)):
    """Mask of the points on a straight run of `long` m or more, holes up to `jump` m allowed: arena walls. The rulebook forbids the autonomy to
    use them, so gyro_odom does not look at them. Rocks, mounds, posts and the column are shorter and stay."""
    p, wall, left = np.asarray(p, float), np.zeros(len(p), bool), np.ones(len(p), bool)
    for _ in range(12):
        k = np.flatnonzero(left)
        if len(k) < 8:
            break
        q = p[k[::max(1, len(k) // 150)]]
        a, b = q[rng.integers(len(q), size=(2, 100))]                 # lines through two points each; the one with most points on it counts
        d = b - a
        n = np.hypot(*d.T)
        a, d = a[n > 0.4], d[n > 0.4] / n[n > 0.4, None]
        if not len(a):
            break
        i = (np.abs((q[:, 0] - a[:, :1]) * d[:, 1:] - (q[:, 1] - a[:, 1:]) * d[:, :1]) < 0.04).sum(1).argmax()
        r = p - a[i]
        near = np.abs(r[:, 0] * d[i, 1] - r[:, 1] * d[i, 0]) < 0.07
        at = r @ d[i]
        on = np.flatnonzero(near & left)
        on = on[at[on].argsort()]
        part = max(np.split(on, np.flatnonzero(np.diff(at[on]) > jump) + 1), key=lambda j: at[j[-1]] - at[j[0]] if len(j) else 0)
        left[part] = False
        if len(part) >= 8 and at[part[-1]] - at[part[0]] >= long:
            wall |= near                                              # and what else lies on that line
            left &= ~near
    return wall


def things(p, lidar, gap=0.10, most=0.35):
    """The compact things in a scan (points in the order of the beams, rover frame): rows of middle x, y, distance from the lidar. The middle is that
    of the circle between the two outer beams that touches the nearest points: when the rover rocks, the scan cuts domes and heaps higher or lower and
    their rims move by 5-10 cm, but not their middles."""
    q = p - lidar
    r = np.hypot(*q.T)
    cut = np.flatnonzero(np.hypot(*(np.roll(q, -1, axis=0) - q).T) > gap + 0.02 * r)      # another thing begins after these points
    out = []
    for i, j in zip(np.roll(cut, 1) + 1, cut):
        k = np.arange(i, j + 1 + len(q) * (j < i)) % len(q)
        if len(k) < 3:
            continue
        u, v = q[k[0]] / r[k[0]], q[k[-1]] / r[k[-1]]
        half = abs(math.atan2(u[0] * v[1] - u[1] * v[0], u @ v)) / 2 + 0.0044
        sin = math.sin(min(half, 1.2))
        far = np.sort(r[k])[:max(2, len(k) // 4)].mean() / max(1 - sin, 0.4)
        if sin > 0.6 or far * sin > most:
            continue
        for e, o in ((k[0], k[0] - 1), (k[-1], (k[-1] + 1) % len(q))):                    # half hidden behind something nearer: that rim is not its own
            if r[o] < r[e] - 0.1 and q[e] @ q[o] > math.cos(0.03) * r[e] * r[o]:
                break
        else:
            m = (u + v) / np.hypot(*(u + v)) * far
            out.append((*(m + lidar), far))
    return np.array(out).reshape(-1, 3)


class GyroOdom:
    def __init__(self, keys=15, key_m=0.12, key_scans=8, max_pts=250, trunc=0.12, prior=0.01, min_pts=5, side=0.03, side_straight=0.01, pivot_x=-0.12,
                 min_us=80.0, fault_deg=8, fault_checks=8, min_share=0.15, max_lost_s=3.0, link=0.30, walls=False,
                 marks=True, gate=0.30, born=0.30, lidar=(0.0, 0.0), cam_share=0.6):
        self.key_m, self.key_scans, self.max_pts, self.trunc, self.prior = key_m, key_scans, max_pts, trunc, prior
        self.min_pts, self.side, self.min_us, self.link = min_pts, side, min_us, link
        self.side_straight, self.pivot_x, self.walls = side_straight, pivot_x, walls
        self.fault_deg, self.fault_checks, self.min_share, self.max_lost_s = fault_deg, fault_checks, min_share, max_lost_s
        self.keys, self.key_t = deque(maxlen=keys), deque(maxlen=keys)                # key scans, world frame, and when they were taken
        self.xy, self.step, self.yaw = np.zeros(2), np.zeros(2), None
        self.n, self.last_key = 0, (0, np.zeros(2), 0.0)
        self.matched, self.fault, self.fault_t, self.lost_s = False, False, -9.0, 0.0     # lost_s: driven this long without a scan that fits
        self.profiles = deque(maxlen=6)               # (points, yaw, position) of the last scans, for the gyro check
        # landmarks: the middles of rocks, heaps and posts, kept for the whole run (not with walls: pieces of them would look like things).
        # Rows of x, y, times seen, last scan, rover x, y and own x, y when first seen, trusted
        self.marks, self.gate, self.born, self.lidar = np.zeros((0, 9)) if marks and not walls else None, gate, born, np.array(lidar)
        self.contra, self.checked = 0, 0              # checks in a row in which the lidar contradicts the gyro; scan number of the last one
        # with the camera (camera()): its share where the lidar fits too; per scan: time, x, y, yaw and, summed up since the start, how far back, forward and to
        # the side the motors can have taken it, and how much of that with a scan that fitted
        self.cam_share, self.t, self.track, self.reach = cam_share, 0.0, deque(maxlen=60), np.zeros(4)
        self.cam = self.pace = None                   # its last way: from when, until when, m, how far the track was bent to it; its last speed: from when, until when, m/s
        self.kind, self.since = 0, 0.0                # what the motors do: 1 forward, -1 back, 0 stand or turn on the spot; since when

    def update(self, pts, yaw, us, dt, t=0.0):
        """pts (N, 2) rover frame, yaw (rad, unwrapped) at the scan, us = forward pulse offset (0 = turning on the spot or
        standing), dt s since the last scan, t its time (only camera() needs it). Returns (x, y, yaw)."""
        pts, self.t, turned = np.asarray(pts, float).reshape(-1, 2), t, 0.0 if self.yaw is None else abs(yaw - self.yaw)
        if not self.walls:
            pts = pts[~on_wall(pts)]
        kind = 0 if abs(us) < self.min_us else math.copysign(1, us)
        if kind != self.kind:
            self.kind, self.since = kind, t
        self._step(pts, yaw, us, dt)
        top, swing = 1.2 * FLOOR_K * (abs(us) - FLOOR_DEAD) * dt if kind else 0.0, 0.15 * turned if turned >= 0.003 else 0.0
        self.reach = self.reach + (-top * (kind < 0) - swing, top * (kind > 0) + swing, swing, (top + swing) * self.matched)
        self.track.append(np.array((t, *self.xy, yaw, *self.reach)))
        self._check_gyro(pts, yaw)
        if self.contra >= self.fault_checks:
            self.contra, self.fault_t = 0, t
        self.fault = 0.0 <= t - self.fault_t < 3.0
        return self.xy[0], self.xy[1], yaw

    def go_on(self, xy, yaw, us, gone, marks=()):
        """This program was started again in the middle of a run: on from its last position and what the rover has driven since at that power, 1.2 s at most (without
        a position it stands). marks: the landmarks it had, they take away what is wrong with that."""
        if self.marks is not None and len(marks):
            m = np.array(marks, float)
            self.marks = m[m[:, 8] > 0]
        way = math.copysign(SAND_K * max(abs(us) - SAND_DEAD, 0.0), us) * min(gone, 1.2)
        self.xy = np.array(xy, float) + way * np.array((math.cos(yaw), math.sin(yaw)))
        self.last_key = 0, self.xy.copy(), yaw

    def camera(self, t0, t1, dx, dy):
        """The way from t0 to t1 as the camera measured it on the ground (cam_odom.py), known a little later: the own track since t0 is bent to it, wholly where no
        scan fitted, else by cam_share. -> was it used?"""
        if len(self.track) < 2 or not self.track[0][0] <= t0 < t1 <= self.track[-1][0] + 0.1:
            return False
        q, way = np.array(self.track), np.array((dx, dy))
        a, b = (np.array([np.interp(t, q[:, 0], q[:, i]) for i in range(1, 8)]) for t in (t0, t1))
        back, forth, side, fits = b[3:] - a[3:]
        c, s, far = math.cos((a[2] + b[2]) / 2), math.sin((a[2] + b[2]) / 2), forth - back - side
        if far < 0.01 or not back - 0.04 < c * dx + s * dy < forth + 0.04 or abs(c * dy - s * dx) > side + 0.04:         # it stood; or the motors cannot have done that: a wrong fit
            return False
        then, gone, bent = self.cam[1:] if self.cam and self.cam[0] == t0 and self.cam[1] < t1 else (t0, 0 * way, 0 * way)       # measured from the same picture as the last one: this replaces it
        more = (1 - (1 - self.cam_share) * fits / far) * (way - b[:2] + a[:2] + bent) - bent

        def part(t):
            return min(max((t - t0) / (t1 - t0), 0.0), 1.0) * more
        for p in self.track:
            p[1:3] += part(p[0])
        for i, t in enumerate(self.key_t):
            self.keys[i] = self.keys[i] + part(t)
        n, at, yaw = self.last_key
        self.last_key = n, at + part(self.key_t[-1]), yaw
        self.xy = self.xy + part(self.t)
        self.cam, self.pace = (t0, t1, way, bent + more), (then, t1, (way - gone) / (t1 - then))
        self.lost_s = min(self.lost_s, max(self.t - t1, 0.0))
        return True

    def seen(self):
        """Has the camera measured how fast it goes, just now and since it set off?"""
        return bool(self.pace) and self.pace[0] >= self.since and self.t - self.pace[1] < 1.0

    def _step(self, pts, yaw, us, dt):
        full, pts = pts, pts[::max(1, math.ceil(len(pts) / self.max_pts))]
        turned = 0.0 if self.yaw is None else yaw - self.yaw
        self.yaw, self.matched, self.n = yaw, False, self.n + 1
        body = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])   # rows: ahead, left
        w = pts @ body
        if not self.keys:
            self._keep(full @ body + self.xy)
            return
        driving = abs(us) >= self.min_us
        if not driving and abs(turned) < 0.003:           # standing still: no creep from matching noise
            self.step = np.zeros(2)
            if self.lost_s:                               # nor any more lost: it goes on from here. Else a route would never move again
                self.lost_s = 0.0
                self._keep(full @ body + self.xy)
            self._by_marks(full, body, False)
            return
        top = 1.2 * FLOOR_K * (abs(us) - FLOOR_DEAD) * dt if driving else 0.0
        slack, side = (0.025, self.side) if abs(turned) >= 0.01 else (0.01, self.side_straight)      # turning shifts it a little
        lo, hi = (-slack, top + slack) if us >= 0 else (-top - slack, slack)
        # guess: between the last step and what this power gives in sand. It only counts where the view does not tell (long bare
        # walls beside it): with the last step alone it stayed at 0 there from a standing start
        law = math.copysign(SAND_K * max(abs(us) - SAND_DEAD, 0.0), us) * dt if driving else 0.0
        about = self.pivot_x * np.array([math.cos(turned) - 1, -math.sin(turned)])          # it turns round a point behind base_link
        move = np.clip(body @ self.pace[2] * dt if driving and self.seen() else 0.5 * (body @ self.step + about) + (0.5 * law, 0.0), (lo, -side), (hi, side))
        move = self._search(w, body, move, lo, hi, side)
        self.lost_s = 0.0 if self.matched else self.lost_s + dt
        d = move @ body
        self.xy = self.xy + d
        self.step = 0.5 * self.step + 0.5 * d
        self._by_marks(full, body, True)
        if not self.matched and self.lost_s <= self.max_lost_s:
            return                                        # a guessed place gets on the map only when nothing on it fits any more
        if np.hypot(*(self.xy - self.last_key[1])) > self.key_m or self.n - self.last_key[0] >= self.key_scans \
                or abs(yaw - self.last_key[2]) > 0.17:
            self._keep(full @ body + self.xy)

    def _by_marks(self, pts, body, moving):
        """Lays the things in this scan on the landmarks and moves the position the scan matching gave there (when moving); then learns from them."""
        if self.marks is None or len(pts) < 3:
            return
        t = things(pts, self.lidar)
        seen, m, pairs = t[:, :2] @ body, self.marks, []
        d = np.hypot(*(seen[:, None] + self.xy - m[None, :, :2]).transpose(2, 0, 1)) + 0.05 * (m[None, :, 8] == 0)     # the nearest first, a trusted one before a new one
        while d.size and d.min() < self.gate:
            i, j = np.unravel_index(d.argmin(), d.shape)
            pairs.append((i, j))
            d[i], d[:, j] = 9.0, 9.0
        good = np.array([(i, j) for i, j in pairs if m[j, 8]], int).reshape(-1, 2)
        if moving and len(good):
            off = m[good[:, 1], :2] - seen[good[:, 0]] - self.xy
            w = 1 / (0.02 + 0.01 * t[good[:, 0], 2]) ** 2                       # m, how well a middle is seen from there
            prior = body.T @ np.diag((0.06 ** -2, 0.03 ** -2)) @ body           # the scan matching: 6 cm ahead, 3 cm sideways
            move, trust = np.zeros(2), 1.0
            for _ in range(6):                                                  # one that has little in common with the others counts little
                move = np.linalg.solve(prior + np.eye(2) * (w * trust).sum(), (w * trust) @ off)
                trust = 1 / (1 + w * ((off - move) ** 2).sum(1) / 2.25)
            self.xy = self.xy + move
        if moving and not self.matched and len(good) < 2:                       # the place is a guess: nothing to learn from it
            return
        at = seen + self.xy
        for i, j in pairs:
            m[j, 2:4] = m[j, 2] + 1, self.n
            if not m[j, 8] or moving and np.hypot(*(at[i] - m[j, :2])) < 0.15:  # standing, its own error would creep into them; and another thing beside it would move it
                m[j, :2] += (at[i] - m[j, :2]) / min(m[j, 2], 40)
            if not m[j, 8] and m[j, 2] >= 4 and np.hypot(*(self.xy - m[j, 4:6])) >= self.born:       # seen from two places at the same spot: a thing. Else a
                m[j, 8] = np.hypot(*(at[i] - m[j, 6:8])) < 0.15                                      # piece of a wall or a line in the sand that goes along with the rover
                m[j, 4:8] = *self.xy, *at[i]
        new = [(*at[i], 1, self.n, *self.xy, *at[i], 0) for i in set(range(len(t))) - {i for i, _ in pairs} if not len(m) or np.hypot(*(at[i] - m[:, :2]).T).min() > self.gate - 0.05]
        self.marks = np.vstack((m[(m[:, 8] > 0) | (self.n - m[:, 3] < 13)], np.array(new).reshape(-1, 9)))

    def _keep(self, w):
        """Key scan, neighbouring points joined to lines: the beams hit a long wall at the same angles every time, so with points
        alone 'did not move' always fits best there (a corridor read 0 m for 2.8 m driven)."""
        d = np.diff(w, axis=0)
        gap = np.hypot(*d.T)
        # one surface: close together, or (a wall seen at a shallow angle, points up to 2 m apart) both ends on a straight run
        two = d[:-1] + d[1:]
        bend = np.abs(d[:-1, 0] * two[:, 1] - d[:-1, 1] * two[:, 0]) / np.maximum(np.hypot(*two.T), 1e-6)
        run = np.concatenate(([False], bend < 0.03, [False]))
        n = np.where((gap < self.link) | (run[:-1] & run[1:] & (gap < 2.0)), np.ceil(gap / RES), 1).astype(int)
        i = np.repeat(np.arange(len(d)), n)
        f = (np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n)) / n[i]
        self.keys.append(np.vstack((w[i] + f[:, None] * d[i], w[-1:])))
        self.key_t.append(self.t)
        self.last_key = (self.n, self.xy.copy(), self.yaw)

    def _search(self, w, body, guess, lo, hi, side):
        """The (ahead, left) step within the limits that lays the scan best on the key scans; the guess if too few points."""
        if len(w) < self.min_pts:
            return guess
        near = w + self.xy
        o = np.floor(near.min(0) / RES).astype(int) - PAD
        size = np.floor(near.max(0) / RES).astype(int) + PAD + 1 - o
        ij = np.floor(np.vstack(self.keys) / RES).astype(int) - o
        ij = ij[((ij >= 0) & (ij < size)).all(1)]
        if len(ij) < self.min_pts:
            return guess
        img = np.ones((size[1], size[0]), np.uint8)
        img[ij[:, 1], ij[:, 0]] = 0
        far = np.minimum(cv2.distanceTransform(img, cv2.DIST_L2, 5) * RES, self.trunc).ravel()   # m to the nearest map point

        def cost(steps):
            q = (near[None] + (steps @ body)[:, None] - o * RES) / RES - 0.5
            f = np.floor(q).astype(np.int32)
            a, b = np.moveaxis(q - f, -1, 0)
            f = np.clip(f, 0, size - 2)
            j = f[..., 1] * size[0] + f[..., 0]
            d = (1 - b) * ((1 - a) * far[j] + a * far[j + 1]) + b * ((1 - a) * far[j + size[0]] + a * far[j + size[0] + 1])
            return d.mean(1) + self.prior * np.abs(steps - guess) @ np.array([1.0, 1.5]), (d < 0.06).mean(1)
        g = np.meshgrid(np.arange(lo, hi + 0.015, 0.015), np.linspace(-side, side, 2 * math.ceil(side / 0.015 - 1e-9) + 1))
        steps = np.stack(g, -1).reshape(-1, 2)
        best = steps[cost(steps)[0].argmin()]
        g = np.meshgrid(np.arange(-3, 4) * 0.004, np.arange(-3, 4) * 0.004)
        steps = np.vstack((np.clip(best + np.stack(g, -1).reshape(-1, 2), (lo, -side), (hi, side)), guess))
        c, share = cost(steps)
        i = c.argmin()
        self.matched = bool(share[i] >= max(self.min_share, (self.min_pts - 1) / len(w)))      # of few points nearly all must fit
        return steps[i] if self.matched else guess

    @staticmethod
    def _ranges(pts):
        prof = np.full(360, np.nan)
        prof[np.degrees(np.arctan2(pts[:, 1], pts[:, 0])).round().astype(int) % 360] = np.hypot(pts[:, 0], pts[:, 1])
        return prof

    def _check_gyro(self, pts, yaw):
        """Which rotation makes this scan look like the one 5 scans (~0.4 s) ago? A clearly better one than the gyro's, more than
        fault_deg away from it, contradicts the gyro. The old scan is looked at from where the rover is now: a rock passed at 1 m
        otherwise looks like 10 deg of turning."""
        self.profiles.append((pts, yaw, self.xy.copy()))
        if len(self.profiles) < 6:
            return
        old, old_yaw, xy = self.profiles[0]
        gyro = int(round(math.degrees(yaw - old_yaw)))
        turn = np.arange(-45, 46)
        if abs(gyro) > 43:
            return
        c, s = math.cos(old_yaw), math.sin(old_yaw)
        prof, old = self._ranges(pts), self._ranges(old - (self.xy - xy) @ np.array([[c, -s], [s, c]]))
        d = np.abs(prof[(np.arange(360)[None] - turn[:, None]) % 360] - old[None])
        n = np.isfinite(d).sum(1)
        cost = np.where(n > 40, np.nansum(np.minimum(d, 0.5), 1) / np.maximum(n, 1), np.inf)
        near = cost[np.abs(turn - gyro) <= 2].min()
        best = int(cost.argmin())
        if np.isfinite(near):
            if self.n - self.checked > 13:                # over 1 s without a check (sand: 8 of 10 scans show too little): not in a row
                self.contra = 0
            self.checked = self.n
            self.contra = self.contra + 1 if abs(turn[best] - gyro) > self.fault_deg and cost[best] < 0.6 * near else 0


def add_yaw(yaw, t, y):
    """Appends a gyro reading, unwrapped onto the one before it."""
    yaw.append((t, yaw[-1][1] + (y - yaw[-1][1] + math.pi) % (2 * math.pi) - math.pi if yaw else y))


def heading_at(yaw, t):
    """Heading at time t from the gyro readings [(time, unwrapped yaw)] received so far, carried on at the last rate (at most 0.15 s):
    the newest of them is up to 0.1 s old, 2-6 deg in a turn."""
    (t0, y0), (t1, y1) = yaw[-2], yaw[-1]
    if t >= t1:
        return y1 + (y1 - y0) / max(t1 - t0, 1e-3) * min(t - t1, 0.15)
    return float(np.interp(t, [q[0] for q in yaw], [q[1] for q in yaw]))


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, Float64MultiArray, Int32MultiArray
    from tf2_ros import Buffer, TransformListener
    from zane_drive import state

    class GyroOdomNode(state.Steady, Node):
        def __init__(self):
            super().__init__('gyro_odom')
            self.r_min = self.declare_parameter('range_min', 0.30).value
            self.r_max = self.declare_parameter('range_max', 8.0).value
            self.odo = GyroOdom(walls=self.declare_parameter('use_walls', False).value, marks=self.declare_parameter('use_marks', True).value)
            self.yaw = deque(maxlen=20)                # (t, unwrapped yaw)
            self.us, self.peak, self.scan_t = 0.0, 0.0, None   # forward power now; the strongest since the last scan
            self.keep = self.declare_parameter('keep_state', False).value
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.pub = self.create_publisher(Odometry, 'odom_gyro', 10)
            self.create_subscription(Float32, 'stm/yaw', lambda m: add_yaw(self.yaw, time.monotonic(), float(m.data)), 20)
            if self.declare_parameter('fusion', False).value:
                self.create_subscription(Float64MultiArray, 'camera/motion', lambda m: self.odo.camera(*m.data), 10)
            self.create_subscription(Int32MultiArray, 'esc/pulse_us', self._on_pulses, 20)
            self.create_subscription(LaserScan, 'scan', self._on_scan, QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))      # the newest, not those that waited

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_pulses(self, m):
            if len(m.data) == 2:
                r, l = 1500 - m.data[0], 1500 - m.data[1]
                self.us = (r + l) / 2 if r * l > 0 else 0.0
                self.peak = max(self.peak, self.us, key=abs)

        def _on_scan(self, m):
            now = time.monotonic()                     # the Pi's clock jumps when it gets the time from the network; the camera's times are by that one, though
            if len(self.yaw) < 2 or now - self.yaw[-1][0] > 0.2:
                return                                 # no trustworthy heading: say nothing, the route stops
            try:
                t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
            except Exception:
                return
            if self.keep and self.scan_t is None and (d := state.load('place')):       # started again. The bridge too? Then the STM32 stopped the rover after 0.3 s
                self.odo.go_on(d['xy'], d['yaw'], d['us'], min(d['ago'], 0.4) if state.load('yaw').get('born', 0.0) > now - d['ago'] else d['ago'], d['marks'])
                self.get_logger().warn(f"started again: on from ({self.odo.xy[0]:.2f}, {self.odo.xy[1]:.2f}), {d['ago']:.1f} s later")
            dt = 0.077 if self.scan_t is None else min(max(now - self.scan_t, 0.02), 0.3)
            us, self.peak, self.scan_t = self.peak, self.us, now
            lyaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
            r = np.asarray(m.ranges, float)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment + lyaw
            ok = np.isfinite(r) & (r > self.r_min) & (r < self.r_max)
            self.odo.lidar = np.array([t.translation.x, t.translation.y])
            pts = np.column_stack((t.translation.x + r[ok] * np.cos(a[ok]), t.translation.y + r[ok] * np.sin(a[ok])))
            x, yy, th = self.odo.update(pts, heading_at(self.yaw, now - 0.037), us, dt, self._now() - 0.037)       # a scan arrives when its turn is complete
            if self.keep:
                state.save('place', xy=self.odo.xy.tolist(), yaw=th, us=us, marks=[] if self.odo.marks is None else self.odo.marks.tolist())
            if self.odo.fault:
                self.get_logger().error('the lidar keeps contradicting the gyro: no position for 3 s, the rover stands', throttle_duration_sec=2.0)
                return
            if self.odo.lost_s > self.odo.max_lost_s:
                self.get_logger().warn('no scan fits what was seen before: position unknown', throttle_duration_sec=2.0)
                return
            o = Odometry()
            o.header.stamp = Time(nanoseconds=Time.from_msg(m.header.stamp).nanoseconds + 37_000_000).to_msg()      # like the heading: the middle of the scan
            o.header.frame_id, o.child_frame_id = 'odom_gyro', 'base_link'
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(yy)
            o.pose.covariance[0] = 0.0 if self.odo.seen() else float(self.odo.lost_s)          # 0 = measured, else guessed from the power for so many seconds
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            self.pub.publish(o)

    rclpy.init()
    node = GyroOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
