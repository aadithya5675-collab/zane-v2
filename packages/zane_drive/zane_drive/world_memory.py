"""Remembered obstacles in the odometry frame (operator 2026-12-20). Pure numpy, no ROS; used by forward_avoid when
world_memory is on.

Why: run 02:12 hit a ~25 cm-high object that the lidar saw steadily from 1.7 m while parked, then lost for the last
1.5 m (the scan plane passed over it as the rover came closer). Remembering it in place (by yalio's pose) keeps it in
the avoidance points after it drops out of the scan.

Robust to people moving about (operator: "robust to little human movements"):
- only static things are remembered: a 5 cm cell must be hit for confirm_hits scans over at least confirm_s, with no
  gap over gap_s (a walking person's legs keep moving to new cells, so they never confirm)
- a remembered cell is forgotten when the lidar now sees clearly past it (see_through m beyond) from at least as far
  as the nearest range it was ever seen at: someone walked away. A low object being approached is seen past only from
  closer than before, so it stays (the case above)
- everything is forgotten keep_s after it was last seen, and nothing is ever put inside the rover's own outline.
- anything seen within close_m of the body counts at once (run 02:35: the low object showed up only at the bumper,
  for 3 scans, so it was never kept and the goal turn aimed straight back at it). Such a touched cell is not
  cleared by seeing past it (backing off sees past a low object), only by keep_s.
- sand arena, moved_m: standing on a slope the scan plane touches the sand ahead, a line that stays as still as a wall. But it moves along with
  the rover: further than 1 m off only what was seen from places moved_m apart is kept once it is out of sight."""
import math

import numpy as np


class WorldMemory:
    def __init__(self, cell=0.05, max_range=2.5, confirm_s=0.5, confirm_hits=6, gap_s=0.3, keep_s=10.0,
                 see_through=0.3, beam_deg=1.5, close_m=0.15, moved_m=0.0):
        self.cell, self.max_range, self.confirm_s, self.confirm_hits = cell, max_range, confirm_s, confirm_hits
        self.gap_s, self.keep_s, self.see_through, self.beam = gap_s, keep_s, see_through, math.radians(beam_deg)
        self.close_m, self.moved_m = close_m, moved_m
        self.cells = {}               # (i, j) -> [first_seen, last_seen, hits, nearest range seen, touched, seen only from there yet or None]
        self.bumps = {}               # (i, j) -> remembered until

    def confirmed(self, e):
        return e[2] >= self.confirm_hits and e[1] - e[0] >= self.confirm_s

    def bump(self, t, pose, pts, keep_s):
        """The rover pushed against pts (rover frame) and did not move, whatever the lidar sees there: obstacles for keep_s."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for x, y in pts:
            k = math.floor((pose[0] + c * x - s * y) / self.cell), math.floor((pose[1] + s * x + c * y) / self.cell)
            self.cells[k] = [t - self.confirm_s, t + keep_s - self.keep_s, self.confirm_hits, 0.0, True, None]
            self.bumps[k] = t + keep_s

    def unbump(self):
        for k in self.bumps:
            self.cells.pop(k, None)
        self.bumps = {}

    def bumped(self, t, pose):
        """The bumps still remembered, rover frame (N, 2)."""
        self.bumps = {k: end for k, end in self.bumps.items() if end > t}
        d = (np.array(list(self.bumps), float).reshape(-1, 2) + 0.5) * self.cell - pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return d @ np.array([[c, -s], [s, c]])

    def known(self, pose, body):
        """Everything it holds for real, rover frame (N, 2), but nothing under the rover and nothing seen from one place only (as in update)."""
        d = (np.array([k for k, e in self.cells.items() if self.confirmed(e) and e[5] is None], float).reshape(-1, 2) + 0.5) * self.cell - pose[:2]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        p, (back_x, front_x, half_w, m) = d @ np.array([[c, -s], [s, c]]), body
        return p[(p[:, 0] <= back_x - m) | (p[:, 0] >= front_x + m) | (np.abs(p[:, 1]) >= half_w + m)]

    def update(self, t, pose, pts, body, real=True):
        """t s, pose (x, y, yaw) in the odometry frame, pts (N, 2) this scan in the rover frame, body (back_x, front_x,
        half_width, margin), real: which of them are echoes, not the fence. Returns remembered static obstacles that this scan does not show, rover frame (M, 2)."""
        pts = np.asarray(pts, float).reshape(-1, 2)
        x, y, th = pose
        c, s = math.cos(th), math.sin(th)
        rng = np.hypot(pts[:, 0], pts[:, 1])
        near = (rng <= self.max_range) & real
        wx = x + c * pts[near, 0] - s * pts[near, 1]
        wy = y + s * pts[near, 0] + c * pts[near, 1]
        back_x, front_x, half_w, m = body
        bx, by = pts[near, 0], pts[near, 1]
        close = np.hypot(np.maximum(np.maximum(back_x - bx, bx - front_x), 0.0),
                         np.maximum(np.abs(by) - half_w, 0.0)) < self.close_m
        seen = set()
        for k, r, cl in zip(zip(np.floor(wx / self.cell).astype(int).tolist(), np.floor(wy / self.cell).astype(int).tolist()),
                            rng[near].tolist(), close.tolist()):
            if k in seen:
                continue
            seen.add(k)
            e = self.cells.get(k)
            if cl and (e is None or not self.confirmed(e)):
                self.cells[k] = [t - self.confirm_s, t, self.confirm_hits, r, True, None]   # touching distance: real, keep
            elif e is None or (t - e[1] > self.gap_s and not self.confirmed(e)):
                self.cells[k] = [t, t, 1, r, False, (x, y) if self.moved_m > 0.0 else None]   # new, or back after a gap before it was static: start again
            else:
                e[1], e[2], e[3] = max(e[1], t), e[2] + 1, min(e[3], r)
                if e[5] is not None and (r < 1.0 or math.hypot(x - e[5][0], y - e[5][1]) >= self.moved_m):
                    e[5] = None
        ang = np.arctan2(pts[:, 1], pts[:, 0])
        out = []
        for k, e in list(self.cells.items()):
            if not self.confirmed(e) or e[5] is not None:
                if t - e[1] > self.gap_s:
                    del self.cells[k]
                continue
            if t - e[1] > self.keep_s:
                del self.cells[k]
                continue
            if k in seen:
                continue                              # in this scan already
            cx, cy = (k[0] + 0.5) * self.cell - x, (k[1] + 0.5) * self.cell - y
            rx, ry = c * cx + s * cy, -s * cx + c * cy
            r = math.hypot(rx, ry)
            if r > self.max_range + 1.0:
                continue
            if back_x - m < rx < front_x + m and abs(ry) < half_w + m:
                continue                              # under the rover: cannot be real
            if not e[4] and r >= e[3] - 1e-6:         # as far as (or further than) it was ever seen from; a touched
                                                      # cell is never cleared this way (backing off a low object)
                beam = np.abs((ang - math.atan2(ry, rx) + math.pi) % (2 * math.pi) - math.pi) < self.beam
                if beam.any() and rng[beam].min() >= r + self.see_through:
                    del self.cells[k]                 # seen clearly past it: it moved away
                    continue
            out.append((rx, ry))
        return np.array(out, float).reshape(-1, 2)
