"""Confined-space escape (plan docs/PLAN_confined_planner_2026-12-19.md, research agy_confined_planner_2026-12-19.md).
Pure numpy, no ROS; used by forward_avoid only when the rover is trapped (open-space driving is unchanged).

LocalGrid: a 4 x 4 m occupancy grid (5 cm) in a local 'escape' frame. Scans are placed with the rover's local pose
(yaw from the STM32 gyro, travel from the STM32's actual pulses), so obstacles that are out of the current scan
(beside / behind the body) stay known for a few seconds. Missing returns (sun) are unknown, never free.
search(): A* over the moves the STM32 executes well (pivot by angle, forward / reverse by distance, reverse arcs),
every pose and swept turn checked against the rover's real outline, up to max_depth moves; costs penalise turning,
reversing and changing turn direction. Goal: a pose with a clear path ahead that is not where it got stuck.
HeadingTabu: world headings (gyro, 15 deg bins) where it was blocked, remembered for a while.
"""
import copy
import functools
import heapq
import math

import numpy as np

# rover outline in base_link (m): bucket at the back
BACK_X, FRONT_X, HALF_W = -0.54, 0.31, 0.24     # measured outline (4-face wall test 2026-12-19)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class LocalGrid:
    pivot_x = 0.0                       # turning centre ahead of base_link, m

    def __init__(self, size_m=4.0, res=0.05, half_life_s=5.0, hit=0.45, miss=0.15):
        self.res, self.n = res, int(round(size_m / res))
        self.occ = np.zeros((self.n, self.n), np.float32)
        self.ox = self.oy = -size_m / 2          # world position of cell (0, 0) corner, recentred as the rover moves
        self.half_life, self.hit, self.miss = half_life_s, hit, miss
        self.t = None

    def cell(self, x, y):
        return np.floor((np.asarray(x) - self.ox) / self.res).astype(int), np.floor((np.asarray(y) - self.oy) / self.res).astype(int)

    def recentre(self, x, y):
        """Keep the rover within 1 m of the grid centre by shifting whole cells."""
        cx, cy = self.ox + self.n * self.res / 2, self.oy + self.n * self.res / 2
        sx, sy = int(round((x - cx) / self.res)), int(round((y - cy) / self.res))
        if abs(sx) * self.res < 1.0 and abs(sy) * self.res < 1.0:
            return
        new = np.zeros_like(self.occ)
        src = self.occ[max(sx, 0):self.n + min(sx, 0), max(sy, 0):self.n + min(sy, 0)]
        new[max(-sx, 0):max(-sx, 0) + src.shape[0], max(-sy, 0):max(-sy, 0) + src.shape[1]] = src
        self.occ, self.ox, self.oy = new, self.ox + sx * self.res, self.oy + sy * self.res

    def update(self, t, pose, pts_base, lidar_xy=(0.0, 0.04)):
        """pose = (x, y, yaw) of base_link in the local frame; pts_base = valid returns (N, 2) in base_link."""
        x, y, th = pose
        self.recentre(x, y)
        if self.t is not None:
            self.occ *= 0.5 ** (max(t - self.t, 0.0) / self.half_life)
        self.t = t
        if len(pts_base) == 0:
            return
        c, s = math.cos(th), math.sin(th)
        wx = x + c * pts_base[:, 0] - s * pts_base[:, 1]
        wy = y + s * pts_base[:, 0] + c * pts_base[:, 1]
        lx, ly = x + c * lidar_xy[0] - s * lidar_xy[1], y + s * lidar_xy[0] + c * lidar_xy[1]
        # free space only along rays that came back (never on missing returns)
        k = np.linspace(0.0, 0.95, 12)[None, :]
        fx, fy = lx + (wx[:, None] - lx) * k, ly + (wy[:, None] - ly) * k
        ix, iy = self.cell(fx.ravel(), fy.ravel())
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        np.subtract.at(self.occ, (ix[ok], iy[ok]), self.miss)
        ix, iy = self.cell(wx, wy)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        np.add.at(self.occ, (ix[ok], iy[ok]), self.hit + self.miss)   # a hit also undoes this ray's own free mark
        np.clip(self.occ, 0.0, 1.0, out=self.occ)

    def mark(self, pose, pts_base):
        """Set cells occupied (camera hazards). After update(): the lidar looks over them, so its rays would clear them."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        ix, iy = self.cell(pose[0] + c * pts_base[:, 0] - s * pts_base[:, 1], pose[1] + s * pts_base[:, 0] + c * pts_base[:, 1])
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        self.occ[ix[ok], iy[ok]] = 1.0

    def occupied(self, threshold=0.4):
        return self.occ >= threshold


class Footprint:
    """Cells covered by the outline (+ margin) for 72 headings (5 deg) x 4 sub-cell positions of base_link, so a pose
    check is one array lookup, exact to a quarter cell. A cell counts if it overlaps the outline."""

    def __init__(self, res, margin, n_head=72):
        self.res, self.n_head = res, n_head
        half = res / 2
        x0, x1, h = BACK_X - margin - half, FRONT_X + margin + half, HALF_W + margin + half
        r = int(math.ceil(1.0 / res))
        i, j = np.meshgrid(np.arange(-r, r + 1), np.arange(-r, r + 1), indexing='ij')
        self.masks = []
        for k in range(n_head):
            a = 2 * math.pi * k / n_head
            c, s = math.cos(a), math.sin(a)
            per_q = []
            for fx in (0.25, 0.75):                      # where base_link sits inside its cell
                row = []
                for fy in (0.25, 0.75):
                    cx, cy = (i + 0.5 - fx) * res, (j + 0.5 - fy) * res   # cell centres relative to base_link
                    bx, by = c * cx + s * cy, -s * cx + c * cy
                    inside = (bx >= x0) & (bx <= x1) & (np.abs(by) <= h)
                    row.append(np.column_stack((i[inside], j[inside])))
                per_q.append(row)
            self.masks.append(per_q)

    def hits(self, occ, x, y, yaw, ox, oy):
        k = int(round(wrap(yaw) / (2 * math.pi) * self.n_head)) % self.n_head
        gx, gy = (x - ox) / self.res, (y - oy) / self.res
        kx, ky = int(math.floor(gx)), int(math.floor(gy))
        off = self.masks[k][int(gx - kx >= 0.5)][int(gy - ky >= 0.5)]
        ix, iy = kx + off[:, 0], ky + off[:, 1]
        n = occ.shape[0]
        ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
        return bool(occ[ix[ok], iy[ok]].any())


@functools.lru_cache(maxsize=8)
def footprint(res, margin):
    return Footprint(res, round(margin, 4))


def corridor_clear(occ, ox, oy, res, x, y, yaw, length, half_w, behind=False):
    """No occupied cell in the strip ahead of the bumper (or behind the bucket) of length m, half width half_w."""
    xs = np.arange(FRONT_X, FRONT_X + length + 1e-9, res / 2) if not behind else \
        np.arange(BACK_X - length, BACK_X + 1e-9, res / 2)
    ys = np.arange(-half_w, half_w + 1e-9, res / 2)
    bx, by = np.meshgrid(xs, ys, indexing='ij')
    c, s = math.cos(yaw), math.sin(yaw)
    wx, wy = x + c * bx - s * by, y + s * bx + c * by
    ix, iy = np.floor((wx - ox) / res).astype(int), np.floor((wy - oy) / res).astype(int)
    n = occ.shape[0]
    ok = (ix >= 0) & (ix < n) & (iy >= 0) & (iy < n)
    return not occ[ix[ok], iy[ok]].any()


class HeadingTabu:
    def __init__(self, bins=24, hold_s=15.0, clear_dist=0.8):
        self.bins, self.hold, self.clear_dist = bins, hold_s, clear_dist
        self.until = np.zeros(bins)
        self.where = None

    def _bin(self, yaw):
        return int(round(wrap(yaw) / (2 * math.pi) * self.bins)) % self.bins

    def mark(self, now, yaw, pos):
        b = self._bin(yaw)
        for d in (-1, 0, 1):
            self.until[(b + d) % self.bins] = now + self.hold
        self.where = pos

    def update(self, now, pos):
        if self.where is not None and math.hypot(pos[0] - self.where[0], pos[1] - self.where[1]) > self.clear_dist:
            self.until[:] = 0.0                              # moved well away: forget
            self.where = None

    def blocked(self, now, yaw):
        return self.until[self._bin(yaw)] > now


# moves: ('P', angle) pivot | ('F', dist) forward | ('R', dist, dtheta) reverse (arc ends dtheta turned)
# 10 cm nudges: in a tight pocket the bucket often cannot swing until the rover has moved a little (sim seed 2 #13)
PRIMITIVES = ([('P', math.radians(a)) for a in (15, -15, 30, -30, 45, -45, 60, -60, 90, -90)]
              + [('F', 0.1), ('F', 0.25), ('F', 0.5), ('R', 0.1, 0.0)]
              + [('R', d, math.radians(t)) for d in (0.25, 0.4) for t in (0, 20, -20)])


def apply_move(pose, m, n_sub, cx=0.0):
    """Poses along a move (sub-samples), last one = end pose. The rover turns round the point (cx, 0) of its own frame, in curves too."""
    x, y, th = pose
    if m[0] == 'P':
        return [(x + cx * (math.cos(th) - math.cos(a)), y + cx * (math.sin(th) - math.sin(a)), a)
                for a in (th + m[1] * k / n_sub for k in range(1, n_sub + 1))]
    if m[0] == 'F':
        return [(x + math.cos(th) * m[1] * k / n_sub, y + math.sin(th) * m[1] * k / n_sub, th) for k in range(1, n_sub + 1)]
    d, dt = m[1], m[2]
    out = []
    for k in range(1, n_sub + 1):
        f = k / n_sub
        if abs(dt) < 1e-6:
            out.append((x - math.cos(th) * d * f, y - math.sin(th) * d * f, th))
        else:                                                # reverse along an arc of length d, heading change dt
            r = d / dt
            a = dt * f
            out.append((x - r * (math.sin(th + a) - math.sin(th)) + cx * (math.cos(th) - math.cos(th + a)),
                        y + r * (math.cos(th + a) - math.cos(th)) + cx * (math.sin(th) - math.sin(th + a)), th + a))
    return out


def move_ok(grid, pose, m, margin, cm_room=0.08):
    """Is move m from pose still collision-free on the (updated) grid? Same checks as search."""
    occ, fp = grid.occupied(), footprint(grid.res, margin)
    n = max(1, int(abs(m[1]) / math.radians(5))) if m[0] == 'P' else max(2, int(m[1] / 0.05))
    path = apply_move(pose, m, n, grid.pivot_x)
    if any(fp.hits(occ, q[0], q[1], q[2], grid.ox, grid.oy) for q in path):
        return False
    q = path[-1]
    return m[0] == 'P' or corridor_clear(occ, grid.ox, grid.oy, grid.res, q[0], q[1], q[2], cm_room, HALF_W + 0.02,
                                         behind=(m[0] == 'R'))


def search(grid, pose, last_dir, tabu, now, margin=0.03, max_depth=5, max_expansions=1500, exit_len=0.9,
           exit_half=None, min_turn=math.radians(35), min_move=0.25, allow_long_reverse=False, cm_room=0.08):
    """Best move sequence out of a tight spot, or None. last_dir: last turn direction (+1 / -1 / 0).
    cm_room: free room needed past the end of a drive / reverse: the collision monitor (approach mode) slows the rover
    near obstacles; escape moves end by distance, so it only takes longer, but it must not be held right at the end."""
    occ = grid.occupied()
    if exit_half is None:
        exit_half = HALF_W + margin                            # the exit strip shrinks with the margin being tried
    fp = footprint(grid.res, margin)
    fp_wide = footprint(grid.res, margin + 0.05)               # soft: prefer poses with more room
    ox, oy, res = grid.ox, grid.oy, grid.res
    x0, y0, th0 = pose
    prims = PRIMITIVES + ([('R', 0.6, 0.0)] if allow_long_reverse else [])
    start = (x0, y0, th0)
    key = lambda p: (int(round(p[0] / 0.05)), int(round(p[1] / 0.05)), int(round(wrap(p[2]) / math.radians(15))) % 24)
    best = {key(start): 0.0}
    tie = 0
    heap = [(0.0, tie, start, [], last_dir)]
    expansions = 0
    while heap and expansions < max_expansions:
        cost, _, p, moves, ldir = heapq.heappop(heap)
        expansions += 1
        if moves:
            moved = math.hypot(p[0] - x0, p[1] - y0) >= min_move or abs(wrap(p[2] - th0)) >= min_turn
            if moved and not tabu.blocked(now, p[2]) and corridor_clear(occ, ox, oy, res, p[0], p[1], p[2], exit_len, exit_half):
                return moves
        if len(moves) >= max_depth:
            continue
        for m in prims:
            if m[0] == 'P':
                n_sub = max(1, int(abs(m[1]) / math.radians(5)))
            else:
                n_sub = max(2, int(m[1] / 0.05))
            path = apply_move(p, m, n_sub, grid.pivot_x)
            if any(fp.hits(occ, q[0], q[1], q[2], ox, oy) for q in path):
                continue
            q = path[-1]
            if m[0] != 'P' and not corridor_clear(occ, ox, oy, res, q[0], q[1], q[2], cm_room, HALF_W + 0.02,
                                                  behind=(m[0] == 'R')):
                continue                                       # the collision monitor would slow it short of q
            ndir = ldir
            c = 0.2
            if m[0] == 'P':
                c += 0.5 * abs(m[1])
                d = 1 if m[1] > 0 else -1
                if ldir and d != ldir:
                    c += 1.2                                   # changing turn direction is what made it ping-pong
                ndir = d
            elif m[0] == 'R':
                c += 0.8 + 0.5 * abs(m[2])
            if fp_wide.hits(occ, q[0], q[1], q[2], ox, oy):
                c += 2.0                                       # tight pose: allowed, but less attractive
            nc = cost + c
            k = key(q)
            if nc < best.get(k, 1e9):
                best[k] = nc
                tie += 1
                heapq.heappush(heap, (nc, tie, q, moves + [m], ndir))
    return None


def plan_escape(grid, pose, last_dir, tabu, now, attempts=0, max_expansions=1500, clear=0.0, touching=True):
    """search() with escalation (never stuck forever): margin 3 cm, then 1.5 cm, then 0 cm with a longer reverse
    allowed. A margin whose start pose already touches something is skipped (when trapped the rover is often closer
    than the margin). clear: more than that tried first (sand arena). touching: plans from a pose that touches something too.
    Returns (moves, margin) or (None, None)."""
    margins = ([clear] if clear > 0.03 else []) + [0.03, 0.015, 0.0]
    for m in margins[min(attempts, len(margins) - 1):]:
        fp = footprint(grid.res, m)
        if fp.hits(grid.occupied(), pose[0], pose[1], pose[2], grid.ox, grid.oy):
            continue
        moves = search(grid, pose, last_dir, tabu, now, margin=m, max_expansions=max_expansions,
                       allow_long_reverse=(m == 0.0 or attempts >= 2))
        if moves:
            return moves, m
    # last resort: the start pose itself touches (5 cm cells are rounded outward, so a wall 1-2 cm off the side
    # overlaps the outline): nothing can be inside the body, so drop those cells and plan with no margin
    if touching and footprint(grid.res, 0.0).hits(grid.occupied(), pose[0], pose[1], pose[2], grid.ox, grid.oy):
        g = _without_body(grid, pose)
        moves = search(g, pose, last_dir, tabu, now, margin=0.0, max_expansions=max_expansions,
                       allow_long_reverse=True)
        if moves:
            return moves, 0.0
    return None, None


class EscapeController:
    """Part 1 (no ping-pong) + Part 2 (escape planner) decisions, pure; forward_avoid and the simulator execute them.

    Reactive turns are allowed only while they keep one direction and a gap exists; otherwise escape mode:
    plan a move sequence on the local grid, hand out one move at a time, re-plan after each, exit when the path ahead
    is clear and the heading was not a stuck one.
    Actions: ('turn', angle_rad) | ('drive', dist_m) | ('reverse', dist_m, dtheta_rad) | ('wait',) | ('exit',)
    """

    def __init__(self, flip_window_s=8.0, max_flips=1, rot_limit=math.radians(150), min_progress=0.3, exit_len=0.9):
        self.tabu = HeadingTabu()
        self.active = False
        self.attempts = 0
        self.moves = []
        self.last_dir = 0
        self.turns = []                     # (t, signed angle) of reactive turns since it last drove on
        self.flip_window, self.max_flips, self.rot_limit = flip_window_s, max_flips, rot_limit
        self.min_progress, self.exit_len = min_progress, exit_len
        self.since_pos = None
        self.entered = 0.0
        self.waits = 0
        self.fb_turned, self.fb_pose, self.fb_dir, self.fb_last, self.fb_count = 0.0, None, 0, None, 0
        self.cooldown_until = 0.0
        self.retry = False                  # escape_retry (sand arena): driven on = a new place, giving up elsewhere no longer counts
        self.hold = None
        self.margin = 0.0
        self.led = False                    # on the route planner's moves (lead)
        self.clear = 0.0                    # clearance the plans try first (body_margin of the sand arena)
        self.tight = math.radians(70)       # it can swing less than this to both sides together: a tight spot, gap or not (escape_tight_deg)

    # ---- Part 1 ----
    def drove_on(self, pos, need=0.5):
        """Forward driving: once it has really got somewhere (need m from where the turning started), forget the turn
        history. Driving a few cm and stopping again is still the same tight spot."""
        if self.since_pos is None or math.hypot(pos[0] - self.since_pos[0], pos[1] - self.since_pos[1]) >= need:
            self.turns, self.since_pos, self.last_dir = [], pos, 0
            if self.retry:
                self.cooldown_until, self.attempts = 0.0, 0

    def check_turn(self, now, pos, direction, gap_exists, window):
        """A reactive turn is about to be made. True = go to escape mode instead."""
        if self.since_pos is None:
            self.since_pos = pos
        if now < self.cooldown_until:
            return False
        if not gap_exists:
            return True                                   # turning to the end of a sweep is what oscillates
        if self.last_dir and direction != self.last_dir:
            return True                                   # committed sweep: never flip just like that
        if window < self.tight:
            return True
        recent = [a for t, a in self.turns if now - t < self.flip_window]
        flips = sum(1 for a, b in zip(recent, recent[1:]) if a * b < 0)
        moved = math.hypot(pos[0] - self.since_pos[0], pos[1] - self.since_pos[1])
        if flips > self.max_flips or (sum(abs(a) for _, a in self.turns) > self.rot_limit and moved < self.min_progress):
            return True
        return False

    def held(self, now, pos, hold_s=2.0, min_move=0.05):
        """Driving forward was asked for. True = it has not moved min_move in hold_s (the collision monitor is holding
        it: something just outside the planner's strip but inside the monitor's outline) -> escape mode."""
        if self.hold is None or math.hypot(pos[0] - self.hold[1][0], pos[1] - self.hold[1][1]) >= min_move:
            self.hold = (now, pos)
            return False
        if now - self.hold[0] > hold_s and now >= self.cooldown_until:
            self.hold = None
            return True
        return False

    def not_driving(self):
        self.hold = None

    def turned(self, now, angle):
        self.turns.append((now, angle))
        self.last_dir = 1 if angle > 0 else -1

    # ---- Part 2 ----
    def enter(self, now, yaw, pos):
        self.active, self.moves, self.entered, self.led = True, [], now, False
        self.fb_turned, self.fb_pose, self.fb_dir, self.fb_last, self.fb_count = 0.0, None, 0, None, 0
        self.tabu.mark(now, yaw, pos)

    def lead(self, now, yaw, pos, moves):
        """Escape mode with the route planner's moves: exactly these, unless one no longer fits when its turn comes."""
        self.enter(now, yaw, pos)
        self.moves, self.led, self.margin = moves, True, 0.0

    def next_action(self, now, grid, pose):
        """Called when idle in escape mode (on entry and after each finished move)."""
        self.tabu.update(now, pose[:2])
        # same strip as the normal planner's (half width 0.24 m), and longer than its 0.75 m stop zone
        if self.led and now > self.entered and not self.moves or not (self.led and self.moves) and now > self.entered \
                and corridor_clear(grid.occupied(), grid.ox, grid.oy, grid.res, pose[0], pose[1], pose[2], self.exit_len, HALF_W) \
                and not self.tabu.blocked(now, pose[2]):
            self.active, self.attempts, self.moves = False, 0, []
            self.turns, self.since_pos, self.last_dir = [], tuple(pose[:2]), 0
            return ('exit',)
        if self.moves and move_ok(grid, pose, self.moves[0], self.margin):
            moves = self.moves                            # stick to the plan while its next move still fits
        else:
            self.led = False
            # sand arena, right beside a rock: straight back first (fallback_move), it planned a 60 deg turn there
            moves, self.margin = plan_escape(grid, pose, self.last_dir, self.tabu, now, self.attempts, clear=self.clear, touching=not self.retry)
        if moves:
            m, self.moves = moves[0], moves[1:]           # re-planning every move made it shuffle 10 cm back and forth
        else:
            self.moves = []
            self.attempts += 1
            skip = set()
            if self.fb_pose is not None and math.hypot(pose[0] - self.fb_pose[0], pose[1] - self.fb_pose[1]) < 0.03:
                skip.update('RF')                         # the last fallback move did not happen (monitor held it)
            if self.fb_turned >= 2 * math.pi:
                skip.add('P')                             # never spin round on the spot looking for a way out
            if self.fb_last in ('F', 'R'):
                skip.add('R' if self.fb_last == 'F' else 'F')   # never undo the last fallback move
            if self.fb_count >= 6:
                skip.update('PRF')                        # fallback is not finding anything: give it back
            if self.fb_dir == 0:
                self.fb_dir = self.last_dir or 1          # fallback turns keep one direction for the whole escape
            m = fallback_move(grid, pose, self.fb_dir, skip) or self.retry and fallback_move(grid, pose, self.fb_dir, skip, -0.05) or None
            self.fb_pose = tuple(pose[:2]) if m is not None and m[0] in 'RF' else None
            self.fb_last = m[0] if m is not None else self.fb_last
            self.fb_count += m is not None
            if m is not None and m[0] == 'P':
                self.fb_turned += abs(m[1])
            if m is None:
                self.waits += 1
                if self.waits > 20:                       # ~1.5 s of scans and still nothing fits: give it back
                    self.active, self.waits, self.fb_turned = False, 0, 0.0
                    self.cooldown_until = now + 10.0      # to the normal planner for a while, not straight back
                    if self.retry:
                        self.since_pos = tuple(pose[:2])
                    return ('exit',)
                return ('wait',)
        self.waits = 0
        if m[0] == 'P':
            self.last_dir = 1 if m[1] > 0 else -1
            return ('turn', m[1])
        if m[0] == 'F':
            return ('drive', m[1])
        return ('reverse', m[1], m[2])


def _without_body(grid, pose):
    """Copy of the grid with the cells under the rover's outline (no margin) emptied."""
    fp = footprint(grid.res, 0.0)
    g = copy.copy(grid)
    g.occ = grid.occ.copy()
    k = int(round(wrap(pose[2]) / (2 * math.pi) * fp.n_head)) % fp.n_head
    gx, gy = (pose[0] - g.ox) / g.res, (pose[1] - g.oy) / g.res
    kx, ky = int(math.floor(gx)), int(math.floor(gy))
    off = fp.masks[k][int(gx - kx >= 0.5)][int(gy - ky >= 0.5)]
    ix, iy = kx + off[:, 0], ky + off[:, 1]
    ok = (ix >= 0) & (ix < g.n) & (iy >= 0) & (iy < g.n)
    g.occ[ix[ok], iy[ok]] = 0.0
    return g


def fallback_move(grid, pose, last_dir, skip=(), margin=0.0):
    """No sequence found: the first single move that still fits the outline (no margin): a short reverse first, then
    small turns (the committed way first), leaving out move kinds in skip. None = nothing fits: wait for more scans.
    The collision monitor still guards reverses.
    margin -0.05: cells are rounded outward, so a rock 1-2 cm beside the rover lay in the way of every move, straight back too, and it stood there to
    the end of the run (2 of 72 simulated routes in the sand arena)."""
    g = _without_body(grid, pose)
    occ, fp = g.occupied(), footprint(g.res, margin)
    d = last_dir or 1
    for m in [('R', 0.25, 0.0), ('R', 0.25, math.radians(20)), ('R', 0.25, -math.radians(20)), ('R', 0.1, 0.0),
              ('F', 0.1), ('P', d * math.radians(15)), ('P', d * math.radians(30))]:   # one turn direction only
        n = max(1, int(abs(m[1]) / math.radians(5))) if m[0] == 'P' else 5
        if m[0] in skip:
            continue
        if not any(fp.hits(occ, q[0], q[1], q[2], g.ox, g.oy) for q in apply_move(pose, m, n, g.pivot_x)):
            return m
    return None
