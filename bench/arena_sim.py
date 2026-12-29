"""2D sand-arena simulation of the plain AUTO run and of routes (2026-12-23). Runs the real forward_avoid node (its _scan callback,
stepped by a simulated clock) and the real gyro_odom, so what is tuned here is what drives the rover. Run it under ROS (WSL):

  python3 bench/arena_sim.py [--runs 24] [--seed 1] [--route '5.5,0;5.5,-3;0.5,-3'] name:param=value,... ...   ('now:' = the yaml)
  file=arena in a variant = config/forward_avoid_arena.yaml on top of the yaml, as run.launch.py arena:=true does

From the arena bags of 2026-12-22 (15 runs, 186 s of driving forward):
  - power that did not move it in sand: 62 % of the time at 80-130 us, 8 % at 130-180 (without the 1.2 s against concrete blocks),
    1 % at 212 and more. The map of the power needed is set so that the simulation gives the same; when it moves,
    m/s = 0.0037 * (us - 104). Turns on the spot always worked (~1 deg)
  - the scan plane (0.27 m up) rocks with the rover: it passes over posts and rocks (9 vanish-and-return events in ~360 scans
    with something < 1.5 m ahead; none in the room) and hits the sand ahead (a false wall, 4 times in 246 s)
  - about half of the beams give nothing (open ground)
  - it turns round a point 12 cm behind base_link (room, 82 turns, three ways to measure it; 17 arena turns agree), and needs
    0.23 s (median) for the first 3 cm after standing
Guessed, not measured: obstacle sizes and heights (rocks and mounds are half ellipsoids: at the scan plane narrower than on the ground), the few very soft places, curves needing 20 us more.
Contacts are counted on the true outline, so an obstacle the lidar cannot see still counts ('low' = rocks and blocks under the scan
plane and craters, LOW of them: only the camera can prevent those). A crater stops nothing: it counts once a wheel is 3 cm past its rim (the
bucket hangs over it). What a wheel in a crater does to the drive after that is not simulated. The camera (use_camera=true) is a stand-in with the real
node's delay, view and map (hazard_map.HazardMap); how often it sees something comes from CAM_SEES.
"""
import argparse
import math
import os
import sys
import tempfile
from concurrent.futures import ProcessPoolExecutor
from types import SimpleNamespace as NS

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'packages', 'zane_drive'))
CONF = os.path.join(HERE, '..', 'packages', 'zane_drive', 'config')
YAML = os.path.join(CONF, 'forward_avoid.yaml')
DT, LZ, LY = 0.077, float(os.environ.get('LZ', 0.27)), 0.0            # LZ: height of the scan plane
MOUNT = math.radians(float(os.environ.get('MOUNT', 0)))              # deg the lidar is mounted nose down
ROCK = [float(v) for v in os.environ.get('ROCK', '0.1,0.2,0.30,0.45').split(',')]        # rocks: radius from, to, height from, to (rulebook: 0.15,0.2 and 'random heights')
SAND_K, SAND_DEAD = [float(v) for v in os.environ.get('LAW', '0.0037,104').split(',')]        # m/s = K * (us - DEAD) once it moves; hard floor: 0.0034,63
X0, X1, HW = [float(v) for v in os.environ.get('BODY', '-0.448,0.317,0.227').split(',')]          # rover outline: the design of 2026-12-28 (before: -0.55,0.31,0.24)
WHEELS = -0.32                                      # end of the rear tyres; behind them the bucket, above the ground
W, H = [float(v) for v in os.environ.get('SIZE', '10,7').split(',')]        # arena
MANY = [int(v) for v in os.environ.get('MANY', '5,2').split(',')]           # rocks, mounds
COLUMN, ANYWHERE = int(os.environ.get('COLUMN', 0)), int(os.environ.get('ANYWHERE', 0))        # column in the middle; start anywhere, facing anywhere
START = [float(v) for v in os.environ.get('START', f'1.2,{H / 2}').split(',')]           # where it starts, facing +x
ZONE = [float(v) for v in os.environ.get('ZONE', f'0.6,{W - 0.6}').split(',')]              # from where to where ahead things stand
# the rulebook's arena (28 December 2026): SIZE=9,5 START=1,4 ZONE=2.2,7.3 MANY=3,0 POSTS=0 ROCK=0.15,0.2,0.15,0.40 LOW=3 LOW_KIND=c; dig in the last 1.5 m, berm at 1,0.75
BEAMS = np.radians(np.arange(0, 360, 0.5))
FAR = np.arange(0.35, 8.0, 0.05)
WAVES = [float(v) for v in os.environ.get('WAVES', '0,0.5').split(',')]      # the sand is not flat: SD of its height, size of the waves, m; SD of the small relief (a third)
# BLOCK: deg to each side of the camera (27 cm ahead of the lidar, 5 cm to its right) in which the lidar sees nothing but the camera
FREE = np.abs(np.remainder(BEAMS - math.atan2(-LY, 0.269) + math.pi, 2 * math.pi) - math.pi) >= math.radians(float(os.environ.get('BLOCK', 0)))


def arena(rng):
    """Obstacles (x, y, radius, height) and soft places (x, y, radius, power needed in us); the start is kept free."""
    obs, soft = [], []
    if COLUMN:
        obs.append((W / 2, H / 2, 0.2, 2.0))
    kinds = [(0.05, 0.36)] * POSTS + [(None, None)] * MANY[0] + [(0.7, 0.6)] * MANY[1]          # posts, rocks, mounds
    for r, h in kinds:
        r, h = (rng.uniform(*ROCK[:2]), rng.uniform(*ROCK[2:])) if r is None else (r, h)
        for _ in range(200):
            x, y = rng.uniform(*ZONE), rng.uniform(0.6, H - 0.6)
            if math.hypot(x - START[0], y - START[1]) > 1.3 + r and all(math.hypot(x - a, y - b) > r + c + GAP for a, b, c, _ in obs):
                obs.append((x, y, r, h))
                if r > 0.5:
                    soft.append((x, y, r + 0.25, rng.uniform(160, 260)))
                break
    more = [(rng.uniform(0, W), rng.uniform(0, H), rng.uniform(0.2, 0.5), rng.uniform(190, 260)) for _ in range(3)]
    soft = soft + more if SOFT else [(0, 0, 0, 0)]
    for k in range(LOW):                              # by turns (LOW_KIND): r a block or rock under the scan plane, c a crater
        for _ in range(200):
            x, y = rng.uniform(*ZONE), rng.uniform(0.6, H - 0.6)
            if math.hypot(x - START[0], y - START[1]) > 1.4 and all(math.hypot(x - a, y - b) > c + GAP + 0.1 for a, b, c, _ in obs):
                obs.append((x, y, rng.uniform(0.06, 0.15), rng.uniform(0.08, 0.18)) if LOW_KIND[k % len(LOW_KIND)] == 'r' else (x, y, rng.uniform(0.15, 0.25), -0.1))
                break
    # power to break loose, a smooth map with 0.5 m cells
    return np.array(obs), np.array(soft), np.clip(rng.normal(*NEED, (int(H * 2) + 2, int(W * 2) + 2)), 70, 215)


def need_at(field, x, y):
    i, j = max(min(y * 2, H * 2), 0), max(min(x * 2, W * 2), 0)
    a, b, i, j = i % 1, j % 1, int(i), int(j)
    return (1 - a) * ((1 - b) * field[i, j] + b * field[i, j + 1]) + a * ((1 - b) * field[i + 1, j] + b * field[i + 1, j + 1])


def room(obs, x, y, th, back=X0):
    """m between the rover's outline and each obstacle, and the nearest wall (negative: inside)."""
    dx, dy = obs[:, 0] - x, obs[:, 1] - y
    c, s = math.cos(th), math.sin(th)
    bx, by = c * dx + s * dy, -s * dx + c * dy
    corners = np.array([(x + a * c - b * s, y + a * s + b * c) for a in (X0, X1) for b in (-HW, HW)])
    return np.hypot(np.maximum(np.maximum(back - bx, bx - X1), 0), np.maximum(np.abs(by) - HW, 0)) - obs[:, 2], min(corners.min(), (np.array([W, H]) - corners).min())


def touches(obs, x, y, th, old):
    """Does the move from the pose old to (x, y, th) run into something? Along or away from what it touches already is free: a turn that ended
    1 deg further, against a rock, held it there to the end of the run."""
    (gap, wall), (gap0, wall0) = room(obs, x, y, th), room(obs, *old)
    hit, wall = (gap < 0) & (gap < gap0 - 1e-3) & (obs[:, 3] > 0), wall < 0 and wall < wall0 - 1e-3
    return 'low' if (hit & (obs[:, 3] < LZ)).any() and not (hit & (obs[:, 3] >= LZ)).any() and not wall else bool(hit.any() or wall)


class Faults:
    """What the real rover may do to it (asked GPT-6.3 and agy, 2026-12-24): FAULT="stall=.4/10,jump=.2/60", each <size>[/<s it lasts>]/<s between them, on average>.
      stall  s the driver's program stands still (busy Pi, no scans); the wheels go on for 0.5 s, then the bridge stops them
      slow   it gets every n-th scan only (all the time)
      jump   m the position jumps (scans matched wrongly)                        bias   deg/s the gyro drifts; the STM32 holds that heading
      blind  deg without an echo (sun)          noise  share of beams with a wrong echo          sag    share of the speed that is missing (battery)
      mute   share of turns whose end is not reported     deaf   share of turn commands lost     laser, lens   deg it looks further left than it believes"""
    def __init__(self, rng):
        self.rng, self.set, self.until = rng, {k: [float(q) for q in v.split('/')] for k, v in (p.split('=') for p in os.environ.get('FAULT', '').split(',') if p)}, {}
        self.n, self.yaw, self.off, self.way, self.last = 0, 0.0, np.zeros(2), 0.0, 0.0

    def on(self, k, t):
        """Its size while it lasts, else 0; starts by chance."""
        v = self.set.get(k)
        if v is None or len(v) == 1:
            return v[0] if v else 0.0
        if t >= self.until.get(k, 0.0) and self.rng.random() < DT / v[-1]:
            self.until[k] = t + (v[1] if len(v) == 3 else v[0] if k == 'stall' else DT)
            self.way = self.rng.uniform(-math.pi, math.pi)
        return v[0] if t < self.until.get(k, 0.0) else 0.0

    def echoes(self, t, r):
        wide, share = self.on('blind', t), self.on('noise', t)
        r = np.where(np.abs(np.remainder(BEAMS - self.way + math.pi, 2 * math.pi) - math.pi) < math.radians(wide) / 2, np.inf, r) if wide else r
        return np.where(self.rng.random(len(r)) < share, self.rng.uniform(0.2, 6.0, len(r)), r) if share else r

    def asleep(self, t):
        self.n += 1
        if self.on('stall', t) > 0.0 or self.n % max(int(self.on('slow', t)), 1) > 0:
            return True
        self.last = t
        return False


def crossed(obs, x, y, th):
    """The craters a wheel is in."""
    return set(np.flatnonzero((obs[:, 3] < 0) & (room(obs, x, y, th, WHEELS)[0] < -0.03)))


def dunes(rng):
    """Height of the sand (m) in 5 cm cells, 1 m more than the arena on every side."""
    out = 0.0
    for sd, size in ((WAVES[0], WAVES[1]), (WAVES[2] if len(WAVES) > 2 else WAVES[0] / 3, 0.1)):               # undulation, tracks
        f = cv2.GaussianBlur(rng.normal(size=(int(20 * H) + 40, int(20 * W) + 40)), (0, 0), 20 * size)
        out = out + f * sd / f.std()
    return out


def height(sand, x, y):
    return sand[np.clip(((y + 1) * 20).astype(int), 0, len(sand) - 1), np.clip(((x + 1) * 20).astype(int), 0, sand.shape[1] - 1)]


def stand(sand, x, y, th):
    """How the rover stands on the sand: height, nose up and left side up (rad), from where its four wheels are."""
    c, s = math.cos(th), math.sin(th)
    fl, fr, bl, br = height(sand, np.array([x + a * c - b * s for a in (0.18, -0.38) for b in (0.2, -0.2)]), np.array([y + a * s + b * c for a in (0.18, -0.38) for b in (0.2, -0.2)]))
    return (fl + fr + bl + br) / 4, math.atan((fl + fr - bl - br) / 1.12), math.atan((fl + bl - fr - br) / 0.8)


def scan(obs, x, y, th, pitch, roll, rng, drop, sand=None):
    base = stand(sand, x, y, th)[0] if sand is not None else 0.0
    lx, ly = x - LY * math.sin(th), y + LY * math.cos(th)
    ux, uy = np.cos(BEAMS + th), np.sin(BEAMS + th)
    slope = math.tan(pitch - MOUNT) * np.cos(BEAMS) + math.tan(roll) * np.sin(BEAMS)          # scan plane: height = LZ + slope * distance
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.where(ux > 0, (W - lx) / ux, -lx / ux)
        ty = np.where(uy > 0, (H - ly) / uy, -ly / uy)
        best = np.minimum(np.where(tx > 0, tx, np.inf), np.where(ty > 0, ty, np.inf))
        best = np.where(LZ + slope * best > 1.0, np.inf, best)          # walls are 1 m high
        ground = np.where(slope < 0, -LZ / slope, np.inf)
    if sand is not None:                                                  # where each beam first dips under the surface
        over = LZ + slope[:, None] * FAR - (height(sand, lx + ux[:, None] * FAR, ly + uy[:, None] * FAR) - base)
        i = np.maximum((over < 0).argmax(1), 1)
        j = np.arange(len(BEAMS))
        ground = np.where((over < 0).any(1), FAR[i] - 0.05 * np.clip(over[j, i] / np.minimum(over[j, i] - over[j, i - 1], -1e-6), 0, 1), np.inf)
    ox, oy = obs[:, 0] - lx, obs[:, 1] - ly
    t = ox * ux[:, None] + oy * uy[:, None]
    d2 = ox ** 2 + oy ** 2 - t ** 2
    # posts are cylinders, everything wider is a dome: at the height of the scan plane it is narrower than on the ground
    z = np.clip((LZ + slope[:, None] * np.clip(t, 0, 8)) / np.maximum(obs[:, 3], 1e-3), 0, 1)
    r2 = obs[:, 2] ** 2 * np.where(obs[:, 2] < DOME, 1, 1 - z ** 2)
    hit = (t > 0) & (d2 < r2)
    d = np.where(hit, t - np.sqrt(np.maximum(r2 - d2, 0)), np.inf)
    d = np.where(LZ + slope[:, None] * np.where(hit, d, 0) > obs[:, 3], np.inf, d).min(axis=1)
    r = np.minimum(np.minimum(best, d), ground)
    if SUN:
        lit = np.where(tx < ty, -np.sign(ux) * math.cos(sun['at']), -np.sign(uy) * math.sin(sun['at']))                 # how squarely the sun stands on what the beam hits
        k = np.argmin(np.where(hit, np.abs(t - r[:, None]), np.inf), axis=1)
        own = np.column_stack((lx + np.minimum(r, 9.0) * ux, ly + np.minimum(r, 9.0) * uy)) - obs[k, :2]
        lit = np.where(d <= np.minimum(best, ground), own @ (math.cos(sun['at']), math.sin(sun['at'])) / np.maximum(np.hypot(*own.T), 1e-3), lit)
        reach = (SUN_REACH[1] - (SUN_REACH[1] - SUN_REACH[0]) * np.clip(lit * 3, 0, 1)) * np.where(best < d, 2, 1)
        drop = np.where(ground < np.minimum(best, d), 1.0, 1 - 0.7 * np.clip(2 * (1 - r / reach), 0, 1))
    r = r + rng.normal(0, 0.012, len(BEAMS))
    return np.where((r < 8.0) & (rng.random(len(BEAMS)) > drop) & FREE, r, np.inf)


class Mouse:
    """The way driven as cam_odom.py measures it on the sand (FUSE=1), arriving MOUSE_LATE s after the picture. What it is off by: 1 cm ahead and 2 mm to the side a step
    (drawn drives), 6 % that change within a metre (the relief of the sand, laid out as in dunes()), 3 % all the way (height of the lens); a fifth of the
    pictures give nothing, for 2 s now and then none does."""
    def __init__(self, rng):
        self.rng, self.next, self.wait, self.ref, self.lens, self.wave, self.none = rng, 100.0, [], None, rng.normal(1, MOUSE[0]), 0.0, 0.0

    def step(self, t, x, y, th, yaw):
        """-> what arrives now: (t0, t1, dx, dy) in the directions the gyro counts from"""
        if t >= self.next:
            self.next, now = t + 0.4, (t, x, y, th, yaw)
            if self.rng.random() < 0.4 / 40:
                self.none = t + 2.0
            if self.ref is None or t < self.none or self.rng.random() < MOUSE[3] or abs(th - self.ref[3]) > 0.3 or t - self.ref[0] > 2.5:
                self.ref = now
            else:
                t0, x0, y0, th0, yaw0 = self.ref
                a, w = (th + th0) / 2, (yaw + yaw0) / 2
                ahead, left = math.cos(a) * (x - x0) + math.sin(a) * (y - y0), -math.sin(a) * (x - x0) + math.cos(a) * (y - y0)
                go = math.hypot(ahead, left)
                wave = self.wave * math.exp(-go) + MOUSE[1] * math.sqrt(1 - math.exp(-2 * go)) * self.rng.normal()
                ahead, left = ahead * (self.lens + wave) + self.rng.normal(0, MOUSE[2]) * min(go / 0.05, 1), left * self.lens + self.rng.normal(0, 0.002)
                self.wait.append((t + MOUSE_LATE, (t0, t, math.cos(w) * ahead - math.sin(w) * left, math.sin(w) * ahead + math.cos(w) * left)))
                if go > 0.15 or abs(th - th0) > 0.14 or t - t0 > 1.5:
                    self.ref, self.wave = now, wave
        return [self.wait.pop(0)[1] for _ in range(sum(q[0] <= t for q in self.wait))]


class Camera:
    """camera_hazards.py seen from outside: a frame every CAM_DT s, its result CAM_LATE s later, craters and rocks voted onto the real HazardMap.
    What it misses it takes for bare ground, also the part of a thing that is still in the picture. One thing is harder than another (luck).
    It sees high rocks and heaps too, on the ground, where they are wider than at the scan plane; and natural hollows it takes for craters (GHOSTS)."""
    def __init__(self, rng, obs):
        from zane_drive import hazard_map
        self.H, self.map = hazard_map, hazard_map.HazardMap(bare=CAM_BARE, side=CAM_SIDE, sure=CAM_SURE)
        self.rng, self.next, self.wait, self.luck, self.met = rng, 100.0, [], np.exp(CAM_LUCK * rng.normal(size=200)), {}
        self.reads = rng.normal(size=200)                         # how deep each hollow reads
        self.part = np.random.default_rng(7).uniform(*CAM_PART, 200)                      # how much of each crater's width it ever finds
        self.ghosts = [(*rng.uniform((0, 0), (W, H)), np.interp(rng.random(), np.linspace(0, 1, len(GHOST_R)), GHOST_R), -0.05) for _ in range(rng.poisson(GHOSTS * W * H))]
        for a, b, r, h in obs:                                    # and some beside a stone
            if h > 0 and rng.random() < BESIDE:
                e = rng.uniform(0, 2 * math.pi)
                self.ghosts.append((a + (r + 0.08) * math.cos(e), b + (r + 0.08) * math.sin(e), 0.12, -0.05))
        x, y = np.meshgrid(np.arange(CAM_NEAR, 1.6, 0.04), np.arange(-1.2, 1.2, 0.04))
        self.view = np.column_stack((x.ravel(), y.ravel()))[np.abs(y.ravel()) < 0.75 * x.ravel()]          # ahead and left of the lens

    def step(self, t, obs, x, y, th, odo, _):
        if t >= self.next:
            self.next, found, bare = t + CAM_DT, [], np.ones(len(self.view), bool)
            for k, (a, b, r, h) in enumerate([*obs, *self.ghosts]):
                fx, fy = math.cos(th) * (a - x) + math.sin(th) * (b - y) - CAM_LENS, -math.sin(th) * (a - x) + math.cos(th) * (b - y)
                near = math.hypot(fx, fy) - r                     # its near rim; that may lie below the picture
                if near > 1.5 or (np.hypot(self.view[:, 0] - fx, self.view[:, 1] - fy) < r).sum() < 6:
                    continue
                if near < 1.1:
                    self.met[k] = self.met.get(k, 0) + 1
                if self.rng.random() > np.interp(near, *CAM_SEES['crater' if h < 0 else 'rock' if h < 0.2 else 'boulder' if r < 0.5 else 'heap']) ** self.luck[k]:
                    continue
                q = self.view - (fx + self.rng.normal(0.02, 0.07), fy + self.rng.normal(0, 0.04))
                on = np.hypot(*q.T) < (max(r * np.interp(near, (0.4, 0.6, 1.0, 1.45), (0.95, 0.87, 0.77, 0.5)) * self.rng.uniform(0.85, 1.15) * (self.part[k] if h < 0 else 1), 0.08) if r < 0.3 else r + self.rng.normal(0, 0.05))
                if r >= 0.3:                                      # of a heap its front (hazard_map.whole)
                    on &= self.view[:, 0] < max(near, CAM_NEAR) + 0.55
                if on.any():                                      # ROCK_FULL=0: of a rock only the foot in front
                    p = self.view[on]
                    deep = -0.043 - 0.010 * self.reads[k] - 0.008 * self.rng.normal() if k < len(obs) else -0.031 - 0.004 * self.reads[k] - 0.004 * self.rng.normal()
                    found.append((self.H.CRATER, p, deep) if h < 0 else (self.H.ROCK, p if ROCK_FULL else p[p[:, 0] < p[:, 0].min() + 0.06], h))
                    bare &= ~on
            self.wait.append((t, odo, [(kind, p + (CAM_LENS, 0.0), h) for kind, p, h in found], self.view[bare] + (CAM_LENS, 0.0)))
        while self.wait and t - self.wait[0][0] > CAM_LATE:
            self.map.add(*self.wait.pop(0))
        self.craters = self.map.points(self.H.CRATER, t, CAM_KEEP, odo)
        return np.vstack((self.craters, self.map.points(self.H.ROCK, t, ROCK_KEEP, odo))).ravel().tolist()

    def check(self, obs, x0, y0):
        """The finished map against the arena: craters met (3 frames nearer than 1.1 m), found, cm off, width error, craters that are none."""
        got = [q for q in self.map.things() if q['kind'] == 'crater']
        met = [obs[k] for k, n in self.met.items() if n >= 3 and k < len(obs) and obs[k][3] < 0]
        off, wide, true = [], [], set()
        for a, b, r, _ in met:
            d = [math.hypot(q['x'] + x0 - a, q['y'] + y0 - b) for q in got]
            if d and min(d) < r + 0.25:
                off.append(min(d)), wide.append(got[int(np.argmin(d))]['width'] - 2 * r)
        for i, q in enumerate(got):
            if any(h < 0 and math.hypot(q['x'] + x0 - a, q['y'] + y0 - b) < r + 0.4 for a, b, r, h in obs):
                true.add(i)
        return len(met), off, wide, len(got) - len(true)


def run(args):
    params, seed, secs, route = args
    try:
        import rclpy
    except ImportError:                                           # Windows
        import no_ros
        no_ros.install()
        import rclpy
    from builtin_interfaces.msg import Time
    from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray
    from zane_drive import forward_avoid as fa
    from zane_drive.forward_avoid import US_PER_MPS, ForwardAvoid
    from zane_drive.gyro_odom import GyroOdom
    from zane_drive.level_scan import is_sand
    fa.save_speed = lambda *_: None                               # runs must not share a last speed
    os.environ['ROS_LOG_DIR'] = tempfile.gettempdir()
    params = dict(params, **({'route': "'" + route + "'"} if route else {}))
    over = ['--params-file', os.path.join(CONF, f"forward_avoid_{params.pop('file')}.yaml")] if 'file' in params else []
    extra = [a for k, v in params.items() for a in ('-p', f'{k}:={v}')]
    rclpy.init(args=['--ros-args', '--log-level', 'fatal', '--params-file', YAML] + over + ['-p', 'speed_file:=/nonexistent', '-p', 'start_us:=230.0'] + extra)
    n = ForwardAvoid()
    try:
        rng = np.random.default_rng(seed)
        obs, soft, field = arena(rng)
        own = np.zeros((0, 4))
        odo, scale, drift = GyroOdom(walls=ODO_WALLS, **ODO), rng.normal(1, GYRO[0]), rng.normal(0, math.radians(GYRO[1]) / 60)      # gyro: scale, drift
        cam, mouse = Camera(np.random.default_rng(seed + 10 ** 6), obs), Mouse(np.random.default_rng(seed + 4 * 10 ** 6)) if FUSE else None
        sun['at'] = np.random.default_rng(seed + 5 * 10 ** 6).uniform(-math.pi, math.pi)
        x, y, th, t = *START, 0.0 if route else rng.uniform(-0.6, 0.6), 100.0
        while ANYWHERE:
            x, y, th = rng.uniform(0.6, W - 0.6), rng.uniform(0.6, H - 0.6), rng.uniform(-math.pi, math.pi)
            gap, wall = room(obs, x, y, th)
            if min(gap.min(), wall) > 0.2:
                break
        x0, y0, th0, moving = x, y, th, False
        wob, tilt, drop = 0.0, 0.0, rng.uniform(*DROP)
        srng = np.random.default_rng(seed + 3 * 10 ** 6)
        trng = np.random.default_rng(seed + 6 * 10 ** 6)
        askew, leant = trng.normal(0, math.radians(LEVEL), 2), np.zeros(2)
        lean, sand = 0.0, dunes(srng) if WAVES[0] or os.environ.get('EYES') else None
        if os.environ.get('EYES'):                                # pictures instead of a model of the camera
            if os.environ['EYES'] == 'shape':                     # or the true shape of the sand
                from arena_shape import Shape as Eyes
            else:
                from arena_eyes import Eyes
            cam = Eyes(np.random.default_rng(seed + 10 ** 6), obs, sand)
            sand = cam.sand
        clock, vel, pivot, prng = NS(t=t), 0.0, (0.0, 0.0), np.random.default_rng(seed + 2 * 10 ** 6)
        out, turn = NS(v=0.0, w=0.0), NS(left=0.0, asked=0.0, t=0.0, on=False)
        n._now = lambda: clock.t
        n.pub = NS(publish=lambda m: (setattr(out, 'v', m.linear.x), setattr(out, 'w', m.angular.z)))
        n.turn_pub = NS(publish=lambda m: (TRACE and print(f'{clock.t - 100:5.1f} ({x:.2f},{y:.2f},{math.degrees(th):4.0f}) turn {math.degrees(m.data):+.0f} deg asked by '
                                                           f'{"escape, margin " + str(n.esc.margin) + ", moves " + str(n.esc.moves) if n.esc.active else "avoidance"}', flush=True),
                                           turn.__dict__.update(left=m.data, asked=m.data, t=clock.t, on=True)))
        tf = NS(transform=NS(translation=NS(x=0.0, y=LY, z=LZ), rotation=NS(x=0.0, y=math.sin(MOUNT / 2), z=0.0, w=math.cos(MOUNT / 2))))
        n.tf = NS(lookup_transform=lambda *a, **k: tf)
        n.stm_mode = 'A'
        buck = NS(cmd='', t=0.0)                                 # the STM32's routine: excavate backs up 3 s at 95 and 9 s at 150 us, 16 s in all; dump 9.7 s standing (2026-12-26)

        def bucket(m):
            buck.cmd, buck.t = m.data, clock.t
            S['spots'].append((m.data, x - x0, y - y0, math.degrees(th - th0), ox, oy))
        n.bucket_pub = NS(publish=bucket)
        pits, bad = set(), Faults(np.random.default_rng(seed + 2 * 10 ** 6))
        S = dict(rounds=[], void=0, flips=0, held=0, dist=0.0, contacts=0, low=0, stuck=0.0, turns=0, near=0, vanish=0, rush=0.0, touching=False, push=0.0, power=0.0, silent=0.0, slow_t=0.0, slow_still=0.0, fast_t=0.0, fast_still=0.0, odo=0.0, goal=0, end=np.nan, time=secs, spot=0.0, close=0.0, spots=[])
        here = x, y, clock.t                                    # since when within 0.3 m of this place
        us, braking = 0.0, False
        prev_d, last_real, swung = np.inf, 0.0, (0.0, -9.0, -9.0)
        while clock.t < 100.0 + secs:
            clock.t += DT
            if math.hypot(x - here[0], y - here[1]) > 0.3:
                here = x, y, clock.t
            S['spot'] = max(S['spot'], clock.t - here[2])
            gap, wall = room(obs, x, y, th)
            S['close'] += DT * (min(gap[obs[:, 3] >= LZ].min(initial=9.0), wall) < 0.03)
            # the sand rocks the rover only while it moves
            if last_real > 0.02 or turn.on:
                wob += -wob * DT / 0.5 + math.radians(PITCH_SD) * math.sqrt(2 * DT / 0.5) * rng.normal()
                tilt += -tilt * DT / 4.0 + math.radians(PITCH_SD) * math.sqrt(2 * DT / 4.0) * rng.normal()
                lean += -lean * DT / 0.5 + math.radians(PITCH_SD) * math.sqrt(2 * DT / 0.5) * srng.normal() if WAVES[0] else 0.0             # and to the side
            lying = np.add(stand(sand, x, y, th)[1:] if sand is not None else (tilt, 0.0), (wob, lean))         # uneven sand itself makes the slow part
            r = bad.echoes(clock.t, scan(obs, x, y, th + math.radians(bad.on('laser', clock.t)), *lying, rng, drop, sand))
            if LEVEL:                                             # level_scan.py, by the tilt of the scan before this one, 0.5 deg of noise, up to about 1 deg wrong all the time
                r = np.where(np.isfinite(r) & is_sand(np.where(np.isfinite(r), r, 0.0), BEAMS, *(leant + trng.normal(0, math.radians(0.5), 2) + askew), LZ), np.inf, r)
                leant = np.array(lying)
            c, s = math.cos(th), math.sin(th)
            bx, by = c * (obs[:, 0] - x) + s * (obs[:, 1] - y), -s * (obs[:, 0] - x) + c * (obs[:, 1] - y)
            rf = np.where(np.isfinite(r), r, 99.0)
            px, py = rf * np.cos(BEAMS), LY + rf * np.sin(BEAMS)
            k = np.isfinite(r) & (px > X1) & (np.abs(py) < HW)
            d = np.sort(px[k])[2] - X1 if k.sum() >= 3 else np.inf
            if us > 100 and not turn.on:
                S['near'] += d < 1.5
                S['vanish'] += prev_d < 1.5 and d > prev_d + 0.5
                prev_d = d
            else:
                prev_d = np.inf
            m = NS(header=NS(stamp=Time(sec=int(clock.t), nanosec=int((clock.t % 1) * 1e9)), frame_id='laser'), ranges=r.tolist(),
                   angle_min=0.0, angle_increment=float(BEAMS[1]), range_min=0.15, range_max=8.0, scan_time=DT, time_increment=0.0,
                   intensities=[])
            slip = math.radians(bad.on('bias', clock.t)) * DT
            bad.yaw += slip
            th -= slip if last_real > 0.02 and not turn.on else 0.0
            yaw = th * scale + drift * (clock.t - 100) + bad.yaw
            sleeps = bad.asleep(clock.t)
            n._on_yaw(Float32(data=float(math.remainder(yaw, 2 * math.pi))))
            p = [int(1500 - us)] * 2 if not turn.on else [1264, 1736]
            n._on_pulses(Int32MultiArray(data=p))
            near = np.isfinite(r) & (r > 0.3)
            q = np.column_stack((r[near] * np.cos(BEAMS[near]), LY + r[near] * np.sin(BEAMS[near])))
            for way in mouse.step(clock.t, x, y, th, yaw) if mouse else ():
                odo.camera(*way)
            ox, oy, oh = odo.update(q, yaw, us, DT, clock.t)
            if bad.on('jump', clock.t):
                bad.off += bad.on('jump', clock.t) * np.array((math.cos(bad.way), math.sin(bad.way)))
            ox, oy = (ox, oy) + bad.off
            if odo.lost_s <= odo.max_lost_s and not odo.fault:
                n._on_odom(NS(pose=NS(pose=NS(position=NS(x=ox, y=oy), orientation=NS(x=0.0, y=0.0, z=math.sin(oh / 2), w=math.cos(oh / 2))), covariance=[0.0 if odo.seen() else odo.lost_s])))
            else:
                S['silent'] += DT
            if n.cfg['use_camera']:
                seen = cam.step(clock.t, np.vstack((obs, own)), x, y, th, (ox, oy, oh + math.radians(bad.on('lens', clock.t))), lying)
                n._on_craters(NS(data=cam.craters))
                n._on_cam_pts(NS(data=seen))
                n._on_cam_status(NS(data=getattr(cam, 'status', f'ok {CAM_LATE:.2f} ')))
            gx, gy = math.cos(th0) * (x - x0) + math.sin(th0) * (y - y0), -math.sin(th0) * (x - x0) + math.cos(th0) * (y - y0)
            S['odo'] = max(S['odo'], math.hypot(gx - (math.cos(th0) * ox + math.sin(th0) * oy), gy - (-math.sin(th0) * ox + math.cos(th0) * oy)))
            if not sleeps:
                n._scan(m)
            if turn.on and turn.t == clock.t and bad.rng.random() < bad.on('deaf', clock.t):
                turn.on = False
            if turn.on and turn.t == clock.t:                             # a turn begins: back the other way without having gone anywhere?
                S['flips'] += swung[0] * turn.asked < 0 and math.hypot(x - swung[1], y - swung[2]) < 0.3
                swung = turn.asked, x, y
            if turn.on and turn.t == clock.t and not route:               # and is there anything in the way within 1.1 m?
                e = X1 + 1.1
                S['void'] += not (((bx - obs[:, 2] < e) & (bx > 0) & (np.abs(by) < HW + n.cfg['side_margin'] + 0.05 + obs[:, 2]) & (obs[:, 3] > 0)).any()
                                  or not (0 < x + e * c < W and 0 < y + e * s < H) or n.cfg['use_camera'])
            if n.lap > len(S['rounds']) + 1:
                S['rounds'].append((clock.t - 100, math.hypot(gx, gy), S['contacts'], S['low']))
            if route and n.goal_done and not S['goal']:
                e = [float(v) for v in route.replace('back', '0,0').split(';')[-1].split(',')[:2]]
                whole = n.leg == len(n.route) - 1 and n.bucket_state != 'failed'               # else it stopped for good at a turn or routine that failed
                S['goal'], S['time'], S['end'] = int(whole), clock.t - 100, math.hypot(gx - e[0], gy - e[1]) if whole else np.nan
                break
            if turn.on:                                           # STM32 turn on the spot, ~30 deg/s in sand
                us = last_real = vel = 0.0
                if turn.t == clock.t:
                    pivot = prng.normal(PIVOT[:2], PIVOT[2])
                step = math.copysign(min(math.radians(30) * DT, abs(turn.left)), turn.left)
                e = pivot @ np.array([[c, s], [-s, c]]) - pivot @ np.array([[math.cos(th + step), math.sin(th + step)], [-math.sin(th + step), math.cos(th + step)]])
                hit = touches(obs, x + e[0], y + e[1], th + step, (x, y, th))
                if not hit:
                    x, y, th = x + e[0], y + e[1], th + step
                    turn.left -= step
                    pits, was = crossed(obs, x, y, th), pits
                    S['low'] += len(pits - was)
                else:
                    S['push'] += DT
                    S['low' if hit == 'low' else 'contacts'] += not S['touching']
                    S['touching'] = True
                over = clock.t - turn.t > 1.5 + abs(turn.asked) / 0.3         # blocked: the STM32 gives it up (firmware run_turn, TIMEOUT)
                if abs(turn.left) < 1e-3 or over:
                    turn.on = False
                    S['turns'] += 1
                    S['held'] += over
                    out.v = out.w = 0.0
                    th += 0.0 if over else turn.asked * rng.normal(0, 0.02) + math.radians(TURN_ERR[0] + TURN_ERR[1] * prng.normal()) * math.copysign(1.0, turn.asked)
                    if bad.rng.random() >= bad.on('mute', clock.t):
                        n._on_turn_done(Float32MultiArray(data=[float(turn.asked), float(turn.asked - turn.left), float(not over)]))
                continue
            if buck.cmd:
                e = clock.t - buck.t
                if e > (16.0 if buck.cmd == 'EXCAVATE' else 9.7):
                    name, buck.cmd, out.v = buck.cmd, '', 0.0
                    if OWN:                                       # what it leaves behind: a pit where it dug, a heap where it dumped
                        own = np.vstack((own, (x - 0.5 * c, y - 0.5 * s, 0.15, -0.05 if name == 'EXCAVATE' else 0.06)))
                    n._on_bucket_done(NS(data=name + ' OK'))
                else:
                    out.v = -(95.0 if e < 5.0 else 150.0) / US_PER_MPS if buck.cmd == 'EXCAVATE' and 2.0 < e < 14.0 else 0.0
            # collision monitor (approach): slow so that contact with a point it sees now is at least 0.8 s away
            us = out.v * US_PER_MPS * (clock.t - bad.last < 0.5)                   # (stm_bridge, cmd_timeout_s)
            brake = min(1.0, max(d, 0.0) / 0.8 / max(out.v, 1e-6)) if us > 0 and np.isfinite(d) else 1.0       # it believes /cmd_vel: planner units, 205 us = 0.17 m/s
            us *= brake
            if (brake < 1.0) != braking:                          # it reports only when that changes
                braking = brake < 1.0
                n._on_cm(NS(action_type=3 * braking))
            need = need_at(field, x, y) + (CURVE if abs(out.w) > 0.05 and us > 0 else 0.0)
            for sx, sy, sr, su in soft:
                if math.hypot(x + 0.1 * c - sx, y + 0.1 * s - sy) < sr:
                    need = max(need, su)
            moving = us > need - (15.0 if moving else 0.0) or us < -need + BACK      # rolling needs less; guess: backing out of its own tracks is easier
            v = math.copysign((0.0037 if buck.cmd else SAND_K) * max(abs(us) - SAND_DEAD, 5.0), us) * rng.uniform(0.85, 1.1) * (1.0 - bad.on('sag', clock.t)) if moving else 0.0
            v = vel = v if abs(v) < abs(vel) or v * vel < 0 else vel + (v - vel) * min(DT / LAG, 1.0)
            w = out.w * 0.8 if moving else 0.0
            S['stuck'] += DT if us > 80 and not moving else 0.0
            S['power'] += DT if us > 80 else 0.0
            if us > 178:
                S['slow_t' if us < 212 else 'fast_t'] += DT
                S['slow_still' if us < 212 else 'fast_still'] += DT * (not moving)
            # a real obstacle < 0.6 m ahead in the strip while driving at more than 0.3 m/s (the post of run 173904)
            S['rush'] += DT * bool(v > 0.3 and ((bx - obs[:, 2] < X1 + 0.6) & (bx > X1) & (np.abs(by) < HW + obs[:, 2])).any())
            if TRACE:
                k = np.flatnonzero(obs[:, 3] < LZ)
                k = k[np.argmin(np.hypot(bx[k], by[k]))] if len(k) else 0
                print(f'{clock.t - 100:5.1f} ({x:.2f},{y:.2f},{math.degrees(th):4.0f}) us {us:4.0f} w {out.w:+.2f} need {need:3.0f} seen {d:5.2f} '
                      f'{n.planner.state} esc {n.esc.active} wob {math.degrees(wob + tilt):+.1f} odo {ox + x0:.2f},{oy + y0:.2f} '
                      f'nearest low ({bx[k]:+.2f},{by[k]:+.2f}) r {obs[k, 2]:.2f} h {obs[k, 3]:+.2f} hits {S["low"]} {S["contacts"]}', flush=True)
            nth = th + w * DT
            nx = x + v * DT * c + PIVOT[0] * (c - math.cos(nth)) - PIVOT[1] * (s - math.sin(nth))
            ny = y + v * DT * s + PIVOT[0] * (s - math.sin(nth)) + PIVOT[1] * (c - math.cos(nth))
            hit = touches(obs, nx, ny, nth, (x, y, th))
            if hit:
                S['low' if hit == 'low' else 'contacts'] += not S['touching']
                S['touching'] = True
                S['push'] += DT * (abs(us) > 80)
                last_real = 0.0
            else:
                S['touching'] = False
                S['dist'] += max(v, 0.0) * DT
                x, y, th, last_real = nx, ny, nth, abs(v)
                pits, was = crossed(obs, x, y, th), pits
                S['low'] += len(pits - was)
        S['fault'] = odo.fault
        if n.cfg['use_camera']:
            S['met'], S['off'], S['wide'], S['ghosts'] = cam.check(obs, x0, y0)
        return S
    finally:
        n.destroy_node()
        rclpy.shutdown()


SUN, SUN_REACH, sun = int(os.environ.get('SUN', 0)), [float(v) for v in os.environ.get('SUN_REACH', '1.0,3.5').split(',')], {}          # open sun: m from which a lit and a shaded boulder still
#   come back, walls from twice as far (yard, 17 December 2026: a trunk and a board at 1 m hardly, white shaded walls up to 7.5 m; per scan 25-150 echoes of 1080, none at all in 0-5 %)
FUSE, MOUSE, MOUSE_LATE = int(os.environ.get('FUSE', 0)), [float(v) for v in os.environ.get('MOUSE', '0.03,0.06,0.01,0.2').split(',')], float(os.environ.get('MOUSE_LATE', 0.25))
PITCH_SD = float(os.environ.get('PITCH_SD', 2.4))                 # deg, each of the fast and the slow part
LEVEL = float(os.environ.get('LEVEL', 0.7))                       # echoes of the sand taken out by the STM32's tilt: deg its zero is off (SD); 0 = without that filter
TRACE = bool(os.environ.get('TRACE'))
GYRO = [float(v) for v in os.environ.get('GYRO', '0.005,1.7').split(',')]                  # SD of the gyro's scale and of its drift, deg/min (standing on 28 December: 0-0.4)
OWN = int(os.environ.get('OWN', 0))                               # the camera sees its own pits and heaps (loop); it drives over them freely
POSTS, LOW, LOW_KIND = int(os.environ.get('POSTS', 4)), int(os.environ.get('LOW', 0)), os.environ.get('LOW_KIND', 'rc')
DROP = [float(v) for v in os.environ.get('DROP', '0.2,0.5').split(',')]                    # share of beams that give nothing, on top of open ground
SOFT, ODO_WALLS = int(os.environ.get('SOFT', 1)), bool(int(os.environ.get('ODO_WALLS', 0)))      # soft places; may gyro_odom use the walls?
ODO = {k: float(v) if '.' in v else int(v) for k, v in (q.split('=') for q in os.environ.get('ODO', '').split(',') if q)}         # gyro_odom's settings, e.g. min_pts=8
CURVE, BACK = float(os.environ.get('CURVE', 20)), float(os.environ.get('BACK', 40))        # us more in curves, us less to back out: guesses
PIVOT = [float(v) for v in os.environ.get('PIVOT', '-0.12,-0.02,0.04').split(',')]            # turning centre in base_link: x, y, SD per turn
GAP = float(os.environ.get('GAP', 0.9))                          # m between two obstacles, at least
DOME = float(os.environ.get('DOME', 0.06))                       # obstacles wider than this are domes (9 = none)
LAG = float(os.environ.get('LAG', 0.3))                           # s to pick up speed
NEED = [float(v) for v in os.environ.get('NEED', '104,28').split(',')]                     # us: mean, SD
CAM_SEES = {'boulder': ((0.38, 0.52, 0.67, 1.2, 1.45), (0.82, 0.93, 1.0, 0.97, 0.68)), 'heap': ((0.38, 0.52, 0.67, 1.2, 1.45), (0.93, 0.61, 0.96, 0.87, 0.74)),
            'rock': ((0.4, 0.5, 0.8, 1.2, 1.45), (0.9, 0.97, 0.94, 0.84, 0.5)),      # share of frames, by m from the lens to its near rim: rendered drives, bench/cam_approach.py
            'crater': ((0.07, 0.22, 0.38, 0.52, 0.67, 0.82, 1.0, 1.2, 1.45), (0.0, 0.4, 0.61, 0.74, 0.77, 0.63, 0.43, 0.22, 0.08))}
CAM_BARE = [float(v) for v in os.environ.get('CAM_BARE', '0.3,0.25,0.15,0.05,0.0').split(',')]          # camera_hazards bare_votes, bare_side
CAM_SIDE = float(os.environ.get('CAM_SIDE', 0.62))
CAM_PART = [float(v) for v in os.environ.get('CAM_PART', '1,1').split(',')]                      # least and most of a crater's width it finds
CAM_SURE = float(os.environ.get('CAM_SURE', 0.035))                  # camera_hazards pit_sure
TURN_ERR = tuple(map(float, os.environ.get('TURN_ERR', '0,0').split(',')))         # deg a turn ends beyond what was asked, and spread: 3.4,3.1 on a floor; the two in the arena's sand -0.3
CAM_LUCK = float(os.environ.get('CAM_LUCK', 0.7))                  # how unlike the things are: a share p becomes p ** exp(CAM_LUCK * N(0, 1)); 0.7 fits the rendered drives
CAM_LENS, CAM_NEAR = 0.2225, float(os.environ.get('CAM_NEAR', 0.35))        # m ahead of base_link; the nearest ground in the picture (22.5 cm up, 10 deg down), from there
# the runs of 2026-12-27 evening: GHOSTS=0.2 GHOST_R=0.05,0.07,0.10,0.13,0.15,0.20,0.23,0.26,0.36,0.44,0.86
GHOST_R = [float(v) for v in os.environ.get('GHOST_R', '0.08,0.15').split(',')]          # their radii, m: smallest, ..., largest, equally likely between
GHOSTS = float(os.environ.get('GHOSTS', 0.015))                    # natural hollows per m2 taken for craters: what the arena pictures show (rendered sand: 0.1)
BESIDE = float(os.environ.get('BESIDE', 0.25))                    # share of the stones with one beside them
CAM_DT, CAM_LATE = float(os.environ.get('CAM_DT', 0.42)), float(os.environ.get('CAM_LATE', 0.6))      # s from picture to picture, and until its answer is there
CAM_KEEP = float(os.environ.get('CAM_KEEP', 60.0))                # s a crater stays on the map (camera_hazards map_ttl)
ROCK_KEEP, ROCK_FULL = float(os.environ.get('ROCK_KEEP', 60.0)), int(os.environ.get('ROCK_FULL', 1))      # the same for low rocks (map_ttl); all of it (hazard_map.whole), not only its front

if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--runs', type=int, default=24)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--secs', type=float, default=60.0)
    ap.add_argument('--jobs', type=int, default=6)
    ap.add_argument('--route', default='')
    ap.add_argument('--only', help='just these runs, e.g. 3,17 (with TRACE=1: every step)')
    ap.add_argument('variants', nargs='*', default=['now:'])
    a = ap.parse_args()
    V = {}
    for v in a.variants:
        name, _, ps = v.partition(':')
        V[name] = dict(p.split('=') for p in ps.split(',') if p)
    only = [int(i) for i in a.only.split(',')] if a.only else range(a.runs)
    a.runs = len(only)
    jobs = [(name, (p, a.seed * 1000 + i, a.secs, a.route)) for name, p in V.items() for i in only]
    with ProcessPoolExecutor(a.jobs) as ex:
        res = list(ex.map(run, [j for _, j in jobs]))
    print(f'{a.runs} arenas, {a.secs:g} s each {a.route}: contacts per run (runs without) | with low rocks and craters (LOW={LOW}) | s per run pushing against '
          'something, less than 3 cm from it | s per run faster than 0.3 m/s at something < 0.6 m ahead | m driven | powered but not moving: s, share of powered time, worst s (share at 180-212 us, above) | '
          'longest on one spot (0.3 m), turning included: s, median, 90 %, worst | turns, for nothing, straight back again, blocked | position error, largest in the run: median, 90 % | s without position, worst (gyro taken for faulty)' + (' | goals reached, s, cm off (median)' if a.route else ''))
    for name in V:
        R = [r for (m, _), r in zip(jobs, res) if m == name]
        f = lambda k: np.array([r[k] for r in R], float)
        print(f'{name:>14}: {f("contacts").mean():5.2f} ({int((f("contacts") == 0).sum())}/{len(R)}) | {f("low").mean():4.2f} | {f("push").mean():4.2f}, {f("close").mean():4.2f} | {f("rush").mean():4.2f} | '
              f'{f("dist").mean():5.1f} m | {f("stuck").mean():4.1f} {100 * f("stuck").sum() / max(f("power").sum(), 1):3.0f} % {f("stuck").max():3.0f} ({100 * f("slow_still").sum() / max(f("slow_t").sum(), 1e-9):.0f} %, {100 * f("fast_still").sum() / max(f("fast_t").sum(), 1e-9):.1f} %) | {np.median(f("spot")):3.0f} {np.percentile(f("spot"), 90):3.0f} {f("spot").max():3.0f} | {f("turns").mean():4.1f}, {f("void").mean():4.1f}, {f("flips").mean():4.2f}, {f("held").mean():.2f} | '
              f'{100 * np.median(f("odo")):3.0f}, {100 * np.percentile(f("odo"), 90):3.0f} cm | {f("silent").mean():.1f}, {f("silent").max():.0f} ({int(f("fault").sum())})'
              + (f' | {int(f("goal").sum())}/{len(R)}, {f("time").mean():.0f} s, {100 * np.nanmedian(f("end")):.0f} cm' if a.route and f('goal').any() else ' | none' if a.route else '')
              + (lambda o, w: f' | craters on the map {len(o)}/{sum(r["met"] for r in R)} met, {100 * np.median(o or [np.nan]):.0f} cm off (90 %: {100 * np.percentile(o or [np.nan], 90):.0f}), width '
                 f'{100 * np.median(w or [np.nan]):+.0f} cm, {sum(r["ghosts"] for r in R)} that are none' if any('met' in r for r in R) else '')(
                  [v for r in R for v in r.get('off', [])], [v for r in R for v in r.get('wide', [])])
              + (f' | rounds {np.mean([len(r["rounds"]) for r in R]):.1f} (least {min(len(r["rounds"]) for r in R)}), m from the start after each: '
                 + ' '.join(f'{np.median(q):.2f}' for q in ([r['rounds'][i][1] for r in R if len(r['rounds']) > i] for i in range(12)) if q) if any(r['rounds'] for r in R) else '')
              + (lambda q: f' | {len(q)} dumps, middle ({np.median(q[:, 0]):.2f}, {np.median(q[:, 1]):.2f}), off it median {100 * np.median(np.hypot(*(q - np.median(q, 0)).T)):.0f}, 90 % '
                 f'{100 * np.percentile(np.hypot(*(q - np.median(q, 0)).T), 90):.0f} cm' if len(q) else '')(
                  np.array([(x - 0.55 * math.cos(math.radians(h)), y - 0.55 * math.sin(math.radians(h))) for r in R for k, x, y, h, *_ in r['spots'] if k == 'DUMP']))
              + ' | worst runs: still ' + ' '.join(f'{int(i)}:{f("stuck")[i]:.0f}s' for i in np.argsort(-f('stuck'))[:4]) + ', contacts in ' + ' '.join(map(str, np.flatnonzero(f('contacts'))[:16])))
