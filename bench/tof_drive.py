"""The real driving code (bench/arena_sim.py: forward_avoid + gyro_odom) with the camera as it is AND the ToF sensors of a mounting from tof_mounts.py.
  python bench/tof_drive.py --limits file.pkl --runs 24 'camera only' '2 down 35 (L1X)' ...
Limits and usual ranges come from tof_mounts.py --save. HARD: share of the low stones the camera never sees (27 December: a sand-coloured one, 1-4 cm high to the network).
What a ToF reports is put on the same list as the camera's obstacles, 8 cm round, for 60 s. After a mounting's name: '+craters' the camera's craters count
too; '+helper' the ToF never decides alone: it only confirms the camera's craters. TOF_NOISE (times), TOF_LOST (share more): a worse sensor than the limits were set for.
Result 2026-12-27, 40 arenas (seeds 70 and 80, 20 each), hits on low stones and holes / runs clean and finished:
  camera only (its craters not counted, as on the rover)   43 / 16      3 straight + 2 down 35, VL53L0X                      33 / 20
  one Luna on a servo, 30 down, in the middle, 0.5 s       13 / 30      ... 12 cm beside the middle (not in the picture)     21 / 28
  two Lunas on servos, 12 cm left and right, +-18, 0.25 s  12 / 29      ... 0.4 s a sweep                                    15 / 30
  20 arenas only: camera with its craters counted 15 / 10 and 7 runs not finished; those craters only where a ToF agrees 5 / 16 (see WIDE); five fixed Lunas 9 / 14;
  seven narrow VL53L1X 15 / 11; one servo beside the camera 17 / 10 (camera only there: 27 / 7); one in the middle with twice the noise 13 / 10 (8 / 14 without).
  Shaking (PITCH_SD; pictures of 27 December: like 1.0 to 1.5 at most), two Lunas, arenas 21-40, hits / clean / finished / marks for nothing per 10 m:
  1.0: 7 / 15 / 20 / .15   1.5: 8 / 12 / 16 / 1.5   2.4: 15 / 7 / 11 / 22.5   with the tilt known to 0.3 deg (TOF_GYRO=.3)  1.0: 7 / 16 / 20 / .20   1.5: 11 / 13 / 19 / .39   2.4: 16 / 13 / 19 / 1.1"""
import argparse, math, os, pickle, sys
from collections import deque
from concurrent.futures import ProcessPoolExecutor
E = os.environ
for k, v in dict(LZ='0.28', WAVES='0.045,1.0,0.010', PITCH_SD='1.0', POSTS='0', SIZE='13,10', MANY='3,0', ROCK='0.15,0.2,0.30,0.40', LOW='14', LOW_KIND='rc', FUSE='1', SUN='1', LAW='0.0045,104', GHOSTS='0.28').items(): E.setdefault(k, v)
import cv2
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import arena_sim as A
import tof_mounts as M
HARD, ROUTE = float(E.get('HARD', .4)), '8,0;0,0'
M.KIND.update({k: (*v[:4], v[4] * float(E.get('TOF_NOISE', 1)), v[5] + float(E.get('TOF_LOST', 0)), v[6]) for k, v in M.KIND.items()})
GYRO = float(E.get('TOF_GYRO', 0))                               # deg: the quick part of the tilt is known this well (STM32) and taken out of the readings; 0 = not used
def level(b, s, a, nose, side):
    """What flat sand reads when the rover is tilted by nose and side (rad), from what it reads when level."""
    return b * (1 + (M.AT * nose + s[1] * side) / s[2]) / (1 - (np.cos(a) * nose + np.sin(a) * side) / math.tan(math.radians(s[4])))
now, land = {}, {}
# widths (m) of the 38 craters on the maps of 27 December (117 m, most of them on plain sand): the false ones here come out like that (wide ones are found more often, so x .75; GHOSTS=.28). They exist for the camera only:
# a ToF looks at plain sand there, so that '+helper' refuses them is an assumption, not a result.
WIDE = [.41, .64, .86, .2, .89, .5, .3, 1.05, .4, .3, .3, .2, .45, .33, .25, .76, .54, .56, 1.83, .69, .25, .6, 1.0, .35, .39, .87, .78, .2, .37, .3, .55, .55, .4, .49, 1.8, .45, .4, 1.12]
_dunes, _camera, _crossed = A.dunes, A.Camera, A.crossed
def crossed(*a):
    q = _crossed(*a); now['holes'] += len(q - now['in']); now['in'] = q; return q
def dunes(rng):
    land['sand'] = _dunes(rng); return land['sand']
def ground(obs):
    """Height of everything, 2 cm cells, 1 m more on every side."""
    q = cv2.resize(land['sand'].astype(np.float32), None, fx=2.5, fy=2.5, interpolation=cv2.INTER_LINEAR); gy, gx = np.mgrid[:q.shape[0], :q.shape[1]] * .02 - 1
    for x, y, r, h in obs:
        d = ((gx - x) ** 2 + (gy - y) ** 2) / r ** 2; q = q + np.where(d < 1, h * (np.sqrt(np.maximum(1 - d, 0)) if h > 0 else 1.2 * (1 - d)), 0)
    return q.astype(np.float32)
def at(h, x, y):
    X, Y, c, s = now['at']; return cv2.remap(h, ((X + c * x - s * y + 1) / .02).astype(np.float32), ((Y + s * x + c * y + 1) / .02).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
class Eyes(_camera):
    def __init__(self, rng, obs):
        super().__init__(rng, obs); low = (obs[:, 3] > 0) & (obs[:, 3] < A.LZ); hard = np.random.default_rng(len(obs) + int(1e6 * abs(obs[0, 0]))).random(len(obs)) < HARD
        self.luck[:len(obs)][low & hard] = 1e4; self.h, self.sens = None, M.MOUNTS.get(now['mount'], []); self.tr = np.random.default_rng(3 + int(1e6 * abs(obs[0, 1])))
        w = np.random.default_rng(5 + int(1e6 * abs(obs[0, 0]))); self.ghosts = [(a, b, r if r == .12 else w.choice(WIDE) * .375, h) for a, b, r, h in self.ghosts]
        self.past, self.cand, self.pts, self.alarm, self.lost, self.lay = {}, ([], [], []), {}, [0, 0, 0], {}, deque(maxlen=30)
    def check(self, *a):
        now['wide'] = [q['width'] for q in self.map.things() if q['kind'] == 'crater']; return super().check(*a)
    def step(self, t, obs, x, y, th, odo, lying):
        seen = super().step(t, obs, x, y, th, odo, lying)
        if not now['craters']: seen = self.map.points(self.H.ROCK, t, A.ROCK_KEEP, odo).ravel().tolist()
        if not self.sens: return seen
        if self.h is None: self.h = ground(obs)
        now['at'] = x, y, math.cos(th), math.sin(th); M.at = at; base, lim = now['limits']; new = []
        self.lay.append(np.add(lying, self.tr.normal(0, math.radians(GYRO), 2))); quick = self.lay[-1] - np.mean(self.lay, 0)
        for i, s in enumerate(self.sens):
            rate = M.KIND[s[0]][1]; k = np.arange(math.ceil((t - A.DT) * rate), math.ceil(t * rate)); 
            if not len(k): continue
            T = k / rate; z = np.zeros(len(T)); up = A.stand(land['sand'], x, y, th)[0]; r, a, far = M.read(s, self.h, T, z, (z + up, z + lying[0], z + lying[1]), A.SUN, self.tr)
            g = math.sin(math.radians(max(s[4], 12))); b = base[i][np.round(np.degrees(a) / 3).astype(int) + 60]; b = np.where(np.isfinite(b), b, far); b = level(b, s, a, *quick) if GYRO and s[4] >= 10 else b; q = np.empty(len(T))
            for j in range(len(T)):
                self.lost[i] = self.lost.get(i, 0) + 1 if not np.isfinite(r[j]) else 0; q[j] = r[j] if np.isfinite(r[j]) else far if self.lost[i] >= 3 else b[j]
            dh = (b - q) * g
            if s[0] != 'M8':
                p = self.past.setdefault(i, deque([0.0] * (max(int(s[6] * rate), 5) if s[5] else int(1.5 * rate)), max(int(s[6] * rate), 5) if s[5] else int(1.5 * rate))); p.extend(dh); dh = dh - np.median(p)
            new.append((i, T, dh, M.AT + np.cos(a) * q * math.cos(math.radians(s[4])), s[1] + np.sin(a) * q * math.cos(math.radians(s[4])), s[4] >= 10))
        G = {}                                                    # a grid: what all its zones have in common is rocking
        for v in new:
            if self.sens[v[0]][0] == 'M8': G.setdefault(v[0] // 32, []).append(v[2])
        G = {k: np.median(v) for k, v in G.items()}; ox, oy, oh = odo; c, s_ = math.cos(oh), math.sin(oh)
        for i, T, dh, px, py, dn in new:
            dh = dh - (G[i // 32] if self.sens[i][0] == 'M8' else 0)
            for ch, sign in ((0, 1), (1, -1)) if dn else ((2, 1),):
                for j in np.flatnonzero((sign * dh > .015) & (np.abs(py) < M.HW + .08)): self.cand[ch].append((T[j], ox + c * px[j] - s_ * py[j], oy + s_ * px[j] + c * py[j], sign * dh[j]))
        for ch, L in enumerate(self.cand):
            L[:] = [q for q in L if q[0] > t - 1.0]
            if len(L) < 3: continue
            P = np.array(L)
            for q in P[P[:, 0] > t - A.DT - .02]:
                near = np.hypot(P[:, 1] - q[1], P[:, 2] - q[2]) < .1
                if near.sum() >= 3 and np.sort(P[near, 3])[-3] > lim[ch]:
                    key = round(q[1] / .08), round(q[2] / .08); 
                    if key not in self.pts and ch < 3:                                    # is there anything? (only for the count)
                        e, f = q[1] - ox, q[2] - oy; e, f = c * e + s_ * f, -s_ * e + c * f; X, Y, c_, d_ = now['at']; X, Y = X + c_ * e - d_ * f, Y + d_ * e + c_ * f
                        now['marks'][int((np.hypot(obs[:, 0] - X, obs[:, 1] - Y) < obs[:, 2] + .2).any() or not (.2 < X < A.W - .2 and .2 < Y < A.H - .2))] += 1
                    self.pts[key] = t, q[1], q[2], ch
        self.pts = {k: v for k, v in self.pts.items() if t - v[0] < 60}
        ring = [(a, b) for a in (-.08, -.04, 0, .04, .08) for b in (-.08, -.04, 0, .04, .08) if a * a + b * b < .0068]
        if now['helper']:
            q, k = self.map.points(self.H.CRATER, t, A.CAM_KEEP, odo).reshape(-1, 2), np.array([v[1:3] for v in self.pts.values() if v[3] == 1]).reshape(-1, 2)
            return seen + (q[(np.hypot(*(q[:, None] - k[None]).transpose(2, 0, 1)) < .35).any(1)].ravel().tolist() if len(q) and len(k) else [])
        return seen + [v for _, a, b, _ in self.pts.values() for e, f in ring for v in (a + e, b + f)]
A.dunes, A.Camera, A.crossed = dunes, Eyes, crossed
def split(name): return name.replace('+craters', '').replace('+helper', '').strip(), '+craters' in name, '+helper' in name
def one(a):
    cv2.setNumThreads(1); name, limits, seed = a; mount, craters, helper = split(name); now.update(mount=mount, craters=craters, helper=helper, limits=limits, holes=0, marks=[0, 0], wide=[])
    now['in'] = set(); q = A.run(({'file': 'arena', 'use_camera': 'true'}, seed, 120.0, ROUTE)); return name, dict(q, holes=now['holes'], stones=q['low'] - now['holes'], false=now['marks'][0], true=now['marks'][1], wide=now['wide'])
if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--limits'); ap.add_argument('--runs', type=int, default=24); ap.add_argument('--jobs', type=int, default=14); ap.add_argument('--seed', type=int, default=70); ap.add_argument('--save'); ap.add_argument('mounts', nargs='+'); a = ap.parse_args()
    lim = {k: v for f in (a.limits or '').split(',') if f for k, v in pickle.load(open(f, 'rb')).items()}
    J = [(m, lim.get(split(m)[0]), a.seed * 1000 + i) for m in a.mounts for i in range(a.runs)]
    assert all(l or split(m)[0] not in M.MOUNTS for m, l, _ in J), 'no limits for one of them'
    with ProcessPoolExecutor(a.jobs) as ex: R = list(ex.map(one, J))
    if a.save: pickle.dump(R, open(a.save, 'wb'))
    for m in a.mounts:
        q = [r for v, r in R if v == m]; f = lambda n: np.array([float(r[n]) for r in q]); g = f('goal') > 0; way = f('dist').sum() / 10
        print(f'{m:50s} finished {int(g.sum())}/{len(q)} in {np.mean([r["time"] for r in q if r["goal"]] or [0]):.0f} s | ran into {f("stones").sum():.0f} low stones, {f("holes").sum():.0f} holes, {f("contacts").sum():.0f} high things | clean and finished '
              f'{int((g & (f("low") + f("contacts") == 0)).sum())} | ToF marks for nothing {f("false").sum() / way:.2f}, on something {f("true").sum() / way:.2f} per 10 m | craters on the camera map {sum(len(r["wide"]) for r in q) / way:.1f} per 10 m, {f("ghosts").sum() / way:.1f} false, median {np.median(sum((r["wide"] for r in q), []) or [0]):.2f} m wide | {f("dist").mean():.1f} m, {f("turns").mean():.1f} turns, end off {100 * np.nanmedian([r["end"] for r in q if r["goal"]] or [np.nan]):.0f} cm', flush=True)
