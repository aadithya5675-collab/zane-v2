"""Which ToF sensors, how many, where and at what angle? (2026-12-27) Straight drives at 0.3 m/s over uneven sand towards a low stone or a hole, open loop.
  python bench/tof_mounts.py [--n 240] [--sun 1] [--relief 0.010] [--speed 0.3]
Per mounting the limits are set on empty sand (at most --false alarms per 10 m, half for stones, half for holes), then: share of the stones / holes in the
rover's path reported while the bumper is still STOP m or more away. Sizes of the rover: X1, HW. Sensor figures (KIND) are from memory of the
datasheets (beam, readings/s, reach) and guesses (noise, lost readings), NOT measured: they decide the result, so test one sensor in the sun first.
Looked up 2026-12-27: TF-Luna 2 deg, 100/s, 0.2-8 m (black: 2.5 m), +-6 cm, 70 klux; VL53L0X 25 deg, under an overcast sky 80 cm on white, 50 cm on grey;
VL53L1X 27 deg, can be narrowed to 15; TFmini Plus 3.6 deg, from 0.1 m, IP65. 'Luna+' = a Luna twice as noisy that loses 12 %."""
import argparse, math, os
from concurrent.futures import ProcessPoolExecutor
import cv2
import numpy as np
X1, HW, STOP = 0.31, 0.24, 0.09                  # bumper, half width; m needed to stop from 0.3 m/s (0.2 s until the wheels stop + 3 cm)
AT = float(os.environ.get('TOF_X', 0.29))        # the sensors sit here, just behind the bumper; the camera is at .18, as high: a sensor in the middle in front of it is in its picture
#        beam deg, readings/s, m reach in sun / shade, noise m, share lost, nearest m
KIND = {'L0X': (25, 30, .60, 1.2, .020, .15, .03), 'L1X': (27, 30, .80, 2.0, .012, .08, .04), 'L1Xn': (15, 30, .70, 1.6, .015, .10, .04),
        'Luna': (2, 100, 3.0, 3.0, .015, .02, .20), 'Luna+': (2, 100, 3.0, 3.0, .030, .12, .20), 'Mini': (3.6, 100, 3.0, 3.0, .015, .02, .10),
        'M8': (5.6, 15, .80, 1.6, .015, .10, .03)}
S = lambda kind, y, z, yaw, down, sweep=0.0, period=0.0: (kind, y, z, yaw, down, sweep, period)     # sweep: deg to each side, period: s for one pass
def grid8(z, down, y=0.0, yaw=0.0): return [S('M8', y, z, yaw + a, down + e) for a in np.arange(-19.7, 20, 5.63) for e in (-8.4, -2.8, 2.8, 8.4)]
D2 = lambda k, down, z=.24, y=.17: [S(k, y, z, 0, down), S(k, -y, z, 0, down)]
D3 = lambda k, down, z=.24: D2(k, down, z) + [S(k, 0, z, 0, down)]
D4 = lambda k, down, z=.24: [S(k, y, z, 0, down) for y in (-.2, -.07, .07, .2)]
F = lambda k, yaws, z=.11, down=0: [S(k, .08 * np.sign(a), z, a, down) for a in yaws]
SW = lambda k, z, down, half, period: [S(k, 0, z, 0, down, half, period)]
MOUNTS = {
 '2 straight + 2 down 45 (L0X)': F('L0X', (12, -12)) + D2('L0X', 45), '3 straight + 2 down 45 (L0X)': F('L0X', (25, 0, -25)) + D2('L0X', 45),
 '3 straight + 2 down 35 (L0X)': F('L0X', (25, 0, -25)) + D2('L0X', 35), '3 straight + 2 down 35 (L1X)': F('L1X', (25, 0, -25)) + D2('L1X', 35),
 '3 straight + 2 down 45 (L1X)': F('L1X', (25, 0, -25)) + D2('L1X', 45),
 '1 servo +-90 straight + 2 down 45 (L0X)': SW('L0X', .11, 0, 90, 1.2) + D2('L0X', 45), '1 servo +-35 straight + 2 down 45 (L0X)': SW('L0X', .11, 0, 35, .5) + D2('L0X', 45),
 '2 down 25 (L1X)': D2('L1X', 25), '2 down 35 (L1X)': D2('L1X', 35), '2 down 45 (L1X)': D2('L1X', 45), '2 down 55 (L1X)': D2('L1X', 55), '2 down 35 narrow (L1X)': D2('L1Xn', 35),
 '3 down 35 (L1X)': D3('L1X', 35), '3 down 45 (L1X)': D3('L1X', 45), '3 down 35 narrow (L1X)': D3('L1Xn', 35), '3 down 45 narrow (L1X)': D3('L1Xn', 45),
 '4 down 25 narrow (L1X)': D4('L1Xn', 25), '4 down 35 narrow (L1X)': D4('L1Xn', 35), '4 down 45 narrow (L1X)': D4('L1Xn', 45), '4 down 35 (L0X)': D4('L0X', 35), '4 down 45 (L0X)': D4('L0X', 45),
 'servo Luna straight +-35, z 11': SW('Luna', .11, 0, 35, .35), 'servo Luna down 12 +-35': SW('Luna', .24, 12, 35, .35), 'servo Luna down 18 +-35': SW('Luna', .24, 18, 35, .35), 'servo Luna down 25 +-35': SW('Luna', .24, 25, 35, .35),
 'servo Luna down 30 +-40': SW('Luna', .24, 30, 40, .4), 'servo Luna down 25 +-90': SW('Luna', .24, 25, 90, .9), 'servo Luna 25 +-35 + 2 down 45 (L1X)': SW('Luna', .24, 25, 35, .35) + D2('L1X', 45),
 'servo Luna 18 +-35 + 2 down 45 (L1X)': SW('Luna', .24, 18, 35, .35) + D2('L1X', 45),
 '1 grid 8x8 down 30': grid8(.24, 30), '1 grid 8x8 down 38': grid8(.24, 38), '2 grids 8x8 down 30': grid8(.24, 30, .13, 8) + grid8(.24, 30, -.13, -8), '2 grids 8x8 down 38': grid8(.24, 38, .13, 5) + grid8(.24, 38, -.13, -5)}
PAR = lambda k, ys, z, down=0: [S(k, y, z, 0, down) for y in ys]                  # side by side, all straight ahead
MOUNTS.update({
 'B servo Luna 30 +-35': SW('Luna', .24, 30, 35, .35), 'B servo Luna 35 +-40': SW('Luna', .24, 35, 40, .4), 'B servo Luna 30 +-40, z 20': SW('Luna', .20, 30, 40, .4), 'B servo Luna 30 +-40, z 30': SW('Luna', .30, 30, 40, .4),
 'B servo Luna 30 +-40 slow 0.8 s': SW('Luna', .24, 30, 40, .8), 'B servo Luna 30 + 4 down 45 narrow': SW('Luna', .24, 30, 40, .4) + D4('L1Xn', 45), 'B servo Luna 30 + 3 straight narrow z 12': SW('Luna', .24, 30, 40, .4) + PAR('L1Xn', (-.17, 0, .17), .12),
 'B 4 down 30 narrow': D4('L1Xn', 30), 'B 4 down 30 narrow, z 20': D4('L1Xn', 30, .20), 'B 4 down 30 narrow, z 30': D4('L1Xn', 30, .30), 'B 5 down 30 narrow': PAR('L1Xn', (-.22, -.11, 0, .11, .22), .24, 30),
 'B 4 down 30 + 3 straight narrow z 12': D4('L1Xn', 30) + PAR('L1Xn', (-.17, 0, .17), .12), 'B 4 down 30 + 2 straight narrow z 12': D4('L1Xn', 30) + PAR('L1Xn', (-.12, .12), .12),
 'B 3 straight narrow z 12 + 2 down 35 narrow': PAR('L1Xn', (-.17, 0, .17), .12) + D2('L1Xn', 35), 'B 3 fixed Luna down 30': D3('Luna', 30), 'B 5 fixed Luna down 30': PAR('Luna', (-.22, -.11, 0, .11, .22), .24, 30)})
N3 = PAR('L1Xn', (-.17, 0, .17), .12)
MOUNTS.update({'C 3 fixed Luna 30': PAR('Luna', (-.2, 0, .2), .24, 30), 'C 4 fixed Luna 30': D4('Luna', 30), 'C 5 fixed Luna 30': PAR('Luna', (-.22, -.11, 0, .11, .22), .24, 30),
 'C 3 fixed Luna 30 + 3 straight narrow': PAR('Luna', (-.2, 0, .2), .24, 30) + N3, 'C 4 fixed Luna 30 + 3 straight narrow': D4('Luna', 30) + N3,
 'C servo Luna 30 +-35 + 3 straight narrow': SW('Luna', .24, 30, 35, .35) + N3, 'C servo Luna 30 +-35 + 2 straight narrow': SW('Luna', .24, 30, 35, .35) + PAR('L1Xn', (-.12, .12), .12),
 'C servo Luna 30 +-35 + servo Luna straight z 12': SW('Luna', .24, 30, 35, .35) + SW('Luna', .12, 0, 35, .35), 'C 3 straight (L0X) + servo Luna 30': PAR('L0X', (-.17, 0, .17), .12) + SW('Luna', .24, 30, 35, .35),
 'C servo Luna 30 +-35': SW('Luna', .24, 30, 35, .35), 'C yours: 3 straight + 2 down 35 (L0X)': F('L0X', (25, 0, -25)) + D2('L0X', 35), 'C yours: servo +-90 + 2 down 45 (L0X)': SW('L0X', .11, 0, 90, 1.2) + D2('L0X', 45)})
SL = lambda down=30, half=35, period=.35, z=.24, y=0, k='Luna': [S(k, y, z, 0, down, half, period)]          # one on a servo, its axle upright: flat sand reads the same all the way
MOUNTS.update({'E 20 down': SL(20), 'E 25 down': SL(25), 'E 30 down': SL(), 'E 35 down': SL(35), 'E 40 down': SL(40), 'E 30 down, sweep +-25': SL(half=25, period=.25), 'E 30 down, sweep +-45': SL(half=45, period=.45),
 'E 30 down, 20 cm high': SL(z=.20), 'E 30 down, 28 cm high': SL(z=.28), 'E 30 down, 32 cm high': SL(z=.32), 'E 30 down, 0.5 s a sweep': SL(period=.5), 'E 30 down, 0.7 s a sweep': SL(period=.7),
 'E 30 down, 7 cm beside the middle': SL(y=.07), 'E 30 down, TFmini Plus': SL(k='Mini'), 'E 30 down, twice the noise': SL(k='Luna+')})
P = lambda y, yaw, half, down=30, z=.24: [S('Luna', y, z, yaw, down, half, .5)]                                  # places that leave the camera its picture; yaw: middle of the sweep
MOUNTS.update({'P middle, 30 down': P(0, 0, 35), 'P 10 cm beside, 30 down': P(.10, -17, 38), 'P 14 cm beside, 30 down': P(.14, -26, 42), 'P 14 cm beside, 35 down': P(.14, -33, 48, 35),
 'P 5 cm beside, 30 down': P(.05, -7, 36), 'P 5 cm beside, 25 down': P(.05, -6, 32, 25), 'P 5 cm beside, 22 down': P(.05, -5, 28, 22), 'P under the camera, z 19, 25 down': P(0, 0, 36, 25, .19)})
TWO = lambda half, down=30, k='Luna', period=.25: [S(k, y, .24, 0, down, half, period) for y in (.12, -.12)]             # left and right of the camera's picture (38 deg to each side)
MOUNTS.update({'Q one, 12 cm beside, 30 down': P(.12, -22, 40), 'Q two servos, 12 cm beside, 30 down': TWO(18), 'Q two servos, 12 cm beside, 33 down': TWO(20, 33), 'Q two servos, 0.4 s a sweep': TWO(18, period=.4),
 'Q two fixed, 12 cm beside, 30 down': TWO(0, period=0), 'Q two TFmini Plus on servos': TWO(18, k='Mini')})
CELL, SAVE = .02, {}
def sand(rng, relief, L=5.0, B=2.4):
    n = (int(B / CELL), int(L / CELL)); out = 0
    for sd, size in ((4.5 * relief, 1.0), (relief, .1)):
        k = 5 if size > .5 else 1; f = cv2.GaussianBlur(rng.normal(size=(n[0] // k + 40, n[1] // k + 40)).astype(np.float32), (0, 0), size / CELL / k)
        f = cv2.resize(f[20:-20, 20:-20], n[::-1], interpolation=cv2.INTER_CUBIC); out = out + f * (sd / f.std())
    return out.astype(np.float32)
def at(h, x, y): return cv2.remap(h, ((x + 1) / CELL).astype(np.float32), ((y + 1.2) / CELL).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
def rock(sd, n, rate, tau): 
    e = np.random.default_rng(sd).normal(size=n); a = math.exp(-1 / rate / tau); o = np.zeros(n)
    for i in range(1, n): o[i] = a * o[i - 1] + math.sqrt(1 - a * a) * e[i]
    return o
def read(sensor, h, t, xs, tilt, sun, rng):
    """Range of every reading (nan = none) and where that reading points (yaw)."""
    kind, sy, sz, yaw, down, half, period = sensor; fov, _, far_s, far_d, noise, lost, near = KIND[kind]; far = far_s if sun else far_d
    base, pitch, roll = tilt; T = len(t)
    turn = np.radians(yaw + (half * (2 * np.abs((t / period) % 2 - 1) - 1) if half else 0) * np.ones(T))
    q = np.linspace(-1, 1, 5 if fov > 6 else 3 if fov > 4 else 2) * fov / 2 * .9; U, V = np.meshgrid(q, q); keep = U ** 2 + V ** 2 <= (fov / 2 * .95) ** 2 if fov > 4 else np.ones(U.shape, bool)
    U, V = np.radians(U[keep]), np.radians(V[keep]); wg = np.exp(-(U ** 2 + V ** 2) / (2 * math.radians(fov / 2.6) ** 2))
    a, e = turn[:, None] + U, np.radians(down) + V                       # yaw and down angle of each ray on the rover
    d = np.stack(np.broadcast_arrays(np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), -np.sin(e)), -1)
    p0 = np.array([AT, sy, sz]); P, R = pitch[:, None], roll[:, None]     # nose up, left up (small angles)
    dz = d[..., 2] + P * d[..., 0] + R * d[..., 1]; z0 = base + p0[2] + pitch * p0[0] + roll * p0[1]
    s = np.arange(near, min(far, 1.5) + .02, .02, dtype=np.float32)
    X, Y, Z = (xs[:, None] + p0[0])[..., None] + d[..., :1] * s, p0[1] + d[..., 1:2] * s, z0[:, None, None] + dz[..., None] * s
    sh = X.shape; under = Z - at(h, X.reshape(-1, sh[2]), np.broadcast_to(Y, sh).reshape(-1, sh[2])).reshape(sh)
    b = under < 0; hit = b.any(-1); i = np.maximum(b.argmax(-1), 1); g = lambda k: np.take_along_axis(under, k[..., None], -1)[..., 0]
    r = s[i] - .02 * np.clip(g(i) / np.minimum(g(i) - g(i - 1), -1e-6), 0, 1); w = wg * hit / np.maximum(r, .05) ** 2
    out = (w * r).sum(1) / np.maximum(w.sum(1), 1e-9); out[(wg * hit).sum(1) < .15 * wg.sum()] = np.nan
    out = out + rng.normal(0, noise, T); out[rng.random(T) < lost] = np.nan
    return out, turn, far
def drive(sensors, seed, thing, sun, relief, speed):
    """All readings of one drive -> per sensor (t, x along, y across, dh). thing: None or (kind 1 stone / -1 hole, y, r, h)."""
    rng = np.random.default_rng(seed); h = sand(rng, relief); X = 2.2                       # the thing's middle
    if thing:
        gx, gy = np.meshgrid(np.arange(h.shape[1]) * CELL - 1, np.arange(h.shape[0]) * CELL - 1.2); q = ((gx - X) ** 2 + (gy - thing[1]) ** 2) / thing[2] ** 2
        h = h + np.where(q < 1, thing[3] * (np.sqrt(np.maximum(1 - q, 0)) if thing[0] > 0 else 1 - q), 0).astype(np.float32)
    out = []; stop = X - (thing[2] if thing else 0) - X1; dur = stop / speed; R = 100; m = int(dur * R); f = rock(seed, m, R, .5), rock(seed + 7, m, R, 4.0), rock(seed + 9, m, R, .5)
    for sensor in sensors:
        t = np.arange(0, dur, 1 / KIND[sensor[0]][1]); xs = t * speed; k = np.minimum((t * R).astype(int), m - 1)
        wh = [at(h, (xs + a)[None], np.full((1, len(xs)), b))[0] for a in (.18, -.38) for b in (.2, -.2)]; one = math.radians(1.0)
        tilt = sum(wh) / 4, (wh[0] + wh[1] - wh[2] - wh[3]) / 1.12 + one * (f[0][k] + f[1][k]), (wh[0] + wh[2] - wh[1] - wh[3]) / .8 + one * f[2][k]
        r, a, far = read(sensor, h, t, xs, tilt, sun, rng); out.append((t, xs, r, a, far))
    return out, stop
def alarms(sensors, data, base):
    """-> three lists of (x of the rover, limit at which three readings close together would have raised it)."""
    out = ([], [], []); frames = {}                                  # stones by the ones looking down, holes, stones by the ones looking ahead
    for i, (s, (t, xs, r, a, far)) in enumerate(zip(sensors, data)):
        g = math.sin(math.radians(max(s[4], 12))); b = base[i][np.round(np.degrees(a) / 3).astype(int) + 60] if base else 0; b = np.where(np.isfinite(b), b, far)
        no = ~np.isfinite(r)                                               # lost readings: only three in a row are a hole
        gone = no & np.r_[False, no[:-1]] & np.r_[False, False, no[:-2]]
        q = np.where(no, np.where(gone, far, b), r); dh = (b - q) * g                            # + higher, - lower than usual
        if s[5]: n = max(int(s[6] * KIND[s[0]][1]), 5)
        else: n = int(1.5 * KIND[s[0]][1])
        if s[0] != 'M8':                                                                  # what the whole line / the last 1.5 s has in common is rocking or slope
            w = np.lib.stride_tricks.sliding_window_view(np.r_[np.zeros(n), dh], n + 1); dh = dh - np.median(w, 1)
        frames[i] = [t, xs, dh, np.isfinite(r), np.where(np.isfinite(r), r, far), a, s]
    M = [i for i in frames if frames[i][6][0] == 'M8']
    for j in range(0, len(M), 32):
        c = np.median([frames[i][2] for i in M[j:j + 32]], 0)
        for i in M[j:j + 32]: frames[i][2] = frames[i][2] - c
    P = [np.concatenate(v) for v in zip(*[(t, xs, dh, xs + np.cos(a) * r * math.cos(math.radians(s[4])), s[1] + np.sin(a) * r * math.cos(math.radians(s[4])), np.full(len(t), s[4] >= 10)) for t, xs, dh, ok, r, a, s in frames.values()])]
    o = np.argsort(P[0], kind='stable'); t, xs, dh, px, py, dn = [p[o] for p in P]
    for sign, L, who in ((1, out[0], dn), (-1, out[1], dn), (1, out[2], ~dn)):
        v = sign * dh; c = np.flatnonzero((v > .015) & (np.abs(py) < HW + .08) & who)
        for k in c:                                                                       # third best of the readings within 10 cm and 1 s before
            q = c[(t[c] <= t[k]) & (t[c] > t[k] - 1.0)]; q = q[(px[q] - px[k]) ** 2 + (py[q] - py[k]) ** 2 < .01]
            if len(q) >= 3: L.append((xs[k], np.sort(v[q])[-3], px[k] + AT, py[k]))
    return out
def job(a):
    name, seed, thing, base, sun, relief, speed = a; s = MOUNTS[name]; d, stop = drive(s, seed, thing, sun, relief, speed)
    if base is None:
        return [np.array([[round(math.degrees(v) / 3) + 60 for v in a_], r]) for t, xs, r, a_, far in d]
    return name, *alarms(s, d, base), stop, thing
def study(names, n, sun, relief, speed, false, ex):
    rng = np.random.default_rng(5); T = []
    for i in range(n):
        r = rng.uniform(.06, .15) if i % 2 == 0 else rng.uniform(.12, .25); y = rng.uniform(-1, 1) * (HW + .6 * r)
        T.append((1, y, r, rng.uniform(.06, .15)) if i % 2 == 0 else (-1, y, r, -rng.uniform(.08, .15)))
    B = {}
    J = [(m, 9000 + i, None, None, sun, relief, speed) for m in names for i in range(16)]
    for (m, *_), q in zip(J, ex.map(job, J, chunksize=4)): B.setdefault(m, []).append(q)
    for m, q in B.items():
        B[m] = []
        for i in range(len(MOUNTS[m])):
            z = np.concatenate([x[i] for x in q], 1); b = np.full(121, np.nan)
            for k in np.unique(z[0]).astype(int):
                v = z[1][z[0] == k]; b[k] = np.nanmedian(v) if np.isfinite(v).mean() > .4 else np.nan
            B[m].append(b)
    J = [(m, 20000 + i, None, B[m], sun, relief, speed) for m in names for i in range(n // 2)] + [(m, 40000 + i, T[i], B[m], sun, relief, speed) for m in names for i in range(n)]
    R = {m: ([], []) for m in names}
    for q in ex.map(job, J, chunksize=8): R[q[0]][q[5] is not None].append(q)
    out = []
    for m in names:
        way = sum(q[4] for q in R[m][0]) / 10; lim = []; use = [any(v[4] >= 10 for v in MOUNTS[m])] * 2 + [any(v[4] < 10 for v in MOUNTS[m])]
        for w in (1, 2, 3):                                                                  # the limit: alarms in a row (within 0.3 m) count once
            for L in np.arange(.02, .62, .0025):
                c = 0
                for q in R[m][0]:
                    last = -9
                    for x, v, *_ in q[w]:
                        if v > L: c += x - last > .3; last = x
                if c / way <= false / sum(use): break
            lim.append(L)
        got = {1: [], -1: []}; room = {1: [], -1: []}
        for q in R[m][1]:
            k = q[5][0]; x = [a[0] for w in ((1, 3) if k > 0 else (2,)) for a in q[w] if a[1] > lim[w - 1] and (a[2] - 2.2) ** 2 + (a[3] - q[5][1]) ** 2 < (q[5][2] + .15) ** 2]
            left = q[4] - min(x) if x else -1; got[k].append(left >= STOP); room[k].append(left)
        lo = [g for g, q in zip(got[1], [q for q in R[m][1] if q[5][0] > 0]) if q[5][3] < .10]
        out.append((m, np.mean(got[1]), np.mean(lo), np.mean(got[-1]), np.median([v for v in room[1] + room[-1] if v > 0] or [0]), *lim))
        SAVE[m] = B[m], lim
    return sorted(out, key=lambda v: -(v[1] + v[3]))
def check():
    """Flat sand is read where the geometry says, a stone nearer, a hole farther; two sensors cover the width of the rover."""
    global KIND; was, KIND = KIND, dict(KIND, Luna=(2, 100, 3, 3, 0, 0, .2)); t = np.arange(50) / 100; z = np.zeros(50); q = {}
    for name, h in (('flat', 0), ('stone', .1), ('hole', -.1)):
        g = np.zeros((120, 250), np.float32); g[50:70, int((1 + AT + .30) / CELL):int((1 + AT + .56) / CELL)] = h; q[name] = np.median(read(S('Luna', 0, .24, 0, 30), g, t, z, (z, z, z), 1, np.random.default_rng(0))[0])
    KIND = was; assert abs(q['flat'] - .48) < .01 and q['stone'] < .47 < .49 < q['hole'], q
    assert .12 + .24 / math.tan(math.radians(30)) * math.sin(math.radians(18)) > HW
if __name__ == '__main__':
    check()
    ap = argparse.ArgumentParser(); ap.add_argument('--n', type=int, default=240); ap.add_argument('--sun', type=int, default=1); ap.add_argument('--relief', type=float, default=.010)
    ap.add_argument('--speed', type=float, default=.3); ap.add_argument('--false', type=float, default=.3); ap.add_argument('--only', default=''); ap.add_argument('--jobs', type=int, default=12); ap.add_argument('--save'); a = ap.parse_args()
    cv2.setNumThreads(1)
    with ProcessPoolExecutor(a.jobs) as ex:
        print(f'{"sun" if a.sun else "shade"}, relief {a.relief}, {a.speed} m/s, {a.n} things: stones found in time (those under 10 cm), holes found in time, m left when found, limits cm')
        for m, s, lo, ho, left, l1, l2, l3 in study([m for m in MOUNTS if a.only in m], a.n, a.sun, a.relief, a.speed, a.false, ex):
            print(f'{m:42s} stones {100 * s:3.0f} % ({100 * lo:3.0f})  holes {100 * ho:3.0f} %   {left:.2f} m   {100 * l1:.1f} / {100 * l2:.1f} / {100 * l3:.1f}')
        if a.save: import pickle; pickle.dump(SAVE, open(a.save, 'wb'))
