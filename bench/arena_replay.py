"""Recorded runs through the decision step of forward_avoid (avoid.decide + memory): how often would it have stopped for nothing, and
how often would it have missed something that really stood there? The recording itself says what is real (2026-12-23):
  real   seen again at the same place (12 cm) from at least 3 other scans, taken 25 cm or more away within 8 s, and more often than looked through
  false  from other positions the beams went straight through that place: the rocking scan plane had touched the sand
  python bench/arena_replay.py bags/run_20261222_17* [name:param=value,...]     ('now:' = forward_avoid_arena.yaml, 'floor:file=none')
  WHEN=1 also prints when each false stop happened."""
import glob
import math
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'packages' / 'zane_drive'), str(ROOT / 'bench')]
from gyro_odom_replay import read  # noqa: E402
from zane_drive.avoid import _strip, decide  # noqa: E402
from zane_drive.gyro_odom import GyroOdom  # noqa: E402
from zane_drive.memory import ObstacleMemory  # noqa: E402
from zane_drive.world_memory import WorldMemory  # noqa: E402

CELL, N = 0.08, 320                                     # truth map, 25.6 m
CONF = ROOT / 'packages' / 'zane_drive' / 'config'


def settings(ps):
    c = yaml.safe_load(open(CONF / 'forward_avoid.yaml', encoding='utf-8'))['forward_avoid']['ros__parameters']
    if ps.pop('file', 'arena') != 'none':
        c.update(yaml.safe_load(open(CONF / 'forward_avoid_arena.yaml', encoding='utf-8'))['forward_avoid']['ros__parameters'])
    c.update({k: yaml.safe_load(v) for k, v in ps.items()})
    return c


def truth(S, X):
    """-> per scan the label of its points (1 real, -1 false, 0 not looked at again) and the real cells known around that time."""
    n = len(S)
    hit, free = np.zeros((n, N * N), bool), np.zeros((n, N * N), bool)
    W, C = [], []

    def cell(q):
        i = np.floor(q / CELL).astype(int) + N // 2
        ok = ((i >= 1) & (i < N - 1)).all(-1)
        return np.where(ok, i[..., 0] * N + i[..., 1], 0)
    for k, ((_, p), (x, y, h)) in enumerate(zip(S, X)):
        c, s = math.cos(h), math.sin(h)
        w = np.column_stack((x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]))
        j = cell(w)
        for d in (-N - 1, -N, -N + 1, -1, 0, 1, N - 1, N, N + 1):
            hit[k, np.clip(j + d, 0, N * N - 1)] = True
        o = np.array([x - s * 0.053, y + c * 0.053])
        v = w - o
        r = np.hypot(*v.T)
        a = np.arange(0.4, 4.0, 0.05)[None] / np.maximum(r, 1e-3)[:, None]
        q = o + v[:, None] * a[..., None]
        free[k, cell(q[a * r[:, None] < r[:, None] - 0.35])] = True
        W.append(w), C.append(j)
    hit[:, 0] = free[:, 0] = False
    free &= ~hit
    t = np.array([s[0] for s in S])
    lab, real = [], []
    for k in range(n):
        near = np.flatnonzero(np.abs(t - t[k]) < 8.0)
        other = near[np.hypot(X[near, 0] - X[k, 0], X[near, 1] - X[k, 1]) > 0.25]          # turning on a slope shows the same sand again
        up, thru = hit[np.ix_(other, C[k])].sum(0), free[np.ix_(other, C[k])].sum(0)
        lab.append(np.where((up >= 3) & (up >= 0.7 * thru), 1, np.where((thru >= 3) & (up < 0.35 * thru), -1, 0)))
    # what really stands within reach at time k: real points of the scans around it
    for k in range(n):
        near = [i for i in range(max(0, k - 40), min(n, k + 40)) if i % 2 == 0]
        q = np.vstack([W[i][lab[i] == 1] for i in near] or [np.zeros((0, 2))])
        x, y, h = X[k]
        d = q - (x, y)
        c, s = math.cos(h), math.sin(h)
        real.append(np.column_stack((c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1])))
    return lab, real


def one(args):
    bag, variants = args
    S, t, yaw, us, dt = read(bag)
    # the walls only to know what was real there, never to drive by
    X, Z = (np.array([o.update(p, a, u, d) for (_, p), a, u, d in zip(S, yaw, us, dt)]) for o in (GyroOdom(), GyroOdom(walls=True)))
    lab, real = truth(S, Z)
    out = {}
    for name, ps in variants:
        c = settings(dict(ps))
        mem = ObstacleMemory(c, c['memory_age_s'], c['memory_range']) if c['memory'] else None
        wm = WorldMemory(max_range=c['wm_range'], confirm_s=c['wm_confirm_s'], confirm_hits=c['wm_confirm_hits'], keep_s=c['wm_keep_s'],
                         see_through=c['wm_see_through'], close_m=c.get('wm_close_m', 0.15), moved_m=c.get('wm_moved_m', 0.0)) if c['world_memory'] else None
        R = dict(drive=0.0, slow=0.0, false=0, unsure=0, stop=0, real=0, missed=0, curve=0, when=[])
        last, was = -9.0, False
        for k, (_, p) in enumerate(S):
            near = np.hypot(p[:, 0], p[:, 1]) < c['max_range']
            q, l = p[near], lab[k][near]
            use = q
            if mem is not None:
                dx = 0.0 if k == 0 else (X[k, 0] - X[k - 1, 0]) * math.cos(yaw[k]) + (X[k, 1] - X[k - 1, 1]) * math.sin(yaw[k])
                old = mem.update(t[k], q, 0.0 if k == 0 else yaw[k] - yaw[k - 1], dx)
                use = np.vstack((q, old))
            if wm is not None:
                use = np.vstack((use, wm.update(t[k], tuple(X[k]), q, (c['back_x'], c['front_x'], c['half_width'], 0.05))))
            if us[k] < 80:                               # standing or turning: not a decision to drive on
                was = False
                continue
            R['drive'] += dt[k]
            stop_x = c['front_x'] + c['stop_distance']
            v, w, turn = decide(use, c, 0)
            there = real[k][_strip(real[k], c, stop_x + 0.15)] if len(real[k]) else real[k]
            must = len(real[k]) and (_strip(real[k], c, stop_x - 0.05) & (np.abs(real[k][:, 1]) < 0.19)).sum() >= 4       # clearly in the way
            stops = turn != 0 or v <= 0
            R['stop'] += dt[k] * stops
            if stops and not len(there):
                here = _strip(q, c, stop_x)
                kind = 'false' if not here.any() or (l[here] < 0).any() or not (l[here] == 0).any() else 'unsure'
                if t[k] - last > 1.0 or not was:
                    R[kind] += 1
                    R['when'].append(f'{t[k] - t[0]:.1f}{"" if kind == "false" else "?"}')
                last = t[k]
            was = stops and not len(there)
            R['curve'] += dt[k] * (w != 0 and not stops and not (_strip(real[k], c, stop_x + c['steer_distance'] + 0.15).any() if len(real[k]) else False))
            slow = c['front_x'] + c['slow_distance']
            R['slow'] += dt[k] * (not stops and _strip(use, c, slow).any() and not (len(real[k]) and _strip(real[k], c, slow + 0.15).any()))
            R['real'] += dt[k] * bool(must)
            R['missed'] += dt[k] * bool(must and not stops)
        out[name] = R
    seen = np.concatenate([l[(np.hypot(p[:, 0], p[:, 1]) < 3) & (u >= 80)] for (_, p), l, u in zip(S, lab, us)] or [np.zeros(0)])
    return os.path.basename(bag), out, (float((seen < 0).mean()), float((seen > 0).mean())) if len(seen) else (0.0, 0.0)


if __name__ == '__main__':
    bags = sorted(b for a in sys.argv[1:] if ':' not in a[2:] for b in glob.glob(a) if os.path.isdir(b) and glob.glob(b + '/*.mcap') + glob.glob(b + '/*.db3'))
    V = []
    for v in [a for a in sys.argv[1:] if ':' in a[2:]] or ['now:']:
        name, _, ps = v.partition(':')
        V.append((name, dict(p.split('=') for p in ps.split(',') if p)))
    with ProcessPoolExecutor(int(os.environ.get('JOBS', 6))) as ex:
        res = list(ex.map(one, [(b, V) for b in bags]))
    print(f'{len(bags)} recordings; points < 3 m while driving: {100 * np.mean([s[0] for *_, s in res]):.1f} % false, {100 * np.mean([s[1] for *_, s in res]):.0f} % real')
    print('setting: min driven | stops for nothing (+ not sure), per min | curves for nothing, s per min | slowed down for nothing, s per min | something real in the stop zone: s, not stopped for')
    for name, _ in V:
        T = {k: sum(o[name][k] for _, o, _ in res) for k in ('drive', 'slow', 'false', 'unsure', 'curve', 'real', 'missed', 'stop')}
        m = max(T['drive'] / 60, 1e-6)
        print(f'{name:>14}: {m:4.1f} | {T["false"]:3d} (+{T["unsure"]}), {T["false"] / m:4.1f} | {T["curve"] / m:4.1f} | {T["slow"] / m:4.1f} | {T["real"]:5.1f} s, {100 * T["missed"] / max(T["real"], 1e-6):4.1f} %')
        if os.environ.get('WHEN'):
            for b, o, _ in res:
                if o[name]['when']:
                    print(f'      {b[-6:]}: ' + ' '.join(o[name]['when']))
