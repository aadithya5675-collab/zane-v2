"""Round which point does the rover turn on the spot? Measure it again when its weight has changed (pivot_x in forward_avoid_arena.yaml, now -0.12):
  python bench/turn_centre.py bags/run_... [...]      any runs with turns on the spot and a few things round it; without bags: self-check
Over all turns: shift of base_link = (I - R(turned)) C, least squares for C. The shift comes from gyro_odom and, without any odometry, from laying the
scan after a turn on the one before it."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
FRONT, SIDE = 0.31, 0.24                                                   # front corners, base_link


def match(p, q, a):
    """Shift (in the frame before the turn) that lays scan q, turned by a, on scan p: coarse to fine, up to 0.6 m; and how well it fits (m)."""
    c, s = math.cos(a), math.sin(a)
    q, p, best, (mx, my), w, step = (q @ np.array([[c, s], [-s, c]]))[::3], p[::2], (9.0, 0.0, 0.0), (0.0, 0.0), 0.6, 0.06
    while step > 0.008:
        for x in np.arange(mx - w, mx + w + 1e-6, step):
            for y in np.arange(my - w, my + w + 1e-6, step):
                d = np.hypot(*((q + (x, y))[:, None] - p[None]).transpose(2, 0, 1)).min(1)
                best = min(best, (float(np.minimum(d, 0.12).mean()), x, y))
        (mx, my), w, step = best[1:], step, step / 3
    return best


def fit(turned, shift):
    """-> C (m ahead, m left of base_link), what is left over of every shift. Turns that slid count less."""
    A = np.array([r for a in turned for r in ((1 - math.cos(a), math.sin(a)), (-math.sin(a), 1 - math.cos(a)))])
    B, w = np.asarray(shift, float).ravel(), np.ones(2 * len(turned))
    for _ in range(20):
        C = np.linalg.lstsq(A * w[:, None], B * w, rcond=None)[0]
        left = np.hypot(*(B - A @ C).reshape(-1, 2).T)
        w = np.repeat(1 / np.sqrt(np.maximum(left, 0.02)), 2)
    return C, left


def turns(bag):
    """Turns on the spot of more than 29 deg: rows of rad, shift by gyro_odom, shift scan on scan (nan: does not fit)."""
    from gyro_odom_replay import read
    from zane_drive.gyro_odom import GyroOdom
    S, t, yaw, us, dt = read(bag)
    o, out, k = GyroOdom(), [], 1
    X = np.array([o.update(p, a, u, d) for (_, p), a, u, d in zip(S, yaw, us, dt)])
    on = [us[i] == 0 and abs(yaw[min(i + 2, len(t) - 1)] - yaw[max(i - 1, 0)]) > 0.01 for i in range(len(t))]
    while k < len(t):
        i = k
        while k < len(t) and on[k]:
            k += 1
        if k > i:
            a0, b = max(i - 1, 0), min(k + 1, len(t) - 1)
            a, h, d = yaw[b] - yaw[a0], yaw[a0], X[b, :2] - X[a0, :2]
            if abs(a) > 0.5 and (us[a0:b + 1] == 0).all():
                v, x, y = match(S[a0][1], S[b][1], a) if min(len(S[a0][1]), len(S[b][1])) > 60 else (9, 0, 0)
                out.append((a, d[0] * math.cos(h) + d[1] * math.sin(h), d[1] * math.cos(h) - d[0] * math.sin(h),
                            *((x, y) if v < 0.075 and math.hypot(x, y) < 0.58 else (math.nan, math.nan))))
        k += 1
    return out


if __name__ == '__main__':
    if len(sys.argv) < 2:
        rng = np.random.default_rng(1)
        a = rng.uniform(0.5, 3, 30) * rng.choice((-1, 1), 30)
        d = np.array([((1 - math.cos(q)) * -0.2 + math.sin(q) * 0.03, -math.sin(q) * -0.2 + (1 - math.cos(q)) * 0.03) for q in a]) + rng.normal(0, 0.01, (30, 2))
        d[:3] += 0.2                                                       # three that slid
        assert np.abs(fit(a, d)[0] - (-0.2, 0.03)).max() < 0.01
        p = rng.uniform(-3, 3, (200, 2))
        c, s = math.cos(1.0), math.sin(1.0)
        assert np.abs(np.array(match(p, (p - (0.1, -0.15)) @ np.array([[c, -s], [s, c]]), 1.0)[1:]) - (0.1, -0.15)).max() < 0.02
        print('ok')
    else:
        R = np.array([r for b in sys.argv[1:] for r in turns(b)]).reshape(-1, 5)
        print(f'{len(R)} turns on the spot of more than 29 deg')
        for name, c in (('gyro_odom', 1), ('scan on scan', 3)):
            r = R[np.isfinite(R[:, c])]
            if len(r) < 4:
                print(f'{name:>13}: too few turns ({len(r)})')
                continue
            C, left = fit(r[:, 0], r[:, c:c + 2])
            print(f'{name:>13}: {len(r)} turns, round a point {C[0]:+.2f} m ahead, {C[1]:+.2f} m left of base_link (left over {100 * np.median(left):.1f} cm); '
                  f'the front corners swing {math.hypot(FRONT - C[0], SIDE + abs(C[1])):.2f} m')
