"""Replay bags through zane_drive.gyro_odom: distance, biggest step, scan fit while moving, gyro-fault flag, ms per scan.
  python bench/gyro_odom_replay.py bags/run_... [...]"""
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages' / 'zane_drive'))
from zane_drive.gyro_odom import GyroOdom, heading_at          # noqa: E402

LY, LYAW, K = 0.053, -0.583, 0.00197               # lidar mount 2026-12-21, m/s per us


def read(bag):
    """-> scans [(t, points in base_link)], t, yaw, power in us and seconds per scan, all as the node has it when the scan arrives."""
    S, Y, P = [], [], []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as r:
        for c, t, raw in r.messages(connections=[c for c in r.connections if c.topic in ('/scan', '/stm/yaw', '/esc/pulse_us')]):
            m, t = r.deserialize(raw, c.msgtype), t * 1e-9
            if c.topic == '/scan':
                a = np.asarray(m.ranges, float)
                th = m.angle_min + np.arange(len(a)) * m.angle_increment + LYAW
                k = np.isfinite(a) & (a > .3) & (a < 8)
                S.append((t, np.column_stack((a[k] * np.cos(th[k]), LY + a[k] * np.sin(th[k])))))
            elif c.topic == '/stm/yaw':
                Y.append((t, m.data))
            else:
                x, y = 1500 - m.data[0], 1500 - m.data[1]
                f = (x + y) / 2 if x * y > 0 else 0
                P.append((t, f if abs(f) >= 80 else 0))
    Y, P, t = np.array(Y), np.array(P), np.array([s[0] for s in S])
    Y[:, 1] = np.unwrap(Y[:, 1])
    k = np.maximum(np.searchsorted(Y[:, 0], t, 'right'), 2)
    yaw = np.array([heading_at(Y[max(i - 20, 0):i], ti - 0.037) for i, ti in zip(k, t)])
    j = np.clip(np.searchsorted(P[:, 0], t) - 1, 0, len(P) - 1)
    us = np.array([max(P[a:b + 1, 1], key=abs) for a, b in zip(np.concatenate((j[:1], j[:-1])), j)])        # the strongest since the scan before
    return S, t, yaw, us, np.clip(np.diff(t, prepend=t[0] - .077), .02, .3)


def one(bag):
    S, t, yaw, us, dt = read(bag)
    ds = us * K * dt
    o, X, contra, fault, tm = GyroOdom(), [], 0, None, []
    for i, (_, p) in enumerate(S):
        t0 = time.perf_counter()
        X.append(o.update(p, yaw[i], us[i], dt[i]))
        tm.append(time.perf_counter() - t0)
        contra = max(contra, o.contra)
        if o.fault and fault is None:
            fault = t[i] - t[0]
    X = np.array(X)
    st = np.hypot(*np.diff(X[:, :2], axis=0).T)
    pivot = (ds[1:] == 0) & (np.abs(np.diff(yaw)) > .01)
    A = [np.column_stack((math.cos(h) * p[:, 0] - math.sin(h) * p[:, 1] + x, math.sin(h) * p[:, 0] + math.cos(h) * p[:, 1] + y))
         for (x, y, h), (_, p) in zip(X, S)]
    E = []
    for i in range(30, len(t), 8):
        old = [A[j][::2] for j in range(0, i, 4) if 2 < t[i] - t[j] < 8]
        if old and len(A[i]) > 20 and abs(ds[max(0, i - 6):i + 6]).sum() > .05:
            q, m = A[i][::2], np.vstack(old)
            E.append(np.sqrt(((q[:, None] - m[None]) ** 2).sum(2).min(1)))
    stall = ''
    if '170720' in bag:
        i, j = np.searchsorted(t - t[0], [14.8, 21.2])
        stall = f' | stall (truth ~0) {np.hypot(*(X[j, :2] - X[i, :2])):.2f} m'
    return (f'{bag[-6:]} pulses {np.abs(ds).sum():5.1f} m, path {st.sum():5.1f} m (in pivots {st[pivot].sum():.1f}), max step '
            f'{100 * st.max():3.0f} cm, fit {100 * np.median(np.concatenate(E)) if E else math.nan:4.1f} cm, gyro contradicted '
            f'{contra} times in a row, fault {"no" if fault is None else f"at {fault:.1f} s"}, {1000 * np.median(tm):.0f} ms/scan{stall}')


if __name__ == '__main__':
    with ProcessPoolExecutor(6) as p:
        for line in p.map(one, sys.argv[1:]):
            print(line, flush=True)
