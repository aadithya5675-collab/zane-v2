"""How well the camera measures the way driven (zane_drive/cam_odom.py): replays the pictures of a run and compares with the lidar's track, where that is good (room).
  python bench/cam_odom_replay.py <bag> <folder with the run's pictures, named by time in ns> [late=0.0] [walls=1] [shadow=1] [setting=value ...]
late: s the names are behind the picture (record_frames.py 0.1, camera_hazards 0). shadow: a shadow that goes along with the rover is painted in."""
import glob
import math
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1] / 'packages' / 'zane_drive'), str(Path(__file__).resolve().parent)]
from gyro_odom_replay import read                               # noqa: E402
from zane_drive.cam_odom import CamOdom                         # noqa: E402
from zane_drive.gyro_odom import GyroOdom                       # noqa: E402


def track(bag, walls=True):
    """Time, x, y, yaw of every scan as the lidar and the gyro have it."""
    S, t, yaw, us, dt = read(bag)
    o = GyroOdom(walls=walls)
    X = np.array([o.update(p, y, u, d) for (_, p), y, u, d in zip(S, yaw, us, dt)])
    return t - 0.037, X[:, 0], X[:, 1], yaw


def pictures(folder, late=0.0):
    f = [q for q in sorted(glob.glob(os.path.join(folder, '*.jpg'))) if not q.endswith('_ov.jpg')]
    return f, np.array([int(os.path.basename(q)[:-4]) for q in f]) * 1e-9 - late


def replay(tr, f, at, shadow=False, **how):
    """-> rows t0, t1, camera's dx, dy, the lidar's dx, dy, yaw turned; ms per picture; pictures that gave nothing"""
    t, x, y, yaw = tr
    o, out, ms, lost = CamOdom(**how), [], [], []
    for q, tq in zip(f, at):
        if not t[0] < tq < t[-1]:
            continue
        g = cv2.imread(q, cv2.IMREAD_REDUCED_GRAYSCALE_2)
        if g.shape != (432, 768):
            continue
        if shadow:                                              # its own, the sun behind it: 1 m wide, 1.3 m ahead of the lens, sharp edge
            g[int(226 + 491 * .24 / 1.3):, 384 - 200:384 + 200] = (g[int(226 + 491 * .24 / 1.3):, 384 - 200:384 + 200] * 0.4).astype(np.uint8)
        a = time.process_time()
        w = o.update(tq, g, float(np.interp(tq, t, yaw)))
        ms.append(1000 * (time.process_time() - a))
        if w is None:
            lost.append(o.why)
            continue
        a, b = (np.array([np.interp(v, t, x), np.interp(v, t, y)]) for v in w[:2])
        out.append((*w, *(b - a), float(np.interp(w[1], t, yaw) - np.interp(w[0], t, yaw)), o.ref[0] == w[1]))
    return np.array(out).reshape(-1, 8), np.array(ms), lost


def report(name, R, ms, lost):
    if not len(R):
        return print(f'{name}: nothing measured, {lost[:3]}')
    far, straight = np.hypot(R[:, 4], R[:, 5]) > 0.05, np.abs(R[:, 6]) < 0.05
    e = np.hypot(*(R[:, 2:4] - R[:, 4:6]).T)
    C = R[R[:, 7] > 0]                                          # the pieces that follow on each other
    total, true = C[:, 2:4].sum(0), C[:, 4:6].sum(0)
    way, lid = np.hypot(*C[:, 2:4].T).sum(), np.hypot(*C[:, 4:6].T).sum()
    k = far & straight
    q = (R[k, 2:4] * R[k, 4:6]).sum() / (R[k, 4:6] ** 2).sum() if k.any() else math.nan
    print(f'{name:22s} {len(R):4d} measured, {len([v for v in lost if v != "new start"]):3d} not | one step off {100 * np.median(e):4.1f} cm (90 % {100 * np.percentile(e, 90):4.1f}) | driving straight: camera/lidar {q:.3f} '
          f'({k.sum()} steps) | way {way:5.2f} m, lidar {lid:5.2f} | end to end {100 * np.hypot(*(total - true)):5.1f} cm apart | {np.mean(ms):.0f} ms per picture')


if __name__ == '__main__':
    kv = dict(v.split('=') for v in sys.argv[3:])
    walls, late, dark = bool(int(kv.pop('walls', 1))), float(kv.pop('late', 0)), bool(int(kv.pop('shadow', 0)))
    cv2.setNumThreads(1)
    report(sys.argv[1][-15:], *replay(track(sys.argv[1], walls), *pictures(sys.argv[2], late), dark, **{k: float(v) for k, v in kv.items()}))
