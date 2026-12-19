"""Per-drive distances (bench only): finds each straight drive in a rover bag from the ESC pulses and prints, for every
odometry source, the distance from the drive's start to 3 s after it stopped, next to the tape measurements.
  train/.venv/Scripts/python bench/lidar_odom/runs.py <rover_bag_dir> <replay_out_dir> [tape_m ...]"""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
import analyse as A  # noqa: E402


def drives(pul):
    """(start, end) of each straight drive (forward or reverse): both sides same direction >= 80 us for >= 1 s, gaps < 1 s merged."""
    fwd = np.where(pul[:, 1] * pul[:, 2] > 0, (pul[:, 1] + pul[:, 2]) / 2, 0.0)
    on = np.abs(fwd) >= A.MIN_US
    out = []
    for t, o in zip(pul[:, 0], on):
        if o:
            if out and t - out[-1][1] < 1.0:
                out[-1][1] = t
            else:
                out.append([t, t])
    return [(a, b) for a, b in out if b - a >= 1.0]


def main(rover_bag, replay_dir, tapes):
    rov = A.read(rover_bag, ['/esc/pulse_us', '/odom_rf2o'])
    R = Path(replay_dir)
    rep = A.read(R / 'replay', ['/tracked_pose', '/odom_csm', '/odom_icp']) if (R / 'replay').exists() else {}
    if (R / 'replay_mola').exists():
        rep.update(A.read(R / 'replay_mola', ['/lidar_odometry/pose']))
    data = {'/odom_rf2o': rov['/odom_rf2o'], **rep}
    pul = np.array([(t, 1500 - r.data[0], 1500 - r.data[1]) for t, r in rov['/esc/pulse_us']])
    ds = drives(pul)
    t0 = pul[0, 0]
    print(f'{len(ds)} drives: ' + ', '.join(f'{a - t0:.0f}-{b - t0:.0f} s' for a, b in ds))
    head = f'{"source":22s}' + ''.join(f'  drive{i + 1:d} m' for i in range(len(ds))) + ('  first->last' if len(ds) > 1 else '')
    if tapes:
        head += '   error vs tape'
    print(head)
    if tapes:
        print(f'{"TAPE":22s}' + ''.join(f'{x:10.3f}' for x in tapes))
    for topic, label in A.CANDIDATES.items():
        msgs = data.get(topic, [])
        if len(msgs) < 5:
            continue
        a = np.array([(t, *A.pose_of(r)) for t, r in msgs])
        a = a[np.argsort(a[:, 0])]
        vals = []
        for s, e in ds:
            x0, y0 = np.interp(s - 0.3, a[:, 0], a[:, 1]), np.interp(s - 0.3, a[:, 0], a[:, 2])
            x1, y1 = np.interp(e + 3.0, a[:, 0], a[:, 1]), np.interp(e + 3.0, a[:, 0], a[:, 2])
            vals.append(math.hypot(x1 - x0, y1 - y0))
        if len(ds) > 1:   # start of the first drive to the end of the last: 0 if it came back to where it began
            s0, e9 = ds[0][0] - 0.3, ds[-1][1] + 3.0
            vals.append(math.hypot(*(np.interp(e9, a[:, 0], a[:, i]) - np.interp(s0, a[:, 0], a[:, i]) for i in (1, 2))))
        line = f'{label:22s}' + ''.join(f'{v:10.3f}' for v in vals)
        if tapes:
            line += '   ' + '  '.join(f'{(v - t) / t * 100:+5.1f}%' for v, t in zip(vals, tapes))  # zip stops before first->last
        print(line)
    # the pulses, for reference
    vals = []
    for s, e in ds:
        m = (pul[:, 0] >= s - 0.3) & (pul[:, 0] <= e + 3.0)
        p = pul[m]
        fwd = np.where(p[:, 1] * p[:, 2] > 0, (p[:, 1] + p[:, 2]) / 2, 0.0)
        fwd[np.abs(fwd) < A.MIN_US] = 0
        vals.append(float(np.sum(np.abs(fwd[1:]) * A.MPS_PER_US * np.diff(p[:, 0]))))
    print(f'{"pulses (no slip)":22s}' + ''.join(f'{v:10.3f}' for v in vals))


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], [float(x) for x in sys.argv[3:]])
