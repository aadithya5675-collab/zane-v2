"""Compare lidar odometry candidates replayed on a rover bag (bench only).
  train/.venv/Scripts/python bench/lidar_odom/analyse.py <rover_bag_dir> <replay_out_dir>
Reads the rover bag (pulses, STM32 yaw, live rf2o) and the replay bag (candidate outputs), and prints per candidate:
- creep while the rover stood still (ESC pulses at 1500 for >= 3 s): path length and net displacement per minute
- path length while driving vs the distance from the pulses (0.00197 m/s per us, offsets < 80 us = 0); no ground
  truth in these bags, so this only shows consistency, not accuracy
- jumps (> 0.30 m in one 0.5 s sample, faster than the rover drives), heading difference vs the STM32 yaw
Writes trajectories.png in the replay dir."""
import math
import sys
from pathlib import Path

import numpy as np
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

MPS_PER_US, MIN_US = 0.00197, 80.0
CANDIDATES = {   # topic -> label
    '/odom_rf2o': 'rf2o (live run)',
    '/tracked_pose': 'cartographer',
    '/odom_csm': 'pl-icp scan matcher',
    '/odom_icp': 'yalio',
    '/lidar_odometry/pose': 'mola',
}


class _P:      # pose from a TUM line, shaped like a PoseStamped for pose_of()
    def __init__(self, v):
        class O: pass
        self.pose = O(); self.pose.position = O(); self.pose.orientation = O()
        self.pose.position.x, self.pose.position.y = v[1], v[2]
        self.pose.orientation.x, self.pose.orientation.y, self.pose.orientation.z, self.pose.orientation.w = v[4:8]


def read(path, topics):
    out = {t: [] for t in topics}
    for f in sorted(Path(path).glob('*.mcap')):
        with open(f, 'rb') as fh:
            for _, ch, msg, r in make_reader(fh, decoder_factories=[DecoderFactory()]).iter_decoded_messages(topics=list(topics)):
                h = getattr(r, 'header', None)   # replayed outputs carry the original run's time in their stamp
                t = h.stamp.sec + h.stamp.nanosec * 1e-9 if h is not None and h.stamp.sec else msg.log_time * 1e-9
                out[ch.topic].append((t, r))
    return out


def pose_of(r):
    p = r.pose.pose if hasattr(r, 'pose') and hasattr(r.pose, 'pose') else r.pose
    q = p.orientation
    return p.position.x, p.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main(rover_bag, replay_dir):
    rov = read(rover_bag, ['/esc/pulse_us', '/stm/yaw', '/odom_rf2o'])
    rep = read(replay_dir if not list(Path(replay_dir).glob('replay')) else Path(replay_dir) / 'replay',
               [t for t in CANDIDATES if t.startswith('/') and t != '/odom_rf2o'])
    mo = Path(replay_dir) / 'replay_mola'
    if mo.exists():
        rep.update({k: v for k, v in read(mo, ['/lidar_odometry/pose']).items() if v})
    cpu = Path(replay_dir) / 'cpu.txt'
    pul = np.array([(t, 1500 - r.data[0], 1500 - r.data[1]) for t, r in rov['/esc/pulse_us']])
    t0 = pul[0, 0]
    # forward speed from the pulses (pivot = no travel), and 'standing still' = both at 1500
    fwd = np.where(pul[:, 1] * pul[:, 2] > 0, (pul[:, 1] + pul[:, 2]) / 2, 0.0)
    fwd[np.abs(fwd) < MIN_US] = 0.0
    still = (pul[:, 1] == 0) & (pul[:, 2] == 0)
    # still segments >= 3 s (trim 0.5 s each end for coasting)
    segs, start = [], None
    for i, s in enumerate(still):
        if s and start is None:
            start = pul[i, 0]
        if (not s or i == len(still) - 1) and start is not None:
            end = pul[i, 0]
            if end - start >= 3.0:
                segs.append((start + 0.5, end - 0.5))
            start = None
    dt = np.diff(pul[:, 0], prepend=pul[0, 0])
    pulse_dist = float(np.sum(np.abs(fwd) * MPS_PER_US * dt))
    yaw = np.array([(t, r.data) for t, r in rov['/stm/yaw']])
    still_time = sum(b - a for a, b in segs)
    print(f'rover bag {Path(rover_bag).name}: {pul[-1, 0] - t0:.0f} s, standing still {still_time:.0f} s in {len(segs)} '
          f'segments, pulse distance {pulse_dist:.2f} m (forward+reverse, slip ignored)\n')
    data = {'/odom_rf2o': rov['/odom_rf2o'], **rep}
    print('(all candidates sampled every 0.5 s; "poses" = samples)')
    print(f'{"candidate":22s} {"poses":>6s} {"path m":>7s} {"vs pulses":>9s} {"creep path cm/min":>17s} '
          f'{"creep net cm/min":>16s} {"jumps":>10s} {"yaw diff deg (med/max)":>22s}')
    traj = {}
    for topic, label in CANDIDATES.items():
        msgs = data.get(topic, [])
        if len(msgs) < 5:
            print(f'{label:22s} {"no output":>6s}')
            continue
        a = np.array([(t, *pose_of(r)) for t, r in msgs])
        a = a[np.argsort(a[:, 0])]
        # sample every 0.5 s so a node publishing 100 extrapolated poses/s and one publishing per scan compare fairly
        ts = np.arange(a[0, 0], a[-1, 0], 0.5)
        a = np.column_stack((ts, np.interp(ts, a[:, 0], a[:, 1]), np.interp(ts, a[:, 0], a[:, 2]),
                             np.interp(ts, a[:, 0], np.unwrap(a[:, 3]))))
        traj[label] = a
        step = np.hypot(np.diff(a[:, 1]), np.diff(a[:, 2]))
        path = float(step.sum())
        creep_path = creep_net = 0.0
        for s0, s1 in segs:
            m = (a[:, 0] >= s0) & (a[:, 0] <= s1)
            if m.sum() >= 2:
                b = a[m]
                creep_path += float(np.hypot(np.diff(b[:, 1]), np.diff(b[:, 2])).sum())
                creep_net += float(math.hypot(b[-1, 1] - b[0, 1], b[-1, 2] - b[0, 2]))
        per_min = 60.0 / still_time if still_time else 0.0
        # heading vs STM32 yaw: compare heading changes (both start at arbitrary zero)
        yi = np.interp(a[:, 0], yaw[:, 0], np.unwrap(yaw[:, 1]))
        d = np.unwrap(a[:, 3]) - yi
        d = np.degrees(d - d[0])
        print(f'{label:22s} {len(a):6d} {path:7.2f} {path / pulse_dist * 100 if pulse_dist else 0:8.0f}% '
              f'{creep_path * 100 * per_min:17.1f} {creep_net * 100 * per_min:16.1f} {int((step > 0.30).sum()):10d} '
              f'{np.median(np.abs(d)):10.1f} / {np.max(np.abs(d)):5.1f}')
    if cpu.exists():
        extra = Path(replay_dir) / 'cpu_mola.txt'
        print('\nCPU seconds over the replay (laptop, not the Pi):\n' + cpu.read_text()
              + (extra.read_text() if extra.exists() else ''))
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(8, 8))
        for label, a in traj.items():
            x, y = a[:, 1] - a[0, 1], a[:, 2] - a[0, 2]
            c, s = math.cos(-a[0, 3]), math.sin(-a[0, 3])      # each starts at the origin facing +x
            ax.plot(c * x - s * y, s * x + c * y, label=label)
        ax.set_aspect('equal'); ax.grid(True); ax.legend(); ax.set_xlabel('m'); ax.set_ylabel('m')
        ax.set_title(f'{Path(rover_bag).name}: start at origin facing +x')
        fig.savefig(Path(replay_dir) / 'trajectories.png', dpi=110)
        print(f'\nplot: {Path(replay_dir) / "trajectories.png"}')
    except ImportError:
        print('\n(matplotlib not installed: no plot)')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
