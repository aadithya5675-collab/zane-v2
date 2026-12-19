"""Frozen-frame bag replay for the escape planner (plan docs/PLAN_confined_planner_2026-12-19.md, test 1).
Rebuilds the local grid from a recorded run (scan + STM32 yaw + real pulses, like forward_avoid does) and, at every
moment the stop zone made the rover turn on the spot, prints what the old planner saw (gap? swing window) and the
move sequence the escape planner would choose there, with its search time.
  train/.venv/Scripts/python bench/escape_replay.py data/bags/run_20261218_002835
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages' / 'zane_drive'))
from zane_drive.avoid import decide, find_gap                    # noqa: E402
from zane_drive.escape import HeadingTabu, LocalGrid, plan_escape  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
EVERY = 0.0          # --every=N: also plan every N s wherever it is (e.g. stuck while driving)
cfg = yaml.safe_load(open(ROOT / 'packages/zane_drive/config/forward_avoid.yaml'))['forward_avoid']['ros__parameters']


def fmt(moves):
    out = []
    for m in moves:
        if m[0] == 'P':
            out.append(f'turn {math.degrees(m[1]):+.0f}')
        elif m[0] == 'F':
            out.append(f'fwd {m[1]:.2f}')
        else:
            out.append(f'rev {m[1]:.2f}' + (f' arc {math.degrees(m[2]):+.0f}' if m[2] else ''))
    return ' -> '.join(out)


def main(bag):
    path = next(Path(bag).glob('*.mcap'))
    laser = None
    grid, pose, last_t = LocalGrid(), [0.0, 0.0], None
    yaw = yaw_t = None
    speed, speed_t = 0.0, -1.0
    pivoting = False
    last_eval, t0 = -10.0, None
    n = 0
    with open(path, 'rb') as f:
        for _, ch, msg, ros in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages(
                topics=['/tf_static', '/stm/yaw', '/esc/pulse_us', '/scan']):
            t = msg.log_time * 1e-9
            t0 = t if t0 is None else t0
            if ch.topic == '/tf_static':
                for tr in ros.transforms:
                    if tr.child_frame_id.startswith('laser'):
                        q = tr.transform.rotation
                        laser = (tr.transform.translation.x, tr.transform.translation.y,
                                 math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
            elif ch.topic == '/stm/yaw':
                y = float(ros.data)
                yaw = y if yaw is None else yaw + (y - yaw + math.pi) % (2 * math.pi) - math.pi
                yaw_t = t
            elif ch.topic == '/esc/pulse_us' and len(ros.data) == 2:
                r_off, l_off = 1500 - ros.data[0], 1500 - ros.data[1]
                pivoting = r_off * l_off < 0
                speed = ((r_off + l_off) / 2 if r_off * l_off > 0 else 0.0) * cfg['mps_per_us']
                speed_t = t
            elif ch.topic == '/scan' and laser is not None and yaw is not None and t - yaw_t < 0.5:
                lx, ly, lyaw = laser
                r = np.asarray(ros.ranges, np.float32)
                a = ros.angle_min + np.arange(len(r)) * ros.angle_increment + lyaw
                ok = np.isfinite(r) & (r > ros.range_min) & (r < cfg['max_range'])
                pts = np.column_stack((lx + r[ok] * np.cos(a[ok]), ly + r[ok] * np.sin(a[ok])))
                sp = speed if t - speed_t < 0.5 else 0.0
                if last_t is not None:
                    dt = min(t - last_t, 0.5)
                    pose[0] += sp * dt * math.cos(yaw)
                    pose[1] += sp * dt * math.sin(yaw)
                last_t = t
                grid.update(t, (pose[0], pose[1], yaw), pts, (lx, ly))
                v, w, d = decide(pts, dict(cfg, reverse_enabled=False), 0)
                forced = EVERY and t - last_eval > EVERY
                if (forced or (v == 0.0 and w != 0.0 and not pivoting)) and t - last_eval > 1.5:
                    last_eval = t
                    gaps = find_gap(pts, cfg)
                    window = math.degrees(sum(rr for _, rr in gaps.values()))
                    g = {k: (None if gg is None else round(math.degrees(gg))) for k, (gg, _) in gaps.items()}
                    tabu = HeadingTabu()
                    tabu.mark(t, yaw, tuple(pose))
                    c0 = time.perf_counter()
                    moves, margin = plan_escape(grid, (pose[0], pose[1], yaw), d, tabu, t)
                    ms = (time.perf_counter() - c0) * 1e3
                    n += 1
                    print(f't={t - t0:6.1f}s  gap L {g[1]} R {g[-1]}  window {window:4.0f}  ->  '
                          + (f'{fmt(moves)}  (margin {margin * 100:.1f} cm, {ms:.0f} ms)' if moves else
                             f'no plan ({ms:.0f} ms)'))
    print(f'{n} stop-zone moments')


if __name__ == '__main__':
    for a in sys.argv[1:]:
        if a.startswith('--every='):
            EVERY = float(a[8:])
    for b in [a for a in sys.argv[1:] if not a.startswith('--')]:
        print('==', b)
        main(b)
