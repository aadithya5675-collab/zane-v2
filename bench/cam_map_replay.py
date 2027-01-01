"""A recorded run through the rover's own camera program, without ROS or camera: every picture of bags/frames_<day>/<run> goes through
CameraHazards._step at its place on the path gyro_odom finds in the bag. Shows what the map would have looked like on the rover.
  train/.venv/Scripts/python bench/cam_map_replay.py train/out/depth_opt/x_mm.onnx run_20261222_174203 [...] [name=value ...]
-> train/out/map_replay/<run>/: map.png, map.json, sheet.jpg (every 4th picture with what was found), and the node's own files"""
import builtins
import io
import json
import queue
import sys
import threading
from pathlib import Path
from types import ModuleType
from types import SimpleNamespace as NS

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'packages' / 'zane_drive'), str(ROOT / 'bench')]
clock, over, said, saving, loaded = [0.0], {}, {}, [], {}


class Node:                                              # as much of rclpy as the node uses
    def __init__(self, name):
        self.p, log = {}, lambda m, **k: said.setdefault('log', []).append(f'{clock[0] % 1000:7.2f} {m}')
        self.log = NS(info=log, warn=log, error=log)

    def declare_parameter(self, k, v):
        self.p[k] = ([float(q) for q in over[k].split(',')] if isinstance(v, list) else type(v)(over[k])) if k in over else v

    def get_parameter(self, k):
        return NS(value=self.p[k])

    def create_publisher(self, _, name, q):
        return NS(publish=lambda m: said.__setitem__(name, m.data))

    def create_subscription(self, *a):
        pass

    create_timer = create_subscription

    def get_logger(self):
        return self.log


def stand_ins():
    msg = lambda **k: NS(**k)
    for name, has in {'rclpy': {'ok': lambda: bool(saving) and saving.pop()}, 'rclpy.node': {'Node': Node}, 'nav_msgs': {}, 'nav_msgs.msg': {'Odometry': msg},
                      'std_msgs': {}, 'std_msgs.msg': dict.fromkeys(('Float32', 'Float32MultiArray', 'Float64MultiArray', 'Int32MultiArray', 'String'), msg)}.items():
        sys.modules[name] = ModuleType(name)
        sys.modules[name].__dict__.update(has)
    from zane_drive import camera_hazards as ch
    ch.cap20_tuning = lambda path, *_: path
    ch.subprocess = NS(Popen=lambda *a, **k: NS(stdout=None, terminate=lambda: None, kill=lambda: None), PIPE=None)
    ch.open = lambda p, *a, **k: io.StringIO() if 'rpicam' in str(p) else builtins.open(p, *a, **k)
    ch.threading = NS(Lock=threading.Lock, Thread=lambda **k: NS(start=lambda: None))
    ch.time = NS(time=lambda: clock[0], monotonic=lambda: clock[0], thread_time=lambda: 0.0, sleep=lambda s: None)
    return ch


def node(ch):
    """The camera program with the settings in over; the network is loaded only once."""
    import onnxruntime as ort
    make = loaded.setdefault('make', ort.InferenceSession)

    def session(path, *a, **k):
        if path not in loaded:
            loaded[path] = make(path, *a, **k)
        return loaded[path]
    ort.InferenceSession = session
    n = ch.CameraHazards()
    n.det_cfg.update({k: float(v) for k, v in over.items() if k in n.det_cfg})
    n.cam_dead = False
    return n


def replay(ch, model, run):
    from gyro_odom_replay import read
    from zane_drive.gyro_odom import GyroOdom
    out = ROOT / 'train' / 'out' / 'map_replay' / run
    out.mkdir(parents=True, exist_ok=True)
    for f in out.glob('*'):
        f.unlink()
    said.clear()
    over.update(model=model, bench_dir=str(ROOT / 'bench'), tune_file='none', overlay_port=0)
    n = node(ch)
    n.save_dir, n.save_q = str(out), queue.Queue()
    scans, t, yaw, us, dt = read(str(ROOT / 'bags' / run))
    odo = GyroOdom()
    path = [(ti, *odo.update(p, a, u, d)) for (ti, p), a, u, d in zip(scans, yaw, us, dt)]
    mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
    done, k, pics, stops = None, 0, [], ([], [])
    for f in sorted((ROOT / 'bags' / ('frames_' + run[4:12]) / run).glob('*.jpg')):
        cap = int(f.stem) * 1e-9
        while k < len(path) and path[k][0] < cap + 0.6:
            n.odom.append(path[k])
            k += 1
        clock[0], n.frame = cap + 0.6, (f.read_bytes(), cap)
        done = n._step(n.cfg, mean, std, done)
        n._publish()
        n._publish_map()
        for hits, name in zip(stops, ('camera/hazards', 'camera/craters')):          # what stands in the driver's way (stop zone, forward_avoid) on this picture
            q = np.array(said.get(name, []), float).reshape(-1, 2) - n.odom[-1][1:3]
            c_, s_ = np.cos(n.odom[-1][3]), np.sin(n.odom[-1][3])
            u, v = c_ * q[:, 0] + s_ * q[:, 1], -s_ * q[:, 0] + c_ * q[:, 1]
            hits.append(bool(((u > 0.29) & (u < 0.91) & (np.abs(v) < 0.39)).any()))
        while not n.save_q.empty():
            saving.append(True)
            saving.insert(0, False)
            n._save()
            saving.clear()
        pics.append(cv2.imdecode(np.frombuffer(n.overlay_jpg, np.uint8), 1) if n.overlay_jpg else None)
    pics = [p for p in pics[::max(1, len(pics) // 32)] if p is not None]
    pics += [pics[0] * 0] * (-len(pics) % 4)
    cv2.imwrite(str(out / 'sheet.jpg'), np.vstack([np.hstack(pics[i:i + 4]) for i in range(0, len(pics), 4)]), [1, 80])
    (out / 'log.txt').write_text('\n'.join(said.get('log', [])), encoding='utf-8')
    meta = [json.loads(p.read_text()) for p in sorted(out.glob('[0-9]*.json'))]
    tilt = [m['pitch'] for m in meta if 'pitch' in m]
    print(f"{run}: {len(meta)} pictures, {sum(m['status']['ok'] for m in meta)} usable; tilt read {np.median(tilt):+.1f} deg down ({np.percentile(tilt, 10):+.1f}..{np.percentile(tilt, 90):+.1f})"
          f"; path {sum(np.hypot(*np.diff(np.array(path)[:, 1:3], axis=0).T)):.1f} m; something in the stop zone on {sum(stops[0])} pictures, a crater on {sum(stops[1])}; map:", flush=True)
    for q in json.loads((out / 'map.json').read_text()):
        print('   ', q, flush=True)


if __name__ == '__main__':
    over.update(a.split('=') for a in sys.argv[2:] if '=' in a)
    module = stand_ins()
    for r in sys.argv[2:]:
        if '=' not in r:
            replay(module, sys.argv[1], r)
