"""ROS 2 node: Pi Camera -> low rocks and craters for forward_avoid (camera plan 2026-12-22, run.launch.py camera:=true).

The lidar (scan plane 27 cm) misses low rocks and craters; this node adds them. forward_avoid stays in charge: camera
points are only ADDED to the lidar points before its unchanged decide().
  capture   rpicam-vid MJPEG 1536x864 (the calibration mode), lens 12, shutter capped at 20 ms (tuning file), latest
            frame only, stamped on arrival
  depth     Depth Anything 3 Small at 336x182 (train/export_da3.py: lens baked in, ~2 frames/s), 2 threads (the Pi browns out with
            4). Against DAv2 Metric Small at 448x252 (1.2 frames/s; model file dav2...) on 135 hand-labelled frames: obstacles 75
            against 73 of 77, false alarms 0 against 12 of 47, but as it comes it reads craters as flat ground (0 of 11): fine-tuned for those
            The fine network (2026-12-23) gets the near ground alone, 1.5 times as fine, and a hint: the height of the ground as it follows from
            the shift against the picture taken about pair_m further back (parallax.py). The hazards are read off its depth picture alone
  align     bench/ground_align.py: fit_level (DA3) or fit with the known scale (DAv2); no ground in view = something fills it: a
            hazard right ahead ('front'), for blocked_max_s at most, then the frame counts as invalid
  detect    zane_drive/cam_detect.py: rocks (height + steep face)
  map       only with the network fine-tuned for it (train/ft_craters.py, 2026-12-23; its file says so): zane_drive/hazard_map.py reads
            the craters off the depth, lays them on the ground and votes over the frames. The list of craters and rocks goes to
            /camera/map (String, JSON) and with a picture into the run's folder (map.json, map.png)
  luna      the TF-Luna, one line straight ahead (luna.py, luna:=true): it confirms the camera's craters; with luna_act it takes away those it saw flat
            (hazard_map.Straight); without it that is only recorded. Its readings go to /luna: time (s, without the thousands), degrees left, cm, strength, ...
  tof       two fixed VL53L0X, not fitted (tof.py, tof:=true; beam_act): a hole one of the distance sensors looks into goes on that map too, sized by the camera if it sees a crater there, and
            counts whatever crater_act says. With crater_act false only those do: the ToF decides, the camera gives the size (as in zane v1)
  memory    hazard points moved into the yalio odometry frame with the pose AT CAPTURE TIME (a 1 s old frame is 0.35 m
            behind at cruise), kept rock_ttl / crater_ttl s, and while within keep_near_m of the rover
Publishes at 10 Hz:
  /camera/hazards (Float32MultiArray [x0, y0, x1, y1, ...], odom frame): rocks, and craters while crater_act is true,
  both only after two frames in a row saw them (cam_detect.remember), and rocks forgotten when the
  camera sees flat ground there twice (forget_flat); /camera/craters: the crater points alone, also while crater_act is false; and
  /camera/dips (x, y, height, ...): every hollow it sees, craters too, for comparing with the distance sensors (tof.py); and
  /camera/status (String 'ok|invalid|nodata <s since last valid frame> <reason>'). forward_avoid turns them into rover-frame points.
Every processed frame (camera picture + overlay) is saved under ~/bags/<session>/camera/ for tuning between runs;
the live overlay is on http://<pi>:8080/ (overlay_port 0 = off).
"""
import collections
import json
import math
import os
import queue
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

for _v in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS'):   # numpy/BLAS: 1 thread (ONNX has 2)
    os.environ.setdefault(_v, '1')
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import Float32, Float32MultiArray, Float64MultiArray, Int32MultiArray, String  # noqa: E402

from zane_drive import cam_detect, hazard_map, luna, parallax, state, tags, tof  # noqa: E402
from zane_drive.goal import to_odom  # noqa: E402
from zane_drive.cam_odom import CamOdom, half  # noqa: E402
from zane_drive.gyro_odom import add_yaw, heading_at  # noqa: E402

cv2.setNumThreads(1)
DA3_SEEN = {(448, 252): -2.8, (392, 224): -2.6, (350, 196): -3.9, (336, 182): -5.0}   # deg: how much steeper than the real tilt DA3's
#   ground plane reads on a level floor at this input size (336x182: 5.1 +- 0.8, tilt checked against lidar walls 2026-12-22)
DA3_SEEN_TUNED = 7.0           # the same for the fine-tuned model: right for a level camera, too flat for one that looks down. 13 deg: 5 on sand, 7 on a floor
#   (recorded pictures turned to it), 10 in the room with the mount of 2026-12-26; 22.9 deg: 5
DAV2_PRIOR = (13.8, 0.02)      # DAv2 Metric Small, this camera and pose: scale and shift on a bare floor (13.4-14.5)
STOCK_TUNING = '/usr/local/share/libcamera/ipa/rpi/pisp/imx708_wide_noir.json'


def cap20_tuning(path, ground=False, ms=20.0):
    """Stock tuning with the 'short' (sport) exposure ramp capped at `ms` (stock goes to 60 ms = blur while driving). ground: the light is
    measured on the lower half of the picture alone. The arena at dusk, 2026-12-22, sand at 5-17 of 255: in three of seven runs the sky was bright
    and set the exposure, in four everything was dark, so the cap did."""
    with open(STOCK_TUNING) as f:
        j = json.load(f)
    for alg in j['algorithms']:
        if 'rpi.agc' in alg:
            a = alg['rpi.agc']
            for ch in a.get('channels', [a]):
                # cap in place: libcamera refuses the file (= no camera) if shutter and gain lengths differ, and the
                # channels do not all have the same length
                short = ch['exposure_modes']['short']
                short['shutter'] = [min(t, round(ms * 1000)) for t in short['shutter']]
                for mode in ch['metering_modes'].values() if ground else ():
                    n = round(len(mode['weights']) ** 0.5)                    # n x n zones, from the top row by row
                    if n * n == len(mode['weights']):
                        mode['weights'] = [int(k // n >= n / 2) for k in range(n * n)]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(j, f, indent=1)
    return path


class CameraHazards(state.Steady, Node):
    def __init__(self):
        super().__init__('camera_hazards')
        p = {'model': os.path.expanduser('~/models/da3s_336x182_half_all12_mm.onnx'), 'width': 448, 'height': 252,
             'threads': 2, 'pitch_deg': 10.0, 'cam_h': 0.225, 'cam_x': 0.2225,        # the mount of 2026-12-28 (cad/cam_mount.py); measure the tilt after every rebuild
              'latency_s': 0.08,
             'tuning_file': '/dev/shm/imx708_wide_noir_cap20.json', 'meter_ground': False,       # in the memory: with a full card there would be no camera
             'shutter_ms': 20.0,                               # others: not tried on the Pi yet
             'silent_s': 6.0,                                  # no picture this long: the camera's program is ended and started again
             'bench_dir': os.path.expanduser('~/zane-v2/bench'), 'session': '', 'overlay_port': 8080,
             'tune_file': os.path.expanduser('~/.zane/cam_tune.json'),
             'rock_ttl': 6.0, 'crater_ttl': 10.0, 'keep_near_m': 0.9, 'max_latency_s': 1.8, 'front_ttl': 1.5, 'blocked_max_s': 3.0,
             'cell_m': 0.05, 'max_cells': 3000, 'confirm_cells': 2, 'act_near_m': 0.75, 'crater_act': True,
             'tof': False, 'luna': False, 'beam_act': False, 'beam_dip_cm': 4.0, 'beam_hole_cm': 8.0,        # the distance sensors at the front (tof.py): off, they are only recorded
             'luna_act': False, 'luna_deep_cm': 6.0,
             'tag_cm': 0.0,                                    # side of the black square of the numbered tags on the boards (tags.py); 0 = not looked for
             'fusion': False,                                  # measure the way driven too (cam_odom.py), for gyro_odom
             'way_h': 0.25,                                    # m, the lens height only for that way: with cam_h it came out 10 % too short on all runs since the mount of 2026-12-28
             'own_tilt': False, 'map_ttl': 60.0,              # only with the fine-tuned model and a level camera: tilt read from every picture (at 13 deg down a wall 1.1 m ahead came out at 3 m); s a crater or rock stays
             'pair_m': 0.22, 'bare_votes': [0.3, 0.25, 0.15, 0.05, 0.0], 'bare_side': 0.62, 'pit_sure': 0.035}          # what bare ground takes off the map, by distance (hazard_map.BARE) and to the side
        for k, v in p.items():
            self.declare_parameter(k, v)
        c = self.cfg = {k: self.get_parameter(k).value for k in p}
        sys.path.insert(0, c['bench_dir'])
        import ground_align as ga                                   # shared with the training/eval scripts
        import onnxruntime as ort
        self.ga = ga
        self.det_cfg, over = cam_detect.load_cfg(c['tune_file'], dict(cam_detect.CFG, pitch_deg=c['pitch_deg'], h=c['cam_h'],
                                                                      cam_x=c['cam_x']))
        c['pitch_deg'], c['cam_h'] = self.det_cfg['pitch_deg'], self.det_cfg['h']   # the aligner uses the same pose
        self.geo = cam_detect.Geometry(c['height'], c['width'], self.det_cfg)
        so = ort.SessionOptions()
        so.intra_op_num_threads, so.inter_op_num_threads = c['threads'], 1
        so.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        # its 2 threads stay awake between operators (beside the running stack 823 -> 782 ms). The rest of the live slow-down
        # (631 ms alone) is every other program a little (memory shared), not the clock: 'performance' and own cores gain nothing
        so.add_session_config_entry('session.intra_op.allow_spinning', '1')
        self.sess = ort.InferenceSession(c['model'], so, providers=['CPUExecutionProvider'])
        self.inp, self.meta = self.sess.get_inputs()[0].name, self.sess.get_modelmeta().custom_metadata_map
        self.net_hw = self.sess.get_inputs()[0].shape[2:]       # detection always runs at height x width (its thresholds
        out = self.sess.get_outputs()[0].shape                  # are in those pixels); the depth is resized to it
        if not all(isinstance(v, int) for v in self.net_hw + out[-2:]) or abs(out[-1] / out[-2] - self.net_hw[1] / self.net_hw[0]) > 0.03:
            raise SystemExit(f"{c['model']}: input {self.net_hw}, output {out}: need a fixed-size export")   # (an old file gave 252x252)
        self.ga_cam = dict(ga.CAM, h=c['cam_h'])
        self.da3 = os.path.basename(c['model']).startswith('da3')
        self.top = [int(v) for v in self.meta.get('top', f'0/{self.net_hw[0]}').split('/')]            # rows it does not get, of how many
        self.view = parallax.View(self.net_hw[1], self.top[1], self.top[0], c['cam_h']) if len(self.sess.get_inputs()) == 2 else None
        self.kept, self.tilt = collections.deque(maxlen=8), (math.radians(c['pitch_deg']), 0.0)         # for the hint: (pose, grey picture, tilt) of the last pictures
        self.map = hazard_map.HazardMap(c['cell_m'], bare=c['bare_votes'], side=c['bare_side'], lens=c['cam_x'], sure=c['pit_sure']) if 'tuned' in self.meta else None
        self.steeper = DA3_SEEN.get((self.net_hw[1], self.net_hw[0]), -3.0) if self.map is None else DA3_SEEN_TUNED
        if self.map is None and c['crater_act']:
            raise SystemExit(f"{c['model']} is not the fine-tuned network: it cannot see craters (crater_act:=false: rocks only)")
        self.seen0, self.tol, self.tilts = self.det_cfg['seen_pitch'] or -c['pitch_deg'] + self.steeper, (20.0, 14.0), None
        if self.map is not None and c['own_tilt']:              # it reads the tilt off every picture: 34 deg down to 13 up, whatever the mount is
            self.seen0, self.tol = -10.0, (24.0, 23.0)          # (14 deg down as the middle left out every picture taken nose up, 2026-12-23)
            self.tilts = collections.deque(maxlen=40)            # (tilt, scale) of the last pictures, see _ground
        self.rng, self.fit, self.blocked_since = np.random.default_rng(0), {}, None
        self.lock = threading.Lock()
        self.frame = None                     # (jpeg bytes, arrival time)
        self.odom = collections.deque(maxlen=400)   # (t, x, y, yaw), ~13 s at 30 Hz
        self.memory = {}                      # (5 cm odom cell, kind) -> (t_capture last seen, confirmed); bounded
        self.prev = {}, 0.0                   # {kind: cells} of the last valid frame, its time
        self.save_q = queue.Queue(maxsize=8)
        self.last_valid, self.state, self.reason = None, 'nodata', 'no frame yet'
        self.overlay_jpg = None
        self.save_dir = os.path.expanduser(f"~/bags/{c['session']}/camera") if c['session'] else None
        try:
            if self.save_dir:
                os.makedirs(self.save_dir, exist_ok=True)
        except OSError as e:
            self.get_logger().error(f'no pictures are kept: {e}')
            self.save_dir = None
        self.create_subscription(Odometry, 'odom_yalio', self._on_odom, 20)
        self.pub = self.create_publisher(Float32MultiArray, 'camera/hazards', 10)
        self.crater_pub = self.create_publisher(Float32MultiArray, 'camera/craters', 10)
        self.dip_pub, self.dips = self.create_publisher(Float32MultiArray, 'camera/dips', 10), collections.deque(maxlen=60)      # (t, x, y) of every dip, odometry frame
        self.status_pub = self.create_publisher(String, 'camera/status', 10)
        self.map_pub = self.create_publisher(String, 'camera/map', 10)
        self.track, self.tagged = [], (0.0, [])              # when a tag was last seen, and which
        self.create_timer(0.1, self._publish)
        if self.map is not None:
            self.create_timer(2.0, self._publish_map)
        cmd = ['rpicam-vid', '-n', '-t', '0', '--codec', 'mjpeg', '--width', '1536', '--height', '864',
               '--framerate', '5', '--exposure', 'sport', '--autofocus-mode', 'manual', '--lens-position', '12',
               '--flush', '--tuning-file', cap20_tuning(c['tuning_file'], c['meter_ground'], c['shutter_ms']), '-o', '-']
        self.cam_err = open('/tmp/camera_hazards_rpicam.log', 'w+')
        self.cam, self.cam_t = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=self.cam_err), time.monotonic()         # when it last gave anything
        for loop in (self._read_camera, self._work, self._save):
            threading.Thread(target=state.again, args=(self, loop), daemon=True).start()
        if c['fusion']:
            self.yaw = collections.deque(maxlen=40)              # (t, unwrapped yaw)
            self.create_subscription(Float32, 'stm/yaw', lambda m: add_yaw(self.yaw, time.time(), float(m.data)), 20)
            self.motion_pub = self.create_publisher(Float64MultiArray, 'camera/motion', 10)
            self.tag_pub = self.create_publisher(Float32MultiArray, 'camera/tags', 10)           # to forward_avoid: where it was, then number, m ahead, m left of each
            threading.Thread(target=state.again, args=(self, self._measure), daemon=True).start()
        names = ['left', 'right'] * c['tof']
        self.drive, self.tof = (0.0, 0, 0), None                 # when they changed to this, how much forward right and left, us
        self.noses = collections.deque([(0.0, 0.0)], maxlen=100)      # (t, rad up)
        if (names or c['luna']) and self.map is not None:
            self.create_subscription(Float32MultiArray, 'stm/tilt', lambda m: self.noses.append((time.time(), m.data[0])), 20)
        if names and self.map is not None:
            self.beams = {n: tof.Beam(n, c['beam_dip_cm'], c['beam_hole_cm']) for n in names}
            self.create_subscription(Int32MultiArray, 'esc/pulse_us', self._on_pulses, 10)
            self.tof_pub = self.create_publisher(Float32MultiArray, 'tof', 10)
            self.tof = tof.Reader(names, self._on_tof, self.get_logger().warn,
                                  lambda: self.tof_pub.publish(Float32MultiArray(data=[self.tof.now[n] for n in tof.BEAMS])))         # left, right, luna in cm; 0 switched off, -1 no echo, -2 does not answer
            self.tof.start()
        self.line, self.raw, self.rows = None, [], []
        if c['luna'] and self.map is not None:
            self.line, self.luna_pub = hazard_map.Straight(c['luna_deep_cm']), self.create_publisher(Float32MultiArray, 'luna', 10)
            self.flat_pub = self.create_publisher(Float32MultiArray, 'camera/flat', 10)          # to forward_avoid: forget these too
            reader = luna.Reader(self._on_luna, self.get_logger().warn)
            self.create_subscription(String, 'luna_raw', lambda m: reader.feed(m.data), 20)     # from stm_bridge, which has the Nano's port
            self.create_timer(1.0, reader.check)
        if c['overlay_port']:
            threading.Thread(target=self._serve, daemon=True).start()
        self.get_logger().info(f"camera_hazards: {os.path.basename(c['model'])} {c['width']}x{c['height']}, "
                               f"{c['threads']} threads, pitch {c['pitch_deg']} deg down, frames -> {self.save_dir}, tuning {over or 'defaults'}")

    def _on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y, yaw))

    def _on_pulses(self, m):
        now = 1500 - m.data[0], 1500 - m.data[1]
        if now != self.drive[1:]:
            self.drive = (time.time(), *now)

    def _on_luna(self, t, deg, cm, strength):
        """Every reading of the TF-Luna (luna.py)."""
        self.raw += [t % 1000.0, deg, cm, strength]
        if len(self.raw) >= 40:
            self.luna_pub.publish(Float32MultiArray(data=[float(v) for v in self.raw]))
            self.raw = []
        if luna.good(cm, strength) and abs(t - self.noses[-1][0]) < 0.3:           # without the angle of the nose it cannot tell sand from a hole
            self.rows.append((t, cm))
        if len(self.rows) >= 10:
            rows, self.rows = self.rows, []
            with self.lock:
                if len(self.odom) > 1:
                    self.line.look(rows, self.noses, self.odom, self.map)

    def _say_luna(self, text):
        self.get_logger().info(f"luna: {text}{'' if self.cfg['luna_act'] else ' (only recorded)'}", throttle_duration_sec=2.0)

    def _on_tof(self, name, cm):
        """Every reading of a distance sensor (tof.py's thread)."""
        now, (_, right, left) = time.time(), self.drive
        said = self.beams[name].add(cm, self.noses[-1][1] if now - self.noses[-1][0] < 0.1 else None, min(right, left) > 20)
        pose = said and (self._pose_at(now) or self.odom and self.odom[-1][1:])         # the odometry a little late: 5 cm off is better than a hole not said, it is said only once
        if not pose:
            return
        (x, y, _), other = tof.BEAMS[name], self.beams.get({'left': 'right', 'right': 'left'}.get(name))
        if other is not None and other.deep < self.cfg['beam_dip_cm']:
            y *= 3.4                            # the other side reads sand, only this one looks into it: it lies on this side, and a small turn is enough (operator 2026-12-31)
        with self.lock:
            seen = any(now - t < 10.0 and math.dist(to_odom(pose, (x, y)), q) < 0.35 for t, *q in self.dips)
            crater = said == 2 or seen
            if crater and self.cfg['beam_act']:
                self.map.hole(now, pose, (x, y))
        self.get_logger().info(f"tof: {name} looks into a {'hole' if said == 2 else 'dip'} {self.beams[name].deep:.0f} cm deep, the camera sees {'a' if seen else 'no'} dip there: "
                               + ('crater' if crater else 'nothing') + ('' if self.cfg['beam_act'] else ' (only recorded)'))

    def _pose_at(self, t):
        """Odometry pose interpolated at time t (yaw unwrapped between the two samples); None if not covered."""
        with self.lock:
            od = list(self.odom)
        if len(od) < 2 or not (od[0][0] <= t <= od[-1][0] + 0.15):
            return None
        for (t0, x0, y0, a0), (t1, x1, y1, a1) in zip(od, od[1:]):
            if t <= t1:
                f = min(max((t - t0) / max(t1 - t0, 1e-6), 0.0), 1.0)
                da = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))
                return x0 + f * (x1 - x0), y0 + f * (y1 - y0), a0 + f * da
        return od[-1][1:]

    def _hint(self, pose, grey):
        """Height of the ground by the shift against the kept picture that shows most of it: pair_m further back, not beside, looking the same way. All 0 when
        there is none: it stands still, has reversed or turned on the spot, or its position is not known."""
        ways = []
        for was, old, tilt in self.kept if None not in (pose, self.view) else ():
            if was is None:
                continue
            lens = [(x + self.cfg['cam_x'] * math.cos(a), y + self.cfg['cam_x'] * math.sin(a)) for x, y, a in (was, pose)]
            dx, dy, c, s = lens[0][0] - lens[1][0], lens[0][1] - lens[1][1], math.cos(pose[2]), math.sin(pose[2])
            ahead, left, turned = c * dx + s * dy, c * dy - s * dx, math.atan2(math.sin(was[2] - pose[2]), math.cos(was[2] - pose[2]))
            off = abs(ahead + self.cfg['pair_m']) + abs(left) + 1.5 * abs(turned)
            if -0.47 < ahead < -0.05 and abs(left) < 0.08 and abs(turned) < 0.25:                        # as it was trained
                ways.append((off, old, (ahead, left, turned, 0.0, *self.tilt, *tilt)))
        for _, old, way in sorted(ways, key=lambda w: w[0])[:2]:                                         # the best one may be blurred: the next one then
            hint, laid = self.view.both(grey, old, way)
            if laid is not None:
                return hint
        return np.zeros(self.sess.get_inputs()[1].shape[1:], np.int8)

    def _read_camera(self):
        buf = b''
        while rclpy.ok():
            chunk = self.cam.stdout.read1(65536)              # what is there now: don't wait for the next frame
            if not chunk:
                self.cam_dead = True
                self.state, self.reason = 'nodata', 'camera stopped'
                with open(self.cam_err.name) as f:
                    errs = [ln.strip() for ln in f if 'ERROR' in ln]
                self.get_logger().error('camera stream ended: ' + (' | '.join(errs[-3:]) or f'see {self.cam_err.name}'))
                self.cam.kill()                               # if it hangs it still holds the camera
                time.sleep(2.0)                               # then start it again: without the camera the rover stands still to the end of the run
                if rclpy.ok():
                    self.cam, self.cam_dead, buf = subprocess.Popen(self.cam.args, stdout=subprocess.PIPE, stderr=self.cam_err), False, b''
                    self.cam_t = time.monotonic()
                continue
            self.cam_t = time.monotonic()
            buf += chunk
            while True:
                a = buf.find(b'\xff\xd8')
                b = buf.find(b'\xff\xd9', a + 2)
                if a < 0 or b < 0:
                    break
                with self.lock:
                    self.frame = (buf[a:b + 2], time.time() - self.cfg['latency_s'])
                buf = buf[b + 2:]

    def _work(self):
        c = self.cfg
        mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
        done = None
        while rclpy.ok():
            try:
                done = self._step(c, mean, std, done)
            except Exception as e:  # noqa: BLE001  (a crash must show as invalid, never as a silent last 'ok')
                self.state, self.reason = 'invalid', f'worker error: {e}'
                self.get_logger().error(f'camera worker: {e}', throttle_duration_sec=2.0)
                time.sleep(0.2)

    def _measure(self):
        """The way driven: /camera/motion = from when, until when (s), how far (m, in the directions the gyro counts from). Every second picture is enough
        (its accuracy was measured with 2.5 a second) and leaves the processor to the depth network."""
        o, done, said, n, good, busy = CamOdom(self.cfg['way_h'], (self.cfg['cam_x'], 0.0), self.cfg['pitch_deg']), 0.0, time.time(), 0, 0, 0.0
        find = tags.Finder(self.cfg['tag_cm'] / 100, self.cfg['cam_x'], self.cfg['cam_h'], self.cfg['pitch_deg']) if self.cfg['tag_cm'] else None
        while rclpy.ok():
            fr, yaw = self.frame, list(self.yaw)
            if fr is None or fr[1] - done < 0.3 or len(yaw) < 2 or yaw[-1][0] < fr[1]:
                time.sleep(0.01)
                continue
            done, start = fr[1], time.thread_time()
            if o.why and self.tilts:
                o.tilt = self.tilt                               # until its own is right: what the depth network reads
            try:
                way = o.update(done, half(fr[0]), heading_at(yaw, done))
            except Exception as e:  # noqa: BLE001  (a broken picture)
                way, o.ref = None, None
                self.get_logger().warn(f'camera way: {e}', throttle_duration_sec=5.0)
            if way:
                self.motion_pub.publish(Float64MultiArray(data=[float(v) for v in way]))
            if find is not None and abs(heading_at(yaw, done) - heading_at(yaw, done - 0.15)) < math.radians(2.5):           # blurred in a turn
                self._look_for_tags(find, fr[0], done)
            n, good, busy = n + 1, good + bool(way), busy + time.thread_time() - start
            if time.time() - said > 5.0:
                self.get_logger().info(f'camera way: {good} of {n} pictures measured, {1000 * busy / n:.0f} ms each {o.why}')
                said, n, good, busy = time.time(), 0, 0, 0.0

    def _look_for_tags(self, find, jpg, t):
        """The numbered tags on the boards in the start zone, for forward_avoid: where the rover was when the picture was taken, then number, m ahead, m left of each."""
        try:
            seen, pose = find.look(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)), self._pose_at(t)
        except Exception as e:  # noqa: BLE001  (a broken picture)
            self.get_logger().warn(f'tags: {e}', throttle_duration_sec=5.0)
            return
        if seen:
            self.tagged = t, seen
            self.get_logger().info('tags: ' + ', '.join(f'{k} at {math.hypot(x, y):.2f} m' for k, x, y in seen), throttle_duration_sec=5.0)
            if pose is not None:
                self.tag_pub.publish(Float32MultiArray(data=[float(v) for v in (*pose, *(v for q in seen for v in q))]))

    def _ground(self, raw):
        """The plane of the sand. Right in front of a heap its slope fills the view and wins (craters metres deep behind it): a plane more than 6 deg
        from the usual tilt is looked for once more, close to that tilt (with +-6 deg it still leaned towards the slope). A slope also reads 1.3 times
        the usual scale or more (0.9-1.1 on the sand of one run): only planes of the usual scale are remembered, so a heap does not become the usual
        tilt while the rover stands there, and a mount that was knocked does, after 20 pictures. Each other picture takes one away from the memory:
        what it learned while it was carried does not blind it for good."""
        def fit(seen0, tol):                                    # scale: 0.43-0.98 on sand (rendered, yard, arena), up to 2.9 on a slope
            return self.ga.fit_level(raw, self.ga_cam, -self.cfg['pitch_deg'], seen0, tol, self.rng, np.inf if self.tilts is None else 1.0)
        f = fit(self.seen0, self.tol)
        if self.tilts is None:
            return f
        usual, scale = np.median(self.tilts, axis=0) if len(self.tilts) > 4 else (f['seen'], np.inf)
        if f['ok'] and f['scale'] < 1.2 * scale:
            self.tilts.append((f['seen'], f['scale']))
        elif self.tilts:
            self.tilts.popleft()
        return f if usual is None or f['ok'] and abs(f['seen'] - usual) < 6 else fit(usual, (3.0, 3.0))

    def _step(self, c, mean, std, done):
        with self.lock:
            fr = self.frame
        if fr is None or fr[1] == done:
            time.sleep(0.02)
            return done
        done = fr[1]
        jpg, t_cap = fr
        t0 = time.time()
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None or img.shape[:2] != (864, 1536):
            return done
        img = cam_detect.brighten(img)                          # as in training
        small = cv2.resize(img, (c['width'], c['height']), interpolation=cv2.INTER_AREA)
        top, rows = self.top
        net = small if self.net_hw == [c['height'], c['width']] else cv2.resize(img, (self.net_hw[1], rows), interpolation=cv2.INTER_AREA)[top:]
        x = (net[:, :, ::-1].astype(np.float32) / 255.0 - mean) / std       # resize first: no full-size floats
        feed = {self.inp: x.transpose(2, 0, 1)[None].astype(np.float32)}
        if self.view is not None:
            now, grey = self._pose_at(t_cap), cv2.cvtColor(net, cv2.COLOR_BGR2GRAY)
            hint = self._hint(now, grey)
            feed['hint'] = hint[None].astype(np.float32) / 127
        raw = self.sess.run(None, feed)[0][0]
        t1 = time.time()
        if raw.shape != (c['height'], c['width']):               # inverse depth is what is linear on the ground; the rows it did not get: far away
            far = np.full((len(raw) * top // (rows - top), raw.shape[1]), 1e-3, np.float32)
            raw = 1.0 / cv2.resize(np.vstack((far, 1.0 / raw)), (c['width'], c['height']))
        if self.da3:                                            # ground_align: + pitch = nose up
            f = self._ground(raw)
        else:
            f = self.ga.fit(raw, 'metric', 'affine', self.ga_cam, self.rng, -c['pitch_deg'], DAV2_PRIOR)
        self.fit, Z, cfg, geo, placed, dips = f, None, self.det_cfg, self.geo, None, []
        if f['ok']:
            if self.map is not None and c['own_tilt']:           # the rover rocks and the mount may have moved: the picture knows
                cfg = dict(cfg, pitch_deg=self.steeper - f['seen'])
                f['s'], f['t'] = self.ga.lay(f['plane'], c['cam_h'], -cfg['pitch_deg'])
                geo = cam_detect.Geometry(c['height'], c['width'], cfg)
                self.tilt = math.radians(cfg['pitch_deg']), -math.radians(f['roll'])
            Z = self.ga.apply(raw, 'metric', f['s'], f['t'], self.ga_cam).astype(np.float32)
            pts, kinds, st, dbg = cam_detect.detect(Z, small, geo, cfg, f['roll'], True, top and math.ceil(top / rows * c['height']) + 1)
            if self.map is not None and dbg:
                off = np.array([c['cam_x'], 0.0])
                found, bare, dbg['pits'] = hazard_map.craters(dbg['Hl'], geo, cfg, dbg['inside'], dips)
                st['craters'] = len(found)
                dips = [(x + off[0], y, h) for x, y, h in dips + [(*q.mean(0), h) for _, q, h in found]]
                placed = [(kind, q + off, h) for kind, q, h in found] + [(hazard_map.ROCK, hazard_map.whole(q, c['cam_x']), h) for q, h in dbg['rocks']], bare + off
        else:                                                   # hardly any ground in view: something stands right in front
            self.blocked_since = self.blocked_since or t_cap
            y = np.arange(-0.3, 0.31, c['cell_m'])
            pts, kinds, dbg = np.column_stack((np.full(len(y), c['cam_x'] + 0.33), y)), ['front'] * len(y), {}
            st = {'ok': True, 'blocked': True, 'rocks': 0, 'craters': 0}
            if t_cap - self.blocked_since > c['blocked_max_s']:       # glare, a covered lens: do not turn on the spot for ever
                pts, kinds, st = np.zeros((0, 2)), [], {'ok': False, 'blocked': True, 'reason': f"view blocked for {c['blocked_max_s']:.0f} s"}
        if self.view is not None:
            self.kept.append((now, grey, self.tilt))
        age = time.time() - t_cap
        pose = self._pose_at(t_cap)
        if st['ok'] and age > c['max_latency_s']:
            st = dict(st, ok=False, reason=f'late frame {age:.1f} s')
        if st['ok'] and pose is None:
            st = dict(st, ok=False, reason='no odometry at capture time')
        if st['ok'] and not st.get('blocked'):
            self.blocked_since = None                            # only a frame that really shows ground ends 'blocked'
        if st['ok']:
            if len(pts):
                x0, y0, th = pose
                ct, sn = math.cos(th), math.sin(th)
                odom_pts = np.column_stack((x0 + ct * pts[:, 0] - sn * pts[:, 1], y0 + sn * pts[:, 0] + ct * pts[:, 1]))
                prev = self.prev[0] if t_cap - self.prev[1] < 3.0 else {}
                with self.lock:
                    seen = cam_detect.remember(self.memory, prev, odom_pts, kinds, pts[:, 0], t_cap, c['cell_m'],
                                               c['confirm_cells'], c['act_near_m'])
                self.prev = seen, t_cap
            else:
                self.prev = {}, t_cap
            if dbg:
                with self.lock:
                    cam_detect.forget_flat(self.memory, dbg['Hl'], geo, pose, t_cap, cfg, c['cell_m'], inside=dbg['inside'])
            if placed is not None:
                with self.lock:
                    self.map.add(t_cap, pose, *placed, c['act_near_m'])
                    dips = [(*to_odom(pose, q), h) for *q, h in dips]
                    self.dips.extend((time.time(), x, y) for x, y, _ in dips)
                if dips:
                    self.dip_pub.publish(Float32MultiArray(data=[float(v) for q in dips for v in q]))         # x, y, height of each, for the comparison in the run report
            if not getattr(self, 'cam_dead', False):
                self.last_valid, self.state, self.reason = t_cap, 'ok', ''
            if st.get('rocks') or st.get('craters'):
                ahead = [*pts[:, 0], *(q[:, 0].min() for _, q, _ in (placed or [[]])[0])]
                self.get_logger().info(f"camera: {st.get('rocks', 0)} rock(s), {st.get('craters', 0)} crater(s), "
                                       f"nearest {min(ahead):.2f} m ahead, frame age {age:.2f} s")
        else:
            self.state, self.reason = 'invalid', st.get('reason', '?')
            self.get_logger().warn(f"camera frame not used: {self.reason}", throttle_duration_sec=2.0)
        ov = cam_detect.overlay(small, dbg, st)
        if t_cap - self.tagged[0] < 1.0:
            for i, (k, x, y) in enumerate(self.tagged[1]):
                cv2.putText(ov, f'tag {k}: {math.hypot(x, y):.2f} m', (4, 50 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        self.overlay_jpg = cv2.imencode('.jpg', ov, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
        if self.save_dir:
            meta = {'wait_ms': 1e3 * (t0 - t_cap), 'net_ms': 1e3 * (t1 - t0), 'post_ms': 1e3 * (time.time() - t1), 't_cap': t_cap, 'age': age, 'pose': pose, 'status': st, 'pts': pts.tolist(), 'kinds': list(kinds),
                    'fit': {k: f.get(k) for k in ('ok', 's', 't', 'roll', 'inliers', 'seen', 'guess')}}
            if placed is not None:
                meta.update(pitch=cfg['pitch_deg'], placed=[(kind, *np.round(q.min(0), 2), *np.round(q.max(0), 2), round(h, 3)) for kind, q, h in placed[0]])
            try:
                self.save_q.put_nowait((t_cap, jpg, self.overlay_jpg, Z, meta))
            except queue.Full:
                pass                                                 # a slow card must not slow the detection
        return done

    def _save(self):
        """Writes the frames beside the detection thread (bench/cam_replay.py re-detects from the depth in mm)."""
        while rclpy.ok():
            t_cap, jpg, ov, Z, meta = self.save_q.get()
            stem = os.path.join(self.save_dir, f'{int(t_cap * 1e9)}')
            try:
                with open(stem + '.jpg', 'wb') as f:
                    f.write(jpg)
                with open(stem + '_ov.jpg', 'wb') as f:
                    f.write(ov)
                if Z is not None:
                    np.savez_compressed(stem + '_z.npz', z=np.clip(Z * 1000, 0, 65535).astype(np.uint16))
                with open(stem + '.json', 'w') as f:
                    json.dump(meta, f, default=float)
            except OSError as e:
                self.get_logger().error(f'camera save: {e}', throttle_duration_sec=10.0)

    def _publish(self):
        now = time.time()
        c = self.cfg
        if time.monotonic() - self.cam_t > c['silent_s']:         # _read_camera waits for it and cannot end it itself
            self.get_logger().error(f"no picture for {c['silent_s']:.0f} s: the camera is started again")
            self.cam_t = time.monotonic()
            self.cam.kill()
        with self.lock:
            od = self.odom[-1] if self.odom else None
            keep = {}
            for (i, j, kind), (t, ok, n) in self.memory.items():
                ttl = c[kind + '_ttl']
                near = kind != 'front' and od is not None and math.hypot(i * c['cell_m'] - od[1], j * c['cell_m'] - od[2]) < c['keep_near_m']
                if now - t < ttl or near:                  # never forget a hazard the rover is right next to
                    keep[(i, j, kind)] = (t, ok, n)
            if len(keep) > c['max_cells']:                 # hard cap: keep the newest
                keep = dict(sorted(keep.items(), key=lambda kv: -kv[1][0])[:c['max_cells']])
            self.memory = keep
            act = [(i, j) for (i, j, kind), (_, ok, _) in keep.items() if ok and (kind != 'crater' or c['crater_act'])]
            sus = [(i, j) for i, j, kind in keep if kind == 'crater']
            allp, craters = (np.array(q, np.float64).reshape(-1, 2) * c['cell_m'] for q in (act, sus))
            if self.map is not None:                       # rocks: the memory above shows them sooner, the map longer and whole
                craters, rocks = (self.map.points(kind, now, c['map_ttl'], od and od[1:3], c['keep_near_m']) for kind in (hazard_map.CRATER, hazard_map.ROCK))
                if self.line is not None:
                    craters, told = self.line.keep(self.map, craters, c['luna_act'])
                    gone = [v for x, y, one in told if not one for v in (float(x), float(y))]
                    if gone and c['luna_act']:
                        self.flat_pub.publish(Float32MultiArray(data=gone))
                    for x, y, one in told:
                        self._say_luna(f'the crater at ({x:.1f}, {y:.1f}) is one' if one else f'no crater at ({x:.1f}, {y:.1f}), it is flat there')
                holes = self.map.points(hazard_map.HOLE, now, c['map_ttl'], od and od[1:3], c['keep_near_m'])
                allp, craters = np.vstack((allp, rocks, holes, craters) if c['crater_act'] else (allp, rocks, holes)), np.vstack((craters, holes))
        self.crater_pub.publish(Float32MultiArray(data=craters.astype(np.float32).ravel().tolist()))
        self.pub.publish(Float32MultiArray(data=allp.astype(np.float32).ravel().tolist()))
        since = now - self.last_valid if self.last_valid else -1.0
        self.status_pub.publish(String(data=f'{self.state} {since:.2f} {self.reason}'))

    def _publish_map(self):
        with self.lock:
            if self.odom:
                self.track.append(self.odom[-1][1:3])
            things = self.map.things()
            img = self.map.picture(self.track) if self.save_dir else None
        s = json.dumps(things)
        self.map_pub.publish(String(data=s))
        if self.save_dir:
            cv2.imwrite(os.path.join(self.save_dir, 'map.png'), img)
            try:
                with open(os.path.join(self.save_dir, 'map.json'), 'w') as f:
                    f.write(s)
            except OSError:                                    # a full card
                pass

    def _serve(self):
        node = self

        class H(BaseHTTPRequestHandler):
            def do_GET(self):
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
                self.end_headers()
                try:
                    while True:
                        if node.overlay_jpg:
                            self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n\r\n' + node.overlay_jpg + b'\r\n')
                        time.sleep(0.5)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *a):
                pass
        ThreadingHTTPServer(('0.0.0.0', self.cfg['overlay_port']), H).serve_forever()

    def destroy_node(self):
        self.cam.terminate()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraHazards()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
