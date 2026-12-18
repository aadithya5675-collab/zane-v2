"""Step 2 data collection (Fable 5.2 plan, 2026-12-16): rover standing still, one click = one training/test frame.

usage on the Pi (lidar running as /scan_raw, nothing else using the camera):
  python3 collect.py SESSION_NAME          then open http://<pi>:8090/ and press Capture after each placement.
Saves to ~/depthdata/SESSION_NAME/:
  NNNN.jpg  1536x864 Pi Cam frame (the same crop mode the depth models were tested with)
  NNNN.npz  ranges  - median of the last 10 lidar scans (raw, so labels can be rebuilt if calibration changes)
            angle_min, angle_inc
            u, v, z - lidar points projected into the image: pixel column/row and forward distance from the camera (m)
            calib   - the numbers used for that projection
Stationary only: the median of 10 scans removes jitter, and there is no motion between scan and photo.
"""
import json
import math
import os
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

# Calibration (PI_SETUP_LOG steps 22, 29, 30). Lidar pose in base_link from the 4-face wall test; camera pose measured;
# fx = fy = 982 px (1536x864 is a 3072x1728 crop binned 2x); horizon row 452; the lidar plane appears 0.048 m above the
# lens (from where the lidar line falls in the 0.5/1/3 m frames: f * dh = 47.5 px m).
CALIB = {'lidar_yaw': 1.155, 'lidar_x': -0.01,   # lidar remounted 2026-12-18 (was 0.264 / 0.0)
         'lidar_y': 0.038, 'cam_x': 0.23, 'cam_y': 0.0,
         'fx': 982.0, 'fy': 982.0, 'cx': 768.0, 'cy': 452.0, 'dh': 0.048, 'w': 1536, 'h': 864}


def project(ranges, angle_min, angle_inc, c=CALIB):
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(len(r)) * angle_inc + c['lidar_yaw']
    ok = np.isfinite(r) & (r > 0.05)
    x = c['lidar_x'] + r * np.cos(a) - c['cam_x']      # forward from the camera
    y = c['lidar_y'] + r * np.sin(a) - c['cam_y']      # left of the camera
    front = ok & (x > 0.15)
    u = c['cx'] - c['fx'] * y[front] / x[front]
    v = c['cy'] - c['fy'] * c['dh'] / x[front]
    inside = (u >= 0) & (u < c['w']) & (v >= 0) & (v < c['h'])
    return u[inside], v[inside], x[front][inside]


class Collector(Node):
    def __init__(self, session):
        super().__init__('depth_collect')
        self.dir = os.path.expanduser(f'~/depthdata/{session}')
        os.makedirs(self.dir, exist_ok=True)
        self.scans, self.meta, self.lock = [], None, threading.Lock()
        self.count = len([f for f in os.listdir(self.dir) if f.endswith('.npz')])
        self.last_jpg, self.message = None, 'ready'
        self.create_subscription(LaserScan, '/scan_raw', self._scan, qos_profile_sensor_data)

    def _scan(self, m):
        with self.lock:
            self.scans = (self.scans + [np.array(m.ranges, float)])[-10:]
            self.meta = (m.angle_min, m.angle_increment)

    def capture(self):
        with self.lock:
            if len(self.scans) < 10:
                self.message = 'waiting for lidar scans'
                return
            S = np.array(self.scans)
            ranges = np.nanmedian(np.where(np.isfinite(S), S, np.nan), 0)
            amin, ainc = self.meta
        name = f'{self.count:04d}'
        jpg = os.path.join(self.dir, name + '.jpg')
        res = subprocess.run(['rpicam-still', '-n', '-t', '1200', '--width', '1536', '--height', '864', '-o', jpg],
                             capture_output=True, text=True)
        if res.returncode != 0 or not os.path.exists(jpg):
            self.message = 'camera capture failed: ' + res.stderr[-200:]
            return
        u, v, z = project(ranges, amin, ainc)
        np.savez_compressed(os.path.join(self.dir, name + '.npz'), ranges=ranges, angle_min=amin, angle_inc=ainc,
                            u=u, v=v, z=z, calib=json.dumps(CALIB), stamp=time.time())
        img = cv2.imread(jpg)
        for uu, vv, zz in zip(u, v, z):   # lidar points on the photo, colour by distance (red near, blue far)
            col = (int(255 * min(zz / 4, 1)), 80, int(255 * (1 - min(zz / 4, 1))))
            cv2.circle(img, (int(uu), int(vv)), 3, col, -1)
        cv2.putText(img, f'{name}: {len(u)} lidar points in view', (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2)
        self.last_jpg = cv2.imencode('.jpg', cv2.resize(img, (960, 540)), [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
        self.count += 1
        self.message = f'saved {name} ({len(u)} lidar points in view)'


PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>depth data collection</title>
<style>body{font-family:sans-serif;background:#111;color:#eee;margin:16px}button{font-size:22px;padding:14px 28px;
background:#1f9d55;color:#fff;border:0;border-radius:6px}#m{font-size:18px;margin:10px 0}img{max-width:100%%}</style></head>
<body><h2>depth data: session <b>%s</b></h2>
<p>Rover still. Place it / the objects, then press Capture. Red dots = near lidar points, blue = far.</p>
<button onclick="fetch('/capture',{method:'POST'}).then(()=>setTimeout(load,300))">Capture</button>
<div id="m"></div><img id="p">
<script>function load(){fetch('/status').then(r=>r.json()).then(s=>{document.getElementById('m').textContent=
'frames saved: '+s.count+'   |   '+s.message;document.getElementById('p').src='/last.jpg?'+Date.now()})}
setInterval(load,1500);load()</script></body></html>"""


def main():
    session = sys.argv[1] if len(sys.argv) > 1 else time.strftime('s%Y%m%d_%H%M')
    rclpy.init()
    node = Collector(session)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    busy = threading.Lock()

    class H(BaseHTTPRequestHandler):
        def _send(self, code, body, ctype):
            self.send_response(code); self.send_header('Content-Type', ctype); self.end_headers(); self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith('/status'):
                self._send(200, json.dumps({'count': node.count, 'message': node.message}).encode(), 'application/json')
            elif self.path.startswith('/last.jpg'):
                self._send(200 if node.last_jpg else 404, node.last_jpg or b'', 'image/jpeg')
            else:
                self._send(200, (PAGE % session).encode(), 'text/html; charset=utf-8')

        def do_POST(self):
            if self.path == '/capture' and busy.acquire(blocking=False):
                try:
                    node.capture()
                finally:
                    busy.release()
            self._send(200, b'ok', 'text/plain')

        def log_message(self, *a):
            pass

    print(f'collecting into {node.dir} on http://0.0.0.0:8090/', flush=True)
    ThreadingHTTPServer(('0.0.0.0', 8090), H).serve_forever()


if __name__ == '__main__':
    main()
