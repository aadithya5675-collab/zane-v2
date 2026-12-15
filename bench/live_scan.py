"""Live lidar view: /scan -> top-down picture -> browser on :8081. Demo only, not rover code.

usage on the Pi (with sllidar running):  python3 live_scan.py
then open http://<pi-ip>:8081/ . Lidar at the centre, 1 m rings, beam 0 points up.
"""
import math, threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import cv2, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SIZE, MAX_M = 700, 6.0
latest = {"jpg": None}

class Viewer(Node):
    def __init__(self):
        super().__init__("live_scan_viewer")
        self.create_subscription(LaserScan, "/scan", self.cb, qos_profile_sensor_data)

    def cb(self, m):
        img = np.zeros((SIZE, SIZE, 3), np.uint8); c = SIZE // 2; px = c / MAX_M
        for r in range(1, int(MAX_M) + 1):
            cv2.circle(img, (c, c), int(r * px), (60, 60, 60), 1)
            cv2.putText(img, f"{r} m", (c + 3, c - int(r * px) + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (110, 110, 110), 1)
        r = np.asarray(m.ranges, np.float32); a = m.angle_min + np.arange(len(r)) * m.angle_increment
        ok = np.isfinite(r) & (r > m.range_min) & (r < MAX_M)
        x = (c - r[ok] * np.sin(a[ok]) * px).astype(int); y = (c - r[ok] * np.cos(a[ok]) * px).astype(int)
        img[np.clip(y, 0, SIZE - 1), np.clip(x, 0, SIZE - 1)] = (0, 255, 255)
        for xi, yi in zip(x, y):
            cv2.circle(img, (xi, yi), 2, (0, 255, 255), -1)
        cv2.arrowedLine(img, (c, c), (c, c - 30), (0, 0, 255), 2)
        cv2.putText(img, f"{ok.sum()} points  (red arrow = beam 0)", (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
        latest["jpg"] = cv2.imencode(".jpg", img)[1].tobytes()

class Stream(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f"); self.end_headers()
        try:
            while True:
                if latest["jpg"]:
                    self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\n\r\n" + latest["jpg"] + b"\r\n")
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass
    def log_message(self, *a):
        pass

rclpy.init(); node = Viewer()
threading.Thread(target=lambda: ThreadingHTTPServer(("0.0.0.0", 8081), Stream).serve_forever(), daemon=True).start()
rclpy.spin(node)
