"""Live top-down view of what the rover knows, served as MJPEG on http://<pi>:8081/
(the same idea as v1's map_view, commit 0cc76b8, but drawn from the Nav2/SLAM topics).

  black          -- free space            dark blue  -- unknown
  white          -- obstacle in the map   orange     -- live obstacle in the local costmap
  pink           -- the body would touch an obstacle here
  red            -- inflation (cost rises near obstacles)
  green dots     -- this lidar scan       yellow     -- the planned path (/plan)
  magenta dots   -- exploration frontiers cyan box   -- the rover's real footprint, arrow = front
The map stays fixed in the start frame (map x = the rover's heading at start, drawn up; y = left) and the
view only scrolls to keep the rover in view, as v1's map view did; the rover's outline rotates instead.
(Front-up made the whole map swing left/right on every turn, 2026-12-15.) Scans are drawn with the
rover pose at the scan's own timestamp so they do not smear during turns. Threads: ROS callbacks on a MultiThreadedExecutor, drawing on
its own timer, HTTP in its own thread, so a slow browser never delays ROS.
"""
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import MarkerArray


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class MapView(Node):
    def __init__(self):
        super().__init__('map_view')
        self.declare_parameter('port', 8081)
        self.declare_parameter('view_m', 6.0)
        self.declare_parameter('px_per_m', 110.0)
        self.declare_parameter('footprint', [0.32, 0.24, 0.32, -0.24, -0.55, -0.24, -0.55, 0.24])
        self.view = self.get_parameter('view_m').value
        self.scale = self.get_parameter('px_per_m').value
        f = self.get_parameter('footprint').value
        self.footprint = np.array(f, float).reshape(-1, 2)

        self.lock = threading.Lock()
        self.grid = self.slam_map = self.local = self.scan = self.path = None
        self.frontiers = []
        self.travelled = 0.0
        self.last_xy = None
        self.jpg = None

        self.tf = Buffer()
        TransformListener(self.tf, self)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        g = MutuallyExclusiveCallbackGroup()
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap', self._grid, latched, callback_group=g)
        self.create_subscription(OccupancyGrid, '/map', self._slam_map, latched, callback_group=g)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._local, 10, callback_group=g)
        self.create_subscription(Path, '/plan', self._path, 10, callback_group=g)
        self.create_subscription(LaserScan, '/scan', self._scan, qos_profile_sensor_data, callback_group=g)
        self.create_subscription(MarkerArray, '/explore/frontiers', self._frontiers, 10, callback_group=g)
        self.create_timer(0.5, self._draw, callback_group=MutuallyExclusiveCallbackGroup())
        port = self.get_parameter('port').value
        threading.Thread(target=self._serve, args=(port,), daemon=True).start()
        self.get_logger().info(f'map view on http://0.0.0.0:{port}/')

    # --- ROS inputs (store only; drawing happens on the timer) ---
    def _grid(self, m):
        with self.lock:
            self.grid = m

    def _slam_map(self, m):
        with self.lock:
            self.slam_map = m

    def _local(self, m):
        with self.lock:
            self.local = m

    def _path(self, m):
        with self.lock:
            self.path = m

    def _scan(self, m):
        with self.lock:
            self.scan = m

    def _frontiers(self, m):
        pts = [(p.x, p.y) for mk in m.markers for p in (mk.points or [mk.pose.position])]
        with self.lock:
            self.frontiers = pts

    def _tf2d(self, target, source, stamp=None):
        t = self.tf.lookup_transform(target, source, Time() if stamp is None else Time.from_msg(stamp))
        tr = t.transform
        return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)

    # --- drawing ---
    def _draw(self):
        try:
            rx, ry, ryaw = self._tf2d('map', 'base_link')
        except Exception:
            return
        if self.last_xy is None:
            self.last_xy = (rx, ry)
        step = math.hypot(rx - self.last_xy[0], ry - self.last_xy[1])
        if step > 0.03:   # ignore SLAM jitter while standing still; count real moves only
            self.travelled += step
            self.last_xy = (rx, ry)
        with self.lock:
            grid, scan, path, fr = self.grid, self.scan, self.path, list(self.frontiers)
            local = self.local
            if grid is None:   # scan mode (no Nav2): draw slam_toolbox's map instead
                grid = self.slam_map
        size = int(self.view * self.scale)
        img = np.zeros((size, size, 3), np.uint8)
        c, s = math.cos(ryaw), math.sin(ryaw)

        def px(x, y):   # map frame -> pixel: map x up, map y left, rover in the middle (no rotation)
            return int(size / 2 - (y - ry) * self.scale), int(size / 2 - (x - rx) * self.scale)

        if grid is not None:
            info = grid.info
            data = np.asarray(grid.data, np.int16).reshape(info.height, info.width)
            colour = np.zeros((info.height, info.width, 3), np.uint8)
            colour[data < 0] = (60, 25, 10)
            inf = (data > 0) & (data < 99)          # inflation: cost rises near obstacles
            colour[inf] = np.stack([40 + data[inf] * 0, 40 + data[inf] * 0, 60 + data[inf] * 1.6], -1).astype(np.uint8)
            colour[data == 99] = (180, 120, 255)    # inscribed: the body would touch an obstacle here
            colour[data >= 100] = (255, 255, 255)   # lethal: the obstacle itself
            o = info.origin.position
            oyaw = yaw_of(info.origin.orientation)
            # affine: grid cell (col,row) -> map -> pixel
            res = info.resolution
            co, so = math.cos(oyaw), math.sin(oyaw)
            p0 = np.array(px(o.x, o.y), float)
            pc = np.array(px(o.x + co * res, o.y + so * res), float) - p0
            pr = np.array(px(o.x - so * res, o.y + co * res), float) - p0
            M = np.array([[pc[0], pr[0], p0[0]], [pc[1], pr[1], p0[1]]], np.float32)
            img = cv2.warpAffine(colour, M, (size, size), flags=cv2.INTER_NEAREST, borderValue=(0, 0, 0))

        if local is not None:   # live obstacles the controller sees right now (local costmap), orange
            li = local.info
            ld = np.asarray(local.data, np.int16).reshape(li.height, li.width)
            rows, cols = np.nonzero(ld >= 100)
            lyaw = yaw_of(li.origin.orientation)
            cl, sl = math.cos(lyaw), math.sin(lyaw)
            for rr_, cc_ in zip(rows, cols):
                gx, gy = (cc_ + 0.5) * li.resolution, (rr_ + 0.5) * li.resolution
                cv2.circle(img, px(li.origin.position.x + cl * gx - sl * gy, li.origin.position.y + sl * gx + cl * gy), 2, (0, 140, 255), -1)

        for r in (1, 2):   # 1 m and 2 m rings round the rover
            cv2.circle(img, px(rx, ry), int(r * self.scale), (50, 50, 50), 1)

        if scan is not None:
            try:
                try:
                    lx, ly, lyaw = self._tf2d('map', scan.header.frame_id, scan.header.stamp)
                except Exception:
                    lx, ly, lyaw = self._tf2d('map', scan.header.frame_id)
                rr = np.asarray(scan.ranges, np.float32)
                a = scan.angle_min + np.arange(len(rr)) * scan.angle_increment
                ok = np.isfinite(rr) & (rr > scan.range_min)
                xs = lx + rr[ok] * np.cos(a[ok] + lyaw)
                ys = ly + rr[ok] * np.sin(a[ok] + lyaw)
                for x, y in zip(xs, ys):
                    cv2.circle(img, px(x, y), 2, (0, 220, 0), -1)
            except Exception:
                pass

        for x, y in fr[::3]:
            cv2.circle(img, px(x, y), 1, (255, 0, 255), -1)

        if path is not None and len(path.poses) > 1:
            pts = np.array([px(p.pose.position.x, p.pose.position.y) for p in path.poses], np.int32)
            cv2.polylines(img, [pts], False, (0, 230, 255), 2)
            cv2.circle(img, tuple(int(v) for v in pts[-1]), 6, (0, 230, 255), 2)

        corners = [(rx + c * fx - s * fy, ry + s * fx + c * fy) for fx, fy in self.footprint]
        cv2.polylines(img, [np.array([px(x, y) for x, y in corners], np.int32)], True, (255, 255, 0), 2)
        cv2.arrowedLine(img, px(rx, ry), px(rx + 0.4 * c, ry + 0.4 * s), (255, 255, 0), 2, tipLength=0.3)

        txt = f'x {rx:+.2f} y {ry:+.2f} m  heading {math.degrees(ryaw):+.0f} deg  travelled {self.travelled:.2f} m'
        cv2.putText(img, txt, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.putText(img, 'white map obstacle  orange live obstacle  pink body-touch  red inflation  blue unknown  green scan  yellow path',
                    (8, size - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (200, 200, 200), 1)
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.jpg = buf.tobytes()

    def _serve(self, port):
        node = self

        class H(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path.startswith('/latest.jpg'):   # one still image, for the dashboard page
                    self.send_response(200 if node.jpg else 503)
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Cache-Control', 'no-store')
                    self.send_header('Access-Control-Allow-Origin', '*')
                    self.end_headers()
                    if node.jpg:
                        self.wfile.write(node.jpg)
                    return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=f')
                self.end_headers()
                try:
                    while True:
                        if node.jpg:
                            self.wfile.write(b'--f\r\nContent-Type: image/jpeg\r\n\r\n' + node.jpg + b'\r\n')
                        time.sleep(0.5)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *a):
                pass

        ThreadingHTTPServer(('0.0.0.0', port), H).serve_forever()


def main():
    rclpy.init()
    node = MapView()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
