"""Position in the open sand arena (operator 2026-12-22): heading = the STM32 gyro, distance = lidar.

Why: in the arena few rays return, and yalio (no motion hint, no limit on a bad step) lost its heading by 99-280 deg and
jumped up to 1.2 m, so routes turned the wrong way. Here each scan is only shifted (never rotated): every shift the wheels
could have made since the last scan is tried on the key scans of the last metre, and the best fit is taken. Sand can slow
the rover down but not push it: a step is never longer than the same motor power gives on a hard floor (+ 20 %).
Local odometry only: nothing older than the last `keys` key scans is kept.
19 bags of 2026-12-22 (bench/gyro_odom_replay.py): room 2 cm off yalio after 5 s, 4 cm after 10 s; arena, how well a scan
lands on those of 2-8 s before: 5 cm, yalio 13 cm. Tried and rejected: kinematic-icp, Cartographer, csm, yalio at 8 m, and
matching point to point (docs/ANALYSIS_arena_2026-12-22.md).

/scan, /stm/yaw, /esc/pulse_us -> /odom_gyro. Goes silent (whoever needs the position must stop) when
  - no scan has fitted the key scans for max_lost_s: fewer than min_pts points, or under min_share of them within 6 cm of the map
    (sand: half of a scan fits, 95 % of the scans over 17 %; room: 90 %). Once it stands, its guess of where that is counts
  - the lidar keeps contradicting the gyro (gyro fault: once, run 20261222_010450, the yaw was plainly wrong; there 10 checks in a row
    disagree without walls, 75 with; at most 1 and 3 in 22 good runs). That is for good.
"""
import math
from collections import deque

import cv2
import numpy as np

RES = 0.02                              # m, matching grid
PAD = 14                                # cells round the scan: more than one step can move it
FLOOR_K, FLOOR_DEAD = 0.0034, 63.0      # hard floor, m/s = K * (us - DEAD): 0.10 at 93 us, 0.55 at 225 (6 room bags)
SAND_K, SAND_DEAD = 0.0037, 104.0       # sand (15 arena bags): 0.01 m/s at 93 us, 0.17 at 155, 0.45 at 225


def on_wall(p, long=1.5, jump=1.2, rng=np.random.default_rng(0)):
    """Mask of the points on a straight run of `long` m or more, holes up to `jump` m allowed: arena walls. The rulebook forbids the autonomy to
    use them, so gyro_odom does not look at them. Rocks, mounds, posts and the column are shorter and stay."""
    p, wall, left = np.asarray(p, float), np.zeros(len(p), bool), np.ones(len(p), bool)
    for _ in range(12):
        k = np.flatnonzero(left)
        if len(k) < 8:
            break
        q = p[k[::max(1, len(k) // 150)]]
        a, b = q[rng.integers(len(q), size=(2, 100))]                 # lines through two points each; the one with most points on it counts
        d = b - a
        n = np.hypot(*d.T)
        a, d = a[n > 0.4], d[n > 0.4] / n[n > 0.4, None]
        if not len(a):
            break
        i = (np.abs((q[:, 0] - a[:, :1]) * d[:, 1:] - (q[:, 1] - a[:, 1:]) * d[:, :1]) < 0.04).sum(1).argmax()
        r = p - a[i]
        near = np.abs(r[:, 0] * d[i, 1] - r[:, 1] * d[i, 0]) < 0.07
        at = r @ d[i]
        on = np.flatnonzero(near & left)
        on = on[at[on].argsort()]
        part = max(np.split(on, np.flatnonzero(np.diff(at[on]) > jump) + 1), key=lambda j: at[j[-1]] - at[j[0]] if len(j) else 0)
        left[part] = False
        if len(part) >= 8 and at[part[-1]] - at[part[0]] >= long:
            wall |= near                                              # and what else lies on that line
            left &= ~near
    return wall


class GyroOdom:
    def __init__(self, keys=15, key_m=0.12, key_scans=8, max_pts=250, trunc=0.12, prior=0.01, min_pts=5, side=0.03, side_straight=0.01, pivot_x=-0.12,
                 min_us=80.0, fault_deg=8, fault_checks=8, min_share=0.15, max_lost_s=3.0, link=0.30, walls=False):
        self.key_m, self.key_scans, self.max_pts, self.trunc, self.prior = key_m, key_scans, max_pts, trunc, prior
        self.min_pts, self.side, self.min_us, self.link = min_pts, side, min_us, link
        self.side_straight, self.pivot_x, self.walls = side_straight, pivot_x, walls
        self.fault_deg, self.fault_checks, self.min_share, self.max_lost_s = fault_deg, fault_checks, min_share, max_lost_s
        self.keys = deque(maxlen=keys)                # key scans, world frame
        self.xy, self.step, self.yaw = np.zeros(2), np.zeros(2), None
        self.n, self.last_key = 0, (0, np.zeros(2), 0.0)
        self.matched, self.fault, self.lost_s = False, False, 0.0     # lost_s: driven this long without a scan that fits
        self.profiles = deque(maxlen=6)               # (points, yaw, position) of the last scans, for the gyro check
        self.contra, self.checked = 0, 0              # checks in a row in which the lidar contradicts the gyro; scan number of the last one

    def update(self, pts, yaw, us, dt):
        """pts (N, 2) rover frame, yaw (rad, unwrapped) at the scan, us = forward pulse offset (0 = turning on the spot or
        standing), dt s since the last scan. Returns (x, y, yaw)."""
        pts = np.asarray(pts, float).reshape(-1, 2)
        if not self.walls:
            pts = pts[~on_wall(pts)]
        self._step(pts, yaw, us, dt)
        self._check_gyro(pts, yaw)
        return self.xy[0], self.xy[1], yaw

    def _step(self, pts, yaw, us, dt):
        full, pts = pts, pts[::max(1, math.ceil(len(pts) / self.max_pts))]
        turned = 0.0 if self.yaw is None else yaw - self.yaw
        self.yaw, self.matched, self.n = yaw, False, self.n + 1
        body = np.array([[math.cos(yaw), math.sin(yaw)], [-math.sin(yaw), math.cos(yaw)]])   # rows: ahead, left
        w = pts @ body
        if not self.keys:
            self._keep(full @ body)
            return
        driving = abs(us) >= self.min_us
        if not driving and abs(turned) < 0.003:           # standing still: no creep from matching noise
            self.step = np.zeros(2)
            if self.lost_s:                               # nor any more lost: it goes on from here. Else a route would never move again
                self.lost_s = 0.0
                self._keep(full @ body + self.xy)
            return
        top = 1.2 * FLOOR_K * (abs(us) - FLOOR_DEAD) * dt if driving else 0.0
        slack, side = (0.025, self.side) if abs(turned) >= 0.01 else (0.01, self.side_straight)      # turning shifts it a little
        lo, hi = (-slack, top + slack) if us >= 0 else (-top - slack, slack)
        # guess: between the last step and what this power gives in sand. It only counts where the view does not tell (long bare
        # walls beside it): with the last step alone it stayed at 0 there from a standing start
        law = math.copysign(SAND_K * max(abs(us) - SAND_DEAD, 0.0), us) * dt if driving else 0.0
        about = self.pivot_x * np.array([math.cos(turned) - 1, -math.sin(turned)])          # it turns round a point behind base_link
        move = np.clip(0.5 * (body @ self.step + about) + (0.5 * law, 0.0), (lo, -side), (hi, side))
        move = self._search(w, body, move, lo, hi, side)
        self.lost_s = 0.0 if self.matched else self.lost_s + dt
        d = move @ body
        self.xy = self.xy + d
        self.step = 0.5 * self.step + 0.5 * d
        if not self.matched and self.lost_s <= self.max_lost_s:
            return                                        # a guessed place gets on the map only when nothing on it fits any more
        if np.hypot(*(self.xy - self.last_key[1])) > self.key_m or self.n - self.last_key[0] >= self.key_scans \
                or abs(yaw - self.last_key[2]) > 0.17:
            self._keep(full @ body + self.xy)

    def _keep(self, w):
        """Key scan, neighbouring points joined to lines: the beams hit a long wall at the same angles every time, so with points
        alone 'did not move' always fits best there (a corridor read 0 m for 2.8 m driven)."""
        d = np.diff(w, axis=0)
        gap = np.hypot(*d.T)
        # one surface: close together, or (a wall seen at a shallow angle, points up to 2 m apart) both ends on a straight run
        two = d[:-1] + d[1:]
        bend = np.abs(d[:-1, 0] * two[:, 1] - d[:-1, 1] * two[:, 0]) / np.maximum(np.hypot(*two.T), 1e-6)
        run = np.concatenate(([False], bend < 0.03, [False]))
        n = np.where((gap < self.link) | (run[:-1] & run[1:] & (gap < 2.0)), np.ceil(gap / RES), 1).astype(int)
        i = np.repeat(np.arange(len(d)), n)
        f = (np.arange(len(i)) - np.repeat(np.cumsum(n) - n, n)) / n[i]
        self.keys.append(np.vstack((w[i] + f[:, None] * d[i], w[-1:])))
        self.last_key = (self.n, self.xy.copy(), self.yaw)

    def _search(self, w, body, guess, lo, hi, side):
        """The (ahead, left) step within the limits that lays the scan best on the key scans; the guess if too few points."""
        if len(w) < self.min_pts:
            return guess
        near = w + self.xy
        o = np.floor(near.min(0) / RES).astype(int) - PAD
        size = np.floor(near.max(0) / RES).astype(int) + PAD + 1 - o
        ij = np.floor(np.vstack(self.keys) / RES).astype(int) - o
        ij = ij[((ij >= 0) & (ij < size)).all(1)]
        if len(ij) < self.min_pts:
            return guess
        img = np.ones((size[1], size[0]), np.uint8)
        img[ij[:, 1], ij[:, 0]] = 0
        far = np.minimum(cv2.distanceTransform(img, cv2.DIST_L2, 5) * RES, self.trunc).ravel()   # m to the nearest map point

        def cost(steps):
            q = (near[None] + (steps @ body)[:, None] - o * RES) / RES - 0.5
            f = np.floor(q).astype(np.int32)
            a, b = np.moveaxis(q - f, -1, 0)
            f = np.clip(f, 0, size - 2)
            j = f[..., 1] * size[0] + f[..., 0]
            d = (1 - b) * ((1 - a) * far[j] + a * far[j + 1]) + b * ((1 - a) * far[j + size[0]] + a * far[j + size[0] + 1])
            return d.mean(1) + self.prior * np.abs(steps - guess) @ np.array([1.0, 1.5]), (d < 0.06).mean(1)
        g = np.meshgrid(np.arange(lo, hi + 0.015, 0.015), np.linspace(-side, side, 2 * math.ceil(side / 0.015 - 1e-9) + 1))
        steps = np.stack(g, -1).reshape(-1, 2)
        best = steps[cost(steps)[0].argmin()]
        g = np.meshgrid(np.arange(-3, 4) * 0.004, np.arange(-3, 4) * 0.004)
        steps = np.vstack((np.clip(best + np.stack(g, -1).reshape(-1, 2), (lo, -side), (hi, side)), guess))
        c, share = cost(steps)
        i = c.argmin()
        self.matched = bool(share[i] >= max(self.min_share, (self.min_pts - 1) / len(w)))      # of few points nearly all must fit
        return steps[i] if self.matched else guess

    @staticmethod
    def _ranges(pts):
        prof = np.full(360, np.nan)
        prof[np.degrees(np.arctan2(pts[:, 1], pts[:, 0])).round().astype(int) % 360] = np.hypot(pts[:, 0], pts[:, 1])
        return prof

    def _check_gyro(self, pts, yaw):
        """Which rotation makes this scan look like the one 5 scans (~0.4 s) ago? A clearly better one than the gyro's, more than
        fault_deg away from it, contradicts the gyro. The old scan is looked at from where the rover is now: a rock passed at 1 m
        otherwise looks like 10 deg of turning."""
        self.profiles.append((pts, yaw, self.xy.copy()))
        if len(self.profiles) < 6:
            return
        old, old_yaw, xy = self.profiles[0]
        gyro = int(round(math.degrees(yaw - old_yaw)))
        turn = np.arange(-45, 46)
        if abs(gyro) > 43:
            return
        c, s = math.cos(old_yaw), math.sin(old_yaw)
        prof, old = self._ranges(pts), self._ranges(old - (self.xy - xy) @ np.array([[c, -s], [s, c]]))
        d = np.abs(prof[(np.arange(360)[None] - turn[:, None]) % 360] - old[None])
        n = np.isfinite(d).sum(1)
        cost = np.where(n > 40, np.nansum(np.minimum(d, 0.5), 1) / np.maximum(n, 1), np.inf)
        near = cost[np.abs(turn - gyro) <= 2].min()
        best = int(cost.argmin())
        if np.isfinite(near):
            if self.n - self.checked > 13:                # over 1 s without a check (sand: 8 of 10 scans show too little): not in a row
                self.contra = 0
            self.checked = self.n
            self.contra = self.contra + 1 if abs(turn[best] - gyro) > self.fault_deg and cost[best] < 0.6 * near else 0
            self.fault |= self.contra >= self.fault_checks


def heading_at(yaw, t):
    """Heading at time t from the gyro readings [(time, unwrapped yaw)] received so far, carried on at the last rate (at most 0.15 s):
    the newest of them is up to 0.1 s old, 2-6 deg in a turn."""
    (t0, y0), (t1, y1) = yaw[-2], yaw[-1]
    if t >= t1:
        return y1 + (y1 - y0) / max(t1 - t0, 1e-3) * min(t - t1, 0.15)
    return float(np.interp(t, [q[0] for q in yaw], [q[1] for q in yaw]))


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32, Int32MultiArray
    from tf2_ros import Buffer, TransformListener

    class GyroOdomNode(Node):
        def __init__(self):
            super().__init__('gyro_odom')
            self.r_min = self.declare_parameter('range_min', 0.30).value
            self.r_max = self.declare_parameter('range_max', 8.0).value
            self.odo = GyroOdom(walls=self.declare_parameter('use_walls', False).value)
            self.yaw = deque(maxlen=20)                # (t, unwrapped yaw)
            self.us, self.peak, self.scan_t = 0.0, 0.0, None   # forward power now; the strongest since the last scan
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.pub = self.create_publisher(Odometry, 'odom_gyro', 10)
            self.create_subscription(Float32, 'stm/yaw', self._on_yaw, 20)
            self.create_subscription(Int32MultiArray, 'esc/pulse_us', self._on_pulses, 20)
            self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_yaw(self, m):
            y = float(m.data)
            if self.yaw:
                y = self.yaw[-1][1] + (y - self.yaw[-1][1] + math.pi) % (2 * math.pi) - math.pi
            self.yaw.append((self._now(), y))

        def _on_pulses(self, m):
            if len(m.data) == 2:
                r, l = 1500 - m.data[0], 1500 - m.data[1]
                self.us = (r + l) / 2 if r * l > 0 else 0.0
                self.peak = max(self.peak, self.us, key=abs)

        def _on_scan(self, m):
            now = self._now()
            if self.odo.fault or len(self.yaw) < 2 or now - self.yaw[-1][0] > 0.2:
                return                                 # no trustworthy heading: say nothing, the route stops
            try:
                t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
            except Exception:
                return
            dt = 0.077 if self.scan_t is None else min(max(now - self.scan_t, 0.02), 0.3)
            us, self.peak, self.scan_t = self.peak, self.us, now
            lyaw = 2 * math.atan2(t.rotation.z, t.rotation.w)
            r = np.asarray(m.ranges, float)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment + lyaw
            ok = np.isfinite(r) & (r > self.r_min) & (r < self.r_max)
            pts = np.column_stack((t.translation.x + r[ok] * np.cos(a[ok]), t.translation.y + r[ok] * np.sin(a[ok])))
            x, yy, th = self.odo.update(pts, heading_at(self.yaw, now - 0.037), us, dt)       # a scan arrives when its turn is complete
            if self.odo.fault:
                self.get_logger().error('the lidar keeps contradicting the gyro: no position any more, the route stops')
                return
            if self.odo.lost_s > self.odo.max_lost_s:
                self.get_logger().warn('no scan fits what was seen before: position unknown', throttle_duration_sec=2.0)
                return
            o = Odometry()
            o.header.stamp = m.header.stamp
            o.header.frame_id, o.child_frame_id = 'odom_gyro', 'base_link'
            o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(yy)
            o.pose.covariance[0] = float(self.odo.lost_s)          # 0 = measured, else guessed from the power for so many seconds
            o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
            self.pub.publish(o)

    rclpy.init()
    node = GyroOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
