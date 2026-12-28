#!/usr/bin/env python3
"""Bench test (operator 2026-12-19): drive straight until a lidar odometry topic says `distance` m, stop, report.
Not part of the rover's navigation. Needs stm_bridge with motors enabled and the STM32 in AUTO; zane-run stopped.
  python3 drive_distance.py [distance_m=1.0] [odom_topic=/odom_yalio] [speed=0.10]
speed is in planner units (cmd_vel), like forward_avoid (~2.3x real). The STM32 holds the heading (w = 0).
Negative speed reverses. Stops early if anything is within stop_ahead of the bumper in the driving direction in the rover's width, or after max(15 s, distance / 0.10 m/s).
After stopping it waits settle_s and prints the final distance from every odometry source it saw."""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32MultiArray

FRONT_X, BACK_X, HALF_W, STOP_AHEAD = 0.31, -0.55, 0.24, 0.45
LASER = (0.0, 0.0, -1.286)            # yaw: left wall 2026-12-27
MPS_PER_US, MIN_US = 0.00197, 80.0


class Drive(Node):
    def __init__(self, dist, topic, speed):
        super().__init__('drive_distance')
        self.dist, self.topic, self.speed = dist, topic, speed
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.start, self.last = {}, {}
        for t in (topic, '/odometry/filtered'):
            self.create_subscription(Odometry, t, lambda m, t=t: self.on_odom(t, m), 20)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, 'esc/pulse_us', self.on_pulse, 20)
        self.blocked, self.pulse_m, self.pulse_t, self.counting = False, 0.0, None, False

    def on_odom(self, t, m):
        p = m.pose.pose.position
        self.last[t] = (p.x, p.y)
        if self.counting and t not in self.start:
            self.start[t] = (p.x, p.y)

    def travelled(self, t):
        if t not in self.start or t not in self.last:
            return None
        return math.hypot(self.last[t][0] - self.start[t][0], self.last[t][1] - self.start[t][1])

    def on_scan(self, m):
        r = np.asarray(m.ranges, np.float32)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + LASER[2]
        ok = np.isfinite(r) & (r > m.range_min)
        x, y = LASER[0] + r[ok] * np.cos(a[ok]), LASER[1] + r[ok] * np.sin(a[ok])
        if self.speed < 0:                    # reversing: watch behind the bucket instead
            zone = (x < BACK_X) & (x > BACK_X - STOP_AHEAD)
        else:
            zone = (x > FRONT_X) & (x < FRONT_X + STOP_AHEAD)
        self.blocked = bool(np.any(zone & (np.abs(y) < HALF_W)))

    def on_pulse(self, m):
        now = time.monotonic()
        if len(m.data) == 2 and self.counting and self.pulse_t is not None:
            r, l = 1500 - m.data[0], 1500 - m.data[1]
            fwd = (r + l) / 2 if r * l > 0 else 0.0
            if abs(fwd) >= MIN_US:
                self.pulse_m += abs(fwd) * MPS_PER_US * (now - self.pulse_t)
        self.pulse_t = now

    def send(self, v):
        msg = Twist()
        msg.linear.x = v
        self.pub.publish(msg)


def spin_for(node, secs, v=None):
    end = time.monotonic() + secs
    while time.monotonic() < end:
        if v is not None:
            node.send(v)
        rclpy.spin_once(node, timeout_sec=0.05)


def main():
    dist = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    topic = sys.argv[2] if len(sys.argv) > 2 else '/odom_yalio'
    speed = float(sys.argv[3]) if len(sys.argv) > 3 else 0.10
    rclpy.init()
    n = Drive(dist, topic, speed)
    end = time.monotonic() + 10.0             # discovery on the Pi takes a few seconds
    while topic not in n.last and time.monotonic() < end:
        spin_for(n, 0.2, 0.0)
    spin_for(n, 1.0, 0.0)                     # settle, get a scan
    if topic not in n.last:
        print(f'no {topic} yet: is the scan matcher running? not driving'); return
    if n.blocked:
        print('something within 45 cm in the driving direction: not driving'); return
    n.counting = True
    spin_for(n, 0.3, 0.0)                     # take the start poses
    print(f'driving {dist:.2f} m by {topic} at cmd {speed:.2f} ...')
    limit = max(15.0, dist / 0.10)          # real speed ~0.18 m/s at cmd 0.10, so this leaves ~2x margin
    t0, why = time.monotonic(), 'distance reached'
    while True:
        d = n.travelled(topic)
        if d is not None and d >= dist:
            break
        if n.blocked:
            why = 'STOPPED: obstacle within 45 cm'; break
        if time.monotonic() - t0 > limit:
            why = f'STOPPED: timeout {limit:.0f} s'; break
        spin_for(n, 0.05, speed)
    spin_for(n, 3.0, 0.0)                     # stop and let it settle (coasting counts)
    print(f'{why} after {time.monotonic() - t0 - 3.0:.1f} s')
    for t in (topic, '/odometry/filtered'):
        d = n.travelled(t)
        print(f'  {t:12s} final distance: ' + ('no data' if d is None else f'{d:.3f} m'))
    print(f'  pulses       estimate:       {n.pulse_m:.3f} m (no slip)')
    print('measure the real distance with the tape and compare.')
    spin_for(n, 0.5, 0.0)


if __name__ == '__main__':
    main()
