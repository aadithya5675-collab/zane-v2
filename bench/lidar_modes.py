"""Which scan mode of the lidar sees most in the light of the day? About a minute, motors off, on the Pi:
  sudo systemctl stop zane-run; python3 ~/zane-v2/bench/lidar_modes.py [seconds per mode, 5]

Why: the arena is used by day, and on 2026-12-17 the lidar (Sensitivity mode) got 64 % of its beams back in the room and 4-15 % outside, minutes later.
All arena recordings so far are from dusk. Slamtec support names 'Stability' as the mode for outdoors (said of the A3; this A2M8 has it too, 2026-09-18).
Place the rover in the sun where it will start, one obstacle 1 m and one 2 m ahead of the lidar, 20-40 cm wide. Nobody within 3 m.
Table: degrees of the full circle with something between 0.3 and 8 m (its own parts left out), and of the 60 ahead: how many see something at 0.5-1.5 m and at
1.5-3 m. Then hold a board over the lidar so that its head is in the shade and run it again: if that helps much, a small roof is worth building.
The best mode goes into the run with: bench/arena_test.sh 1 '' lidar_mode:=<name>"""
import math
import os
import re
import signal
import subprocess
import sys
import time

import numpy as np

MODES = 'Sensitivity', 'Stability', 'Boost', 'Express', 'Standard'
BODY = (-0.535, 0.325, 0.245)                                   # laser_filter.yaml: its own parts


def look(r, a, lidar_y=0.053):
    """Ranges and their directions in the rover's frame -> degrees that see something: all round, ahead at 0.5-1.5 m, ahead at 1.5-3 m. Degrees and not
    beams: the modes have 360 to 1080 beams."""
    k = np.isfinite(r) & (r > 0.3) & (r < 8.0)
    r, a = r[k], a[k]
    x, y = r * np.cos(a), lidar_y + r * np.sin(a)
    own = (x > BODY[0]) & (x < BODY[1]) & (np.abs(y) < BODY[2])
    r, d = r[~own], np.degrees((a[~own] + math.pi) % (2 * math.pi) - math.pi).round().astype(int)
    ahead = np.abs(d) <= 30
    return tuple(len(np.unique(d[m])) for m in (ahead | True, ahead & (r >= 0.5) & (r < 1.5), ahead & (r >= 1.5) & (r < 3.0)))


def selftest():
    a = np.radians(np.arange(-180, 180, 0.5))
    r = np.full(len(a), np.inf)
    r[np.abs(a) < math.radians(5)] = 1.0                        # 11 degrees wide, 1 m ahead
    r[np.abs(a - 0.4) < math.radians(2)] = 2.0
    r[np.abs(np.abs(a) - math.pi) < math.radians(8)] = 0.45     # its own bucket
    n = look(r, a)
    assert 9 <= n[1] <= 11 and 3 <= n[2] <= 5 and n[0] == n[1] + n[2], n
    print('selftest ok')


def main(secs):
    import rclpy
    from sensor_msgs.msg import LaserScan
    if subprocess.run(['pgrep', '-f', 'sllidar_node'], stdout=subprocess.DEVNULL).returncode == 0:
        sys.exit('the lidar is in use: CH6 out of AUTO and sudo systemctl stop zane-run first')
    with open(os.path.join(os.path.dirname(__file__), '..', 'packages', 'zane_bringup', 'launch', 'run.launch.py')) as f:
        yaw = float(re.search(r"'lidar_yaw', default_value='([-.\d]+)'", f.read()).group(1))     # as it is mounted now
    rclpy.init()
    node, got = rclpy.create_node('lidar_modes'), []
    node.create_subscription(LaserScan, 'lidar_check', got.append, 10)
    print(f'{"mode":12s} {"scans":>5s} {"of 360 deg":>11s} {"ahead, 0.5-1.5 m":>17s} {"ahead, 1.5-3 m":>15s}   (of 61 deg ahead)')
    for mode in MODES:
        p = subprocess.Popen(['ros2', 'run', 'sllidar_ros2', 'sllidar_node', '--ros-args', '-r', 'scan:=lidar_check', '-p', 'channel_type:=serial',
                              '-p', 'serial_port:=/dev/rplidar', '-p', 'serial_baudrate:=115200', '-p', 'frame_id:=laser', '-p', 'angle_compensate:=true',
                              '-p', 'scan_frequency:=10.0', '-p', f'scan_mode:={mode}'], start_new_session=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        got.clear()
        end = time.monotonic() + 12.0                           # it takes a few seconds to turn up to speed
        while time.monotonic() < end and p.poll() is None:
            first = not got
            rclpy.spin_once(node, timeout_sec=0.2)
            if first and got:
                end = time.monotonic() + secs
        n = [look(np.asarray(m.ranges, float), m.angle_min + np.arange(len(m.ranges)) * m.angle_increment + yaw) for m in got]
        print(f'{mode:12s} {len(n):5d} ' + ('{:11.0f} {:17.0f} {:15.0f}'.format(*np.median(n, axis=0)) if n else 'nothing came: this lidar does not have the mode'), flush=True)
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(8)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
        time.sleep(1.5)
    print('zane-run is stopped. Arm it again with: sudo systemctl start zane-run   (CH6 must not be in AUTO)')


if __name__ == '__main__':
    if sys.argv[1:] == ['--selftest']:
        selftest()
    else:
        main(float(sys.argv[1]) if len(sys.argv) > 1 else 5.0)
