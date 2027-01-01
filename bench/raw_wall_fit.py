"""Fit the nearest flat wall in the RAW lidar frame. Prints wall normal angle and distance from the lidar."""
import math, sys
import numpy as np


def fit(r, a):
    """r: distances, a: their angles as the lidar counts them -> (distance, direction of the wall in deg, rms, points), None without a wall"""
    best = None
    for c in np.radians(np.arange(-180, 180, 2)):
        window = np.abs((a - c + math.pi) % (2 * math.pi) - math.pi) < math.radians(35)
        ok = window & np.isfinite(r) & (r < 1.2) & (r > 0.2)                # nearer, and with gaps: the rover's own rear parts. On 31 December they were taken for the
        if ok.sum() < max(40, 0.6 * window.sum()): continue                # wall and the lidar's direction came out 16 deg wrong
        P = np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]; ctr = P.mean(0); vt = np.linalg.svd(P - ctr)[2]
        nrm = np.array([-vt[0][1], vt[0][0]]); nrm = nrm if nrm @ ctr > 0 else -nrm
        rms = np.sqrt((((P - ctr) @ nrm) ** 2).mean()); dist = abs(ctr @ nrm)
        if rms < 0.01 and (best is None or dist < best[0]): best = (dist, math.degrees(math.atan2(nrm[1], nrm[0])), rms, ok.sum())
    return best


if __name__ == '__main__':
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(); n = Node("rawfit"); S = []
    n.create_subscription(LaserScan, "/scan_raw", lambda m: np.isfinite(m.ranges).any() and S.append(m), qos_profile_sensor_data)      # a turn without any echo (sun) has another number of rays
    while len(S) < 20: rclpy.spin_once(n, timeout_sec=0.5)
    m = S[-1]; R = np.array([np.array(s.ranges) for s in S]); r = np.nanmedian(np.where(np.isfinite(R), R, np.nan), 0)
    best = fit(r, m.angle_min + np.arange(len(r)) * m.angle_increment) or sys.exit("no flat wall")
    print("%s: nearest flat wall: normal at %.1f deg in lidar frame, %.3f m from lidar, rms %.4f m, %d points" % (sys.argv[1], best[1], best[0], best[2], best[3]))
