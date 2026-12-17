"""Lidar labels for the frames recorded during a drive (PLAN_2026-12-17 D3). Laptop, no ROS (mcap + mcap-ros2-support).

  .venv\\Scripts\\python label_bag.py run_20261217_102330 [more runs ...]

Reads  data\\depth\\<run>\\<unix_ns>.jpg  and  data\\bags\\<run>\\*.mcap
Writes data\\depth_labeled\\<run>\\NNNN.jpg + NNNN.npz in the format of bench/collect.py (ranges, angle_min, angle_inc,
u, v, z, calib, stamp) plus pose (x, y, yaw from /odometry/filtered), yaw_rate (deg/s), yaw_src, dt (frame name - scan
header.stamp, s) and src (original frame name).
`ranges` is the raw scan; u, v, z are what survived the label filters (rebuild them if the calibration changes).

Differences from the plan, forced by the 2026-12-17 bags:
- /imu/data is FROZEN in every run (gyro and accel are one constant value), so /odometry/filtered yaw is only that
  constant integrated. Yaw rate then comes from /cmd_vel (commanded pivot) instead of the gyro, and the pose in the npz
  is not trustworthy. If the gyro is alive in a later bag it is used.
- No pitch/roll gate: lidar and camera are bolted to the same body, so the lidar point's pixel does not move when the
  rover tilts. Tilt only matters for floor labels, and those are not used on sand.
- Near-duplicates are found from the pictures (thumbnail difference to the last kept frame), not from odometry.
"""
import glob
import json
import os
import shutil
import sys

import cv2
import numpy as np
from mcap_ros2.reader import read_ros2_messages

HERE = os.path.dirname(os.path.abspath(__file__))
DATA = os.path.join(HERE, '..', 'data')

# bench/collect.py CALIB and project(), copied: collect.py imports rclpy, which the laptop does not have.
CALIB = {'lidar_yaw': 0.264, 'lidar_x': 0.0, 'lidar_y': 0.038, 'cam_x': 0.23, 'cam_y': 0.0,
         'fx': 982.0, 'fy': 982.0, 'cx': 768.0, 'cy': 452.0, 'dh': 0.048, 'w': 1536, 'h': 864}

MAX_DT = 0.050        # frame name vs scan header.stamp (s)
MAX_YAW_RATE = 3.0    # deg/s, largest |yaw rate| from 0.6 s before to 0.2 s after the frame (covers the coast after a pivot)
MIN_DIFF = 2.0        # mean |difference| of 64x36 grey thumbnails (0..255) to the last kept frame; standing still gives 0.5-1.7
JUMP = 0.30           # m between neighbouring valid beams -> both dropped (object edge)
Z_MIN = 0.35          # nearer returns are the robot's own body
BLANK = 30.0          # Laplacian variance below this = blank frame (rover against the white wall)
NEAR = 0.60           # m from the camera: anything this close in view -> drop the frame's labels (parallax, below)
BODY = (-0.55, 0.34, 0.26)   # base_link box x min/max, |y| max: the rover outline (+3 cm), so self-hits are not 'near'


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


def near_in_view(ranges, angle_min, angle_inc, c=CALIB, near=NEAR):
    """True if a real return (outside the rover outline) is closer than `near` to the camera and inside its view.
    The lidar is 0.23 m behind the camera: past the edge of an object this close it sees the background, which then
    lands on the object in the photo (2026-12-17: 6.6 m labels on a tree trunk 0.15 m from the camera)."""
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(len(r)) * angle_inc + c['lidar_yaw']
    ok = np.isfinite(r) & (r > 0.05)
    X, Y = c['lidar_x'] + r[ok] * np.cos(a[ok]), c['lidar_y'] + r[ok] * np.sin(a[ok])
    outside = (X < BODY[0]) | (X > BODY[1]) | (np.abs(Y) > BODY[2])
    xc, yc = X - c['cam_x'], Y - c['cam_y']
    in_view = (xc > 0) & (np.abs(yc) < np.tan(np.radians(43)) * xc)   # half-FOV 38 deg + 5 deg margin
    return bool(np.any(outside & in_view & (np.hypot(xc, yc) < near)))


def drop_jumps(ranges, jump=JUMP):
    """nan the beams on either side of a range jump. Neighbour = next VALID beam at most 3 beams (1 deg) away:
    in sunlight most beams are missing, so strictly adjacent beams are rare."""
    r = np.array(ranges, float)
    r[~np.isfinite(r) | (r <= 0.05)] = np.nan
    idx = np.where(np.isfinite(r))[0]
    out = r.copy()
    if len(idx) > 1:
        near = np.diff(idx) <= 3
        bad = near & (np.abs(np.diff(r[idx])) > jump)
        out[idx[:-1][bad]] = np.nan
        out[idx[1:][bad]] = np.nan
    return out


def t(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw_of(q):
    return np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(path):
    scans, imu, odo, cmd = [], [], [], []
    for m in read_ros2_messages(path, topics=['/scan_raw', '/imu/data', '/odometry/filtered', '/cmd_vel']):
        r, topic = m.ros_msg, m.channel.topic
        if topic == '/scan_raw':
            scans.append((t(r.header.stamp), np.array(r.ranges, np.float32), r.angle_min, r.angle_increment))
        elif topic == '/imu/data':
            imu.append((t(r.header.stamp), r.angular_velocity.z))
        elif topic == '/cmd_vel':
            cmd.append((m.log_time_ns * 1e-9, r.angular.z))
        else:
            p = r.pose.pose
            odo.append((t(r.header.stamp), p.position.x, p.position.y, yaw_of(p.orientation)))
    imu, cmd = np.array(imu), np.array(cmd)
    if imu[:, 1].std() > 0:
        return scans, imu, np.array(odo), 'gyro'
    return scans, cmd, np.array(odo), 'cmd_vel'       # shortcut: frozen IMU, commanded yaw rate; upgrade = fix the IMU



def label_run(run):
    frames = sorted(glob.glob(os.path.join(DATA, 'depth', run, '*.jpg')))
    scans, rate, odo, yaw_src = read_bag(glob.glob(os.path.join(DATA, 'bags', run, '*.mcap'))[0])
    st = np.array([s[0] for s in scans])
    out = os.path.join(DATA, 'depth_labeled', run)
    shutil.rmtree(out, ignore_errors=True)
    os.makedirs(out)
    why = dict(yaw_src=yaw_src, frames=len(frames), no_scan=0, turning=0, blank=0, close_object=0, duplicate=0, kept=0,
               labels=0, with5=0)
    last = None
    for f in frames:
        ft = int(os.path.basename(f)[:-4]) * 1e-9
        i = int(np.argmin(np.abs(st - ft)))
        if abs(st[i] - ft) > MAX_DT:
            why['no_scan'] += 1
            continue
        w = (rate[:, 0] > ft - 0.6) & (rate[:, 0] < ft + 0.2)
        yaw_rate = float(np.degrees(np.abs(rate[w, 1]).max())) if w.any() else 0.0   # no cmd_vel yet = not driving
        if yaw_rate > MAX_YAW_RATE:
            why['turning'] += 1
            continue
        grey = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if cv2.Laplacian(grey, cv2.CV_64F).var() < BLANK:
            why['blank'] += 1
            continue
        if near_in_view(*scans[i][1:]):
            why['close_object'] += 1
            continue
        thumb = cv2.resize(grey, (64, 36), interpolation=cv2.INTER_AREA).astype(np.float32)
        if last is not None and np.abs(thumb - last).mean() < MIN_DIFF:
            why['duplicate'] += 1
            continue
        last = thumb
        pose = odo[np.argmin(np.abs(odo[:, 0] - ft)), 1:]
        _, ranges, amin, ainc = scans[i]
        u, v, z = project(drop_jumps(ranges), amin, ainc)
        keep = z > Z_MIN
        u, v, z = u[keep], v[keep], z[keep]
        name = f'{why["kept"]:04d}'
        shutil.copyfile(f, os.path.join(out, name + '.jpg'))
        np.savez_compressed(os.path.join(out, name + '.npz'), ranges=ranges, angle_min=amin, angle_inc=ainc,
                            u=u, v=v, z=z, calib=json.dumps(CALIB), stamp=ft, pose=pose, yaw_rate=yaw_rate,
                            yaw_src=yaw_src, dt=ft - st[i], src=os.path.basename(f))
        why['kept'] += 1
        why['labels'] += len(z)
        why['with5'] += len(z) >= 5
    print(run, why, flush=True)


if __name__ == '__main__':
    r = np.full(20, 2.0)
    r[10:] = 3.0
    r[[3, 4]] = np.inf
    d = drop_jumps(r)
    assert np.isnan(d[[3, 4, 9, 10]]).all() and np.isfinite(d[[0, 2, 5, 8, 11, 19]]).all(), d   # self-check
    beam = lambda deg, rng: (np.array([rng]), np.radians(deg) - CALIB['lidar_yaw'], 0.0)   # one beam at base_link angle
    assert near_in_view(*beam(0, 0.70))            # 0.47 m ahead of the camera
    assert not near_in_view(*beam(0, 1.00))        # 0.77 m: fine
    assert not near_in_view(*beam(0, 0.30))        # inside the rover outline (self-hit)
    assert not near_in_view(*beam(90, 0.40))       # beside the rover, out of the camera's view
    for run in sys.argv[1:]:
        label_run(run)
