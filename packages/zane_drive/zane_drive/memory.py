"""Short-term obstacle memory and scan-age correction for the simple run (2026-12-19, plan items F and TF timing).
Pure numpy, no ROS; used by forward_avoid. Points are 2-D, rover frame (base_link: x forward, y left).

Memory: close points (< max_range) from recent scans are kept for max_age_s and moved with the rover's own motion
(yaw change from the STM32's gyro, forward step from the commanded speed), so an obstacle that drops out of a scan
(sun) or leaves the lidar's view beside/behind the body is still there for the turn and curve checks.
Deliberately not a TF frame: base_link already has a parent (odom from the EKF); a second parent breaks the tree.
Aged out only (no clearing by missing returns: in sun, missing does not mean empty).
"""
import numpy as np


def move_points(pts, dyaw, dx):
    """Points seen before the rover drove dx forward and turned dyaw (+ left) -> the same points seen now."""
    if len(pts) == 0:
        return pts
    c, s = np.cos(dyaw), np.sin(dyaw)
    x, y = pts[:, 0] - dx, pts[:, 1]
    return np.column_stack((c * x + s * y, -s * x + c * y))


def age_correct(pts, yaw_rate, speed, age_s):
    """A scan is age_s old when it is used: move its points by the rotation/travel since then (whole-scan
    correction; per-beam deskew is not possible with sllidar's angle_compensate re-binning)."""
    return move_points(pts, yaw_rate * age_s, speed * age_s)


class ObstacleMemory:
    def __init__(self, cfg, max_age_s=1.5, max_range=1.2, max_points=3000):
        self.cfg, self.max_age, self.max_range, self.max_points = cfg, max_age_s, max_range, max_points
        self.pts = np.zeros((0, 2))
        self.t = np.zeros(0)

    def update(self, now, live, dyaw, dx):
        """Move stored points by the motion since the last update, drop old ones and ones that ended up inside the
        body (impossible, so motion drift), then add this scan's close points. Returns the remembered points that
        are not from this scan."""
        c = self.cfg
        old = move_points(self.pts, dyaw, dx)
        keep = now - self.t <= self.max_age
        inside = (old[:, 0] > c['back_x']) & (old[:, 0] < c['front_x']) & (np.abs(old[:, 1]) < c['half_width'])
        keep &= ~inside
        old, ot = old[keep], self.t[keep]
        live = np.asarray(live, float).reshape(-1, 2)
        close = live[np.hypot(live[:, 0], live[:, 1]) < self.max_range]
        pts = np.vstack((old, close))
        ts = np.concatenate((ot, np.full(len(close), now)))
        # one point per 5 cm cell, the newest (research: voxel de-duplication keeps the planner fast)
        cells = np.round(pts / 0.05).astype(np.int64)
        order = np.argsort(-ts, kind='stable')
        _, first = np.unique(cells[order], axis=0, return_index=True)
        keep_idx = np.sort(order[first])
        self.pts, self.t = pts[keep_idx][-self.max_points:], ts[keep_idx][-self.max_points:]
        return old
