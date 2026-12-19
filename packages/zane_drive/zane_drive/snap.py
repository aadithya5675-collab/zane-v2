"""Snap to the start scan (operator 2026-12-20, research item 4; docs/research/agy_route_accuracy_2026-12-20.md).
Pure numpy, unit-tested. The lidar points seen at the start (odometry frame) are stored; when the rover is back near the
start, the live points (odometry frame, by the drifted pose) are aligned to them with a small 2D point-to-point ICP.
The result T maps drifted odometry coordinates to start-anchored ones; it is used only if enough points match closely.
Rules: arena walls may not be used for localization, so the stored points are limited to snap_range (off by default;
the operator turns it on where only interior obstacles are within that range)."""
import math

import numpy as np


def apply(T, pts):
    """T = (dx, dy, dth): rotate by dth about the origin, then shift. pts (N, 2) or one (x, y[, yaw]) pose."""
    dx, dy, dth = T
    c, s = math.cos(dth), math.sin(dth)
    p = np.asarray(pts, float)
    if p.ndim == 1:
        x, y = c * p[0] - s * p[1] + dx, s * p[0] + c * p[1] + dy
        return (x, y) if len(p) == 2 else (x, y, p[2] + dth)
    return np.column_stack((c * p[:, 0] - s * p[:, 1] + dx, s * p[:, 0] + c * p[:, 1] + dy))


def icp(src, dst, iters=30, gates=(0.40, 0.25, 0.15, 0.10)):
    """Align src (N, 2) to dst (M, 2). Returns (T, inliers, rms) with T = (dx, dy, dth) such that apply(T, src) ~ dst.
    Nearest neighbours by brute force (a few hundred points each). The match gate shrinks over the iterations."""
    src, dst = np.asarray(src, float).reshape(-1, 2), np.asarray(dst, float).reshape(-1, 2)
    T = (0.0, 0.0, 0.0)
    if len(src) < 3 or len(dst) < 3:
        return T, 0, math.inf
    inl, rms = 0, math.inf
    for k in range(iters):
        gate = gates[min(k * len(gates) // iters, len(gates) - 1)]
        p = apply(T, src)
        d2 = ((p[:, None, :] - dst[None, :, :]) ** 2).sum(axis=2)
        j = np.argmin(d2, axis=1)
        dmin = np.sqrt(d2[np.arange(len(p)), j])
        ok = dmin < gate
        inl = int(ok.sum())
        if inl < 3:
            return T, inl, math.inf
        a, b = p[ok], dst[j[ok]]
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        h = (a - ca).T @ (b - cb)
        dth = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(dth), math.sin(dth)
        t = cb - np.array([c * ca[0] - s * ca[1], s * ca[0] + c * ca[1]])
        # compose: new T = step o T
        x0, y0, th0 = T
        T = (c * x0 - s * y0 + t[0], s * x0 + c * y0 + t[1], th0 + dth)
        rms = float(np.sqrt(np.mean(dmin[ok] ** 2)))
        if abs(dth) < 1e-5 and np.hypot(*t) < 1e-4:
            break
    p = apply(T, src)
    d = np.sqrt(((p[:, None, :] - dst[None, :, :]) ** 2).sum(axis=2).min(axis=1))
    ok = d < gates[-1]
    return T, int(ok.sum()), float(np.sqrt(np.mean(d[ok] ** 2))) if ok.any() else math.inf


def accept(T, inliers, rms, cfg):
    """Use the correction only if it is well supported and plausible (a wrong snap is worse than none)."""
    return (inliers >= cfg['snap_min_points'] and rms <= cfg['snap_max_rms']
            and math.hypot(T[0], T[1]) <= cfg['snap_max_shift'] and abs(T[2]) <= math.radians(cfg['snap_max_deg']))
