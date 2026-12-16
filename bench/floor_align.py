"""Per-frame floor-plane calibration of a depth map (step 1 of the Fable 5.2 plan, 2026-12-16). No training.

The camera is level, 0.24 m above a flat floor, so a floor pixel at image row V (full 1536x864 frame) is at forward
distance z = h * fy / (V - cy). Each frame, the model's output on the floor near the rover is fitted to that geometry:
  metric models   : one scale s,         depth = s * raw
  relative models : 1/z = a * raw + b,    depth = 1 / (a * raw + b)   (raw is disparity-like)
If too few floor pixels agree (something on the floor, rover tilted), the last good fit is kept.
"""
import numpy as np

# fy: the 1536x864 mode is a centre CROP (3072x1728 binned 2x), not the full 102 deg view:
#     2.75 mm lens / (1.4 um x 2) = 982 px; confirmed from where the lidar line and brick bases fall in the frames.
# cy: horizon measured at row ~452 from the lidar line at 0.5 / 1 / 3 m (camera ~1 deg up), not the 432 centre.
CAM = {'h': 0.24, 'fy': 982.0, 'cy': 452.0, 'full_h': 864, 'full_w': 1536,
       'z_min': 0.35, 'z_max': 1.2,        # use floor between these distances (near field, where the geometry is reliable)
       'col_lo': 0.2, 'col_hi': 0.8,       # central columns only: the wide lens distorts the edges
       'inlier_tol': 0.15, 'min_inliers': 0.5}


def floor_depth_rows(H, cam=CAM):
    """Forward floor distance for each row of a depth map with H rows (nan above the horizon)."""
    V = (np.arange(H) + 0.5) * cam['full_h'] / H
    with np.errstate(divide='ignore', invalid='ignore'):
        z = cam['h'] * cam['fy'] / (V - cam['cy'])
    z[V <= cam['cy']] = np.nan
    return z


def fit(d, kind, cam=CAM):
    """Fit the per-frame calibration. Returns (params, inlier_fraction) or (None, frac) if the floor disagrees."""
    H, W = d.shape
    z = floor_depth_rows(H, cam)
    rows = np.where((z >= cam['z_min']) & (z <= cam['z_max']))[0]
    cols = slice(int(W * cam['col_lo']), int(W * cam['col_hi']))
    if len(rows) == 0:
        return None, 0.0
    raw = d[rows, cols]
    zz = np.broadcast_to(z[rows, None], raw.shape)
    ok = np.isfinite(raw) & (raw > 0)
    raw, zz = raw[ok], zz[ok]
    if raw.size < 50:
        return None, 0.0
    if kind == 'metric':
        s = np.median(zz / raw)
        inl = np.abs(s * raw / zz - 1) < cam['inlier_tol']
        if inl.mean() < cam['min_inliers']:
            return None, float(inl.mean())
        s = np.median(zz[inl] / raw[inl])
        return (s,), float(inl.mean())
    # relative: robust line fit of 1/z against raw (two passes)
    a, b = np.polyfit(raw, 1 / zz, 1)
    for _ in range(2):
        pred = 1 / np.maximum(a * raw + b, 1e-6)
        inl = np.abs(pred / zz - 1) < cam['inlier_tol']
        if inl.sum() < 50:
            break
        a, b = np.polyfit(raw[inl], 1 / zz[inl], 1)
    pred = 1 / np.maximum(a * raw + b, 1e-6)
    inl = np.abs(pred / zz - 1) < cam['inlier_tol']
    if inl.mean() < cam['min_inliers'] or a <= 0:
        return None, float(inl.mean())
    return (a, b), float(inl.mean())


def apply(d, kind, params):
    if kind == 'metric':
        return params[0] * d
    a, b = params
    return 1 / np.maximum(a * d + b, 1e-3)


class FloorAligner:
    """Keeps the last good fit when a frame's floor can't be trusted."""

    def __init__(self, kind, cam=CAM):
        self.kind, self.cam, self.params, self.frac = kind, cam, None, 0.0

    def __call__(self, d):
        p, self.frac = fit(d, self.kind, self.cam)
        if p is not None:
            self.params = p
        return None if self.params is None else apply(d, self.kind, self.params)
