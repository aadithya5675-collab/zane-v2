"""Per-frame ground-plane calibration of a depth map, with roll/pitch (2026-12-17). numpy only; no training.

A flat ground seen from a pinhole camera at height h has inverse depth LINEAR in the normalised image coordinates:
    1/z = (nx*x + ny*y + nz) / h        x = (u-cx)/fx, y = (v-cy)/fy, n = unit ground normal in the camera frame
So a plane  q ~ A*x + B*y + C  is fitted by RANSAC to the model output q on the lower part of the picture
(q = raw for relative/disparity models, q = 1/raw for metric models) and then 1/z = s*q + t over the whole picture.

The plane gives 3 numbers but (s, t, pitch, roll) are 4: a disparity shift t cannot be told from camera pitch by the
ground alone. So one more fact is needed:
    mode 'scale' : t = 0. s = 1/(h*|A,B,C|). Pitch and roll come out of the fit.
    mode 'affine': pitch is known (0 = horizon at row cy, or pitch_deg from the IMU). s = cos(p)/(h*|A,B|),
                   t = -sin(p)/h - s*C. Roll is free.
    mode 'auto'  : 'affine', unless that would put the farthest thing in the picture (lowest q) behind infinity
                   (1/z < 0). Then that thing IS at infinity (sky): t = -s*q_far, pitch and roll from the fit.
                   Default when no pitch is given. Errs on the near side when the nose is up.
If the ground is hidden or the fit is not ground-like, the last good (s, t) is kept.

Self-test:  python ground_align.py
"""
import numpy as np

CAM = {'h': 0.24, 'fx': 982.0, 'fy': 982.0, 'cx': 768.0, 'cy': 452.0, 'full_w': 1536, 'full_h': 864,
       'row_lo': 0.58,          # fit on rows below this fraction of the height (nominal floor nearer than ~5 m)
       'stride': 3,             # use every 3rd pixel
       'iters': 150,            # RANSAC hypotheses
       'tol': 0.08,             # inlier: |q/plane - 1| < tol
       'min_inliers': 0.35,     # of the candidate pixels
       'max_tilt': 12.0,        # deg, roll (and pitch in 'scale' mode)
       'z_max': 20.0}
# Median (s, t) over the 2026-12-17 outdoor runs (917 frames, train/out/ft3/calib.json): start value before the first good
# fit. s of Metric-Outdoor-Small stays within about +-12 % from frame to frame; the relative model's does not (x2).
START = {'dav2_metric_outdoor_small': (15.1, -0.35), 'dav2_small_relative': (0.31, 0.0)}
_grid = {}


def grid(H, W, cam=CAM):
    """Normalised image coordinates (x right, y down) of each pixel centre of an HxW map of the full frame."""
    key = (H, W, cam['fx'], cam['fy'], cam['cx'], cam['cy'])
    if key not in _grid:
        x = ((np.arange(W) + 0.5) * cam['full_w'] / W - cam['cx']) / cam['fx']
        y = ((np.arange(H) + 0.5) * cam['full_h'] / H - cam['cy']) / cam['fy']
        _grid[key] = np.meshgrid(x.astype(np.float32), y.astype(np.float32))
    return _grid[key]


def fit(raw, kind, mode=None, cam=CAM, rng=None, pitch_deg=None):
    """raw: (H,W) model output. kind: 'rel' (bigger = nearer) or 'metric' (metres, any scale).
    Returns a dict: ok, s, t (1/z = s*q + t), inliers (fraction), pitch, roll (deg; + pitch = nose up), sky (auto used the sky),
    plane (A, B, C of the fitted ground, absent when there were too few pixels)."""
    mode = mode or ('auto' if pitch_deg is None else 'affine')
    rng = rng or np.random.default_rng(0)
    H, W = raw.shape
    X, Y = grid(H, W, cam)
    st = cam['stride']
    sl = (slice(int(H * cam['row_lo']), None, st), slice(st // 2, None, st))
    q = raw[sl].astype(np.float64).ravel()
    if kind == 'metric':
        q = 1 / np.maximum(q, 1e-6)
    x, y = X[sl].ravel(), Y[sl].ravel()
    allq = raw[::st, ::st] if kind == 'rel' else 1 / np.maximum(raw[::st, ::st], 1e-6)
    q_far = float(np.percentile(allq, 0.5))                      # the farthest thing in the whole picture
    good = np.isfinite(q) & (q > 0)
    q, x, y = q[good], x[good], y[good]
    res = {'ok': False, 's': None, 't': 0.0, 'inliers': 0.0, 'pitch': 0.0, 'roll': 0.0, 'sky': False}
    if q.size < 100:
        return res
    P = np.stack([x, y, np.ones_like(x)], 1)                     # (n,3)
    idx = rng.integers(0, q.size, (cam['iters'], 3))
    idx = idx[np.abs(np.linalg.det(P[idx])) > 1e-9]              # drop samples with a repeated / collinear pixel
    if len(idx) == 0:
        return res
    abc = np.linalg.solve(P[idx], q[idx][..., None])[..., 0]     # planes through 3 random pixels
    tilt = np.tan(np.radians(cam['max_tilt']))

    def groundlike(p):                                           # disparity must grow downwards, limited roll / pitch
        A, B, C = p[..., 0], p[..., 1], p[..., 2]
        g = (B > 0) & (np.abs(A) < tilt * B)
        return g & (np.abs(C) < tilt * B) if mode == 'scale' else g

    abc = abc[groundlike(abc)]
    if len(abc) == 0:
        return res
    pred = abc @ P.T                                             # (k,n)
    inl = np.abs(q[None] - pred) < cam['tol'] * np.abs(pred)
    p = abc[inl.sum(1).argmax()]
    for _ in range(2):                                           # least-squares polish on the inliers
        pr = P @ p
        m = np.abs(q - pr) < cam['tol'] * np.abs(pr)
        if m.sum() < 50:
            return res
        p = np.linalg.lstsq(P[m], q[m], rcond=None)[0]
    pr = P @ p
    m = np.abs(q - pr) < cam['tol'] * np.abs(pr)
    A, B, C = p
    res['inliers'] = float(m.mean())
    res['plane'] = (float(A), float(B), float(C))                # q on the ground = A*x + B*y + C
    res['roll'] = float(np.degrees(np.arctan2(A, B)))
    p0 = np.radians(pitch_deg or 0.0)
    if mode == 'auto' and C > q_far:                             # pitch-0 fit would send the far pixels behind infinity
        mode, C, res['sky'] = 'scale', C - q_far, True
    nrm = np.linalg.norm([A, B, C])
    if mode == 'scale':
        res['s'] = 1 / (cam['h'] * nrm)
        res['t'] = -res['s'] * q_far if res['sky'] else 0.0
        res['pitch'] = float(np.degrees(np.arcsin(-C / nrm)))
    else:
        res['s'] = np.cos(p0) / (cam['h'] * np.hypot(A, B))
        res['t'] = float(-np.sin(p0) / cam['h'] - res['s'] * C)
        res['pitch'] = float(pitch_deg or 0.0)
    res['s'] = float(res['s'])
    res['ok'] = bool(groundlike(np.array([A, B, C])) and res['inliers'] >= cam['min_inliers'])
    return res


def apply(raw, kind, s, t=0.0, cam=CAM):
    """Metric depth (m) of the whole map."""
    q = raw if kind == 'rel' else 1 / np.maximum(raw, 1e-6)
    return 1 / np.maximum(s * q + t, 1 / cam['z_max'])


class GroundAligner:
    """Call with each frame's raw model output (and the IMU pitch in degrees, + = nose up, if there is one); returns
    metric depth (None until the first good fit unless a start (s, t) is given, e.g. START[...]).
    .last is the latest fit dict; .stale counts frames since the last good fit."""

    def __init__(self, kind, mode=None, cam=CAM, start=None):
        self.kind, self.mode, self.cam, self.st, self.last, self.stale = kind, mode, cam, start, None, 0
        self.rng = np.random.default_rng(0)

    def __call__(self, raw, pitch_deg=None):
        self.last = fit(raw, self.kind, self.mode, self.cam, self.rng, pitch_deg)
        if self.last['ok']:
            self.st, self.stale = (self.last['s'], self.last['t']), 0
        else:
            self.stale += 1
        return None if self.st is None else apply(raw, self.kind, *self.st, cam=self.cam)


if __name__ == '__main__':
    # Synthetic scene: tilted ground + a box 1 m ahead + a wall at 6 m, seen through a made-up scale (and shift).
    H, W = 252, 448
    X, Y = grid(H, W)
    rng = np.random.default_rng(1)
    for pitch, roll in ((0, 0), (4, -6), (-3, 5)):
        p, r = np.radians(pitch), np.radians(roll)
        n = np.array([np.sin(r) * np.cos(p), np.cos(r) * np.cos(p), -np.sin(p)])
        with np.errstate(divide='ignore'):
            z = CAM['h'] / np.maximum(n[0] * X + n[1] * Y + n[2], 1e-9)
        z = np.minimum(z, 6.0)                                       # wall
        z[150:230, 200:300] = np.minimum(z[150:230, 200:300], 1.0)   # box
        z = z * (1 + 0.01 * rng.standard_normal(z.shape))
        f = fit(3.7 * z, 'metric', 'scale')                          # metric model reading 3.7x too far
        d = apply(3.7 * z, 'metric', f['s'], f['t'])
        assert f['ok'] and abs(f['pitch'] - pitch) < 0.5 and abs(f['roll'] - roll) < 0.5, f
        assert np.abs(d / z - 1).max() < 0.05, np.abs(d / z - 1).max()
        f = fit(50 / z + 7, 'rel', pitch_deg=pitch)                  # relative model: unknown scale AND shift, pitch from the IMU
        d = apply(50 / z + 7, 'rel', f['s'], f['t'])
        assert f['ok'] and abs(f['roll'] - roll) < 0.5 and np.abs(d / z - 1).max() < 0.05, f
        zs = z.copy()
        zs[:60] = 1e6                                                # sky; a relative model gives it (about) zero
        f = fit(50 / zs, 'rel')                                      # auto, no IMU
        d = apply(50 / zs, 'rel', f['s'], f['t'])[60:]
        if pitch <= 0:                                               # level or nose down: exact (nose down goes through the sky)
            assert f['ok'] and (f['sky'] or pitch == 0) and np.abs(d / z[60:] - 1).max() < 0.05, f
        else:                                                        # nose up without an IMU: never reads farther than the truth
            assert f['ok'] and (d < z[60:] * 1.05).all(), f
    wall = np.full((H, W), 0.4) + 0.2 * X                            # only a slanted wall in view: no ground
    al = GroundAligner('metric', 'scale')
    assert al(wall) is None and not al.last['ok']
    assert al(3.7 * z) is not None and al.stale == 0
    assert al(wall) is not None and al.stale == 1                    # keeps the last good scale
    rng = np.random.default_rng(5)
    assert all(fit(3.7 * z, 'metric', rng=rng)['ok'] for _ in range(300))   # no random failures
    import time
    t0 = time.perf_counter()
    for _ in range(20):
        fit(3.7 * z, 'metric')
    print(f'ok  ({(time.perf_counter() - t0) / 20 * 1e3:.1f} ms per fit on this machine)')
