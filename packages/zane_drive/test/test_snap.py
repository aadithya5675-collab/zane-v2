import math

import numpy as np

from zane_drive.snap import accept, apply, icp

CFG = {'snap_min_points': 15, 'snap_max_rms': 0.05, 'snap_max_shift': 0.6, 'snap_max_deg': 10.0}


def boxes():
    out = []
    for cx, cy, w in ((1.5, 0.8, 0.4), (2.2, -1.0, 0.3), (-1.2, 1.4, 0.5)):
        e = np.linspace(-w / 2, w / 2, 12)
        out += [np.column_stack((cx + e, np.full(12, cy - w / 2))), np.column_stack((np.full(12, cx - w / 2), cy + e))]
    return np.vstack(out)


def test_recovers_drift():
    ref = boxes()
    drift = (0.17, -0.18, math.radians(4))              # like run 03:22 (25 cm, a few degrees)
    inv = apply((0, 0, -drift[2]), ref - [drift[0], drift[1]])   # live points seen through the drifted pose
    rng = np.random.default_rng(1)
    live = inv + rng.normal(0, 0.01, inv.shape)
    T, n, rms = icp(live, ref)
    assert accept(T, n, rms, CFG)
    back = apply(T, live)
    assert np.sqrt(((back - ref) ** 2).sum(axis=1)).mean() < 0.03


def test_too_few_points_is_refused():
    ref = boxes()[:8]
    T, n, rms = icp(ref + [0.1, 0.0], ref)
    assert not accept(T, n, rms, CFG)


def test_apply_pose():
    x, y, th = apply((1.0, 0.0, math.pi / 2), (1.0, 0.0, 0.2))
    assert math.isclose(x, 1.0, abs_tol=1e-9) and math.isclose(y, 1.0) and math.isclose(th, 0.2 + math.pi / 2)
