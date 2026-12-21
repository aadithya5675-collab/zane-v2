"""cam_detect on ray-traced depth maps: flat sand, a low rock, a crater; with the model's far-floor bias + noise."""
import numpy as np

from zane_drive.cam_detect import CFG, Geometry, detect

H, W = 252, 448


def render(terrain, bias=0.15, noise=0.01, seed=0):
    """Optical-axis depth of the first terrain hit along each pixel ray; terrain(x, y) = height (m), x from the camera.
    bias: the model reads the floor up to 15 % short beyond 1 m (measured), noise: 1 % per pixel."""
    g = Geometry(H, W)
    Z = np.full((H, W), 6.0, np.float32)
    hit = np.zeros((H, W), bool)
    for z in np.arange(0.2, 6.0, 0.005):
        x, y, hgt = z * g.forward, -z * g.a, CFG['h'] - z * g.down
        new = ~hit & (hgt <= terrain(x, y))
        Z[new] = z
        hit |= new
    Z *= 1.0 - bias * np.clip(g.Xg - 1.0, 0, 1)
    Z *= 1.0 + noise * np.random.default_rng(seed).standard_normal(Z.shape).astype(np.float32)
    return Z, g


def sand(seed=0):
    """Gray picture with mild texture (no dark patches)."""
    return (150 + 10 * np.random.default_rng(seed).random((H, W, 3))).astype(np.uint8)


def test_flat_sand_is_clear():
    Z, g = render(lambda x, y: np.zeros_like(x))
    pts, kinds, st, _ = detect(Z, sand(), g)
    assert st['ok'], st
    assert len(pts) == 0, (st, kinds[:3])


def test_low_rock_found_at_its_foot():
    # 10 cm tall, 15 cm wide, 12 cm deep, its near face 1.00 m ahead of the camera
    rock = lambda x, y: np.where((x >= 1.0) & (x <= 1.12) & (np.abs(y) <= 0.075), 0.10, 0.0)
    Z, g = render(rock)
    pts, kinds, st, _ = detect(Z, sand(), g)
    assert st['ok'] and st['rocks'] == 1, st
    xs = pts[:, 0] - CFG['cam_x']
    assert 0.85 <= xs.min() <= 1.05, xs.min()           # never farther than the real face
    assert np.abs(pts[:, 1]).max() <= 0.15


def test_crater_patch_starts_before_the_near_rim():
    # 45 cm wide, 15 cm deep, near rim 0.90 m ahead of the camera; dark inside (shadow)
    pit = lambda x, y: np.where((x >= 0.9) & (x <= 1.35) & (np.abs(y) <= 0.225), -0.15, 0.0)
    Z, g = render(pit)
    img = sand()
    inside = (g.Xg >= 0.9) & (g.Xg <= 1.35) & (np.abs(-g.a * g.Xg / g.forward) <= 0.2)
    img[inside] = 70
    pts, kinds, st, _ = detect(Z, img, g)
    assert st['ok'] and st['craters'] >= 1, st
    xs = pts[np.array(kinds) == 'crater', 0] - CFG['cam_x']
    assert xs.min() <= 0.9, xs.min()                     # patch starts at or before the true near rim
    assert xs.max() >= 1.2


def test_bad_scale_frame_rejected():
    Z, g = render(lambda x, y: np.zeros_like(x))
    pts, kinds, st, _ = detect(Z * 0.5, sand(), g)        # a rejected-fit frame: everything at half distance
    assert not st['ok']
