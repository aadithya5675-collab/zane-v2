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


def test_wide_things_are_obstacles_not_ground():
    # live 2026-12-22: furniture over most of the view made frames invalid (= the rover freezes)
    rock_and_wall = lambda x, y: np.where(x >= 1.4, 1.0, np.where((x >= 0.8) & (x <= 0.92) & (np.abs(y) <= 0.075), 0.10, 0.0))
    ledge = lambda x, y: np.where((x >= 0.8) & (x <= 1.1), 0.12, 0.0)               # full width, 12 cm: under the lidar
    cabinet = lambda x, y: np.where((x >= 0.5) & (y <= 0.05), 1.0, 0.0)             # right half, close
    for scene, at in ((rock_and_wall, 0.8), (ledge, 0.8), (cabinet, 0.5)):
        for bias in (0.0, 0.15):
            Z, g = render(scene, bias=bias)
            pts, kinds, st, _ = detect(Z, sand(), g)
            assert st['ok'] and st['rocks'] >= 1, (at, bias, st)
            assert at - 0.2 <= pts[:, 0].min() - CFG['cam_x'] <= at + 0.05, (at, bias, pts[:, 0].min() - CFG['cam_x'])


def test_tuning_file(tmp_path=None):
    import json
    import os
    import tempfile
    from zane_drive.cam_detect import load_cfg
    p = os.path.join(tempfile.mkdtemp(), 't.json')
    assert load_cfg(p) == (dict(CFG), {})
    json.dump({'rock_h': 0.06, 'crater_x': [0.35, 1.5]}, open(p, 'w'))
    c, over = load_cfg(p)
    assert c['rock_h'] == 0.06 and c['crater_x'] == (0.35, 1.5) and len(over) == 2
    json.dump({'rock_hh': 0.06}, open(p, 'w'))
    try:
        load_cfg(p)
        assert False, 'typo accepted'
    except ValueError:
        pass


def test_hazard_needs_two_frames_unless_near():
    from zane_drive.cam_detect import remember
    none = {'rock': set(), 'crater': set()}
    mem = {}
    seen = remember(mem, none, [(3.0, 0.0)], ['rock'], [1.3], 1.0)
    assert not any(v[1] for v in mem.values())                       # one sighting: remembered, not acted on
    remember(mem, seen, [(3.08, 0.05)], ['rock'], [1.1], 1.7)
    assert any(v[1] for v in mem.values())                           # again within 10 cm: counts
    mem = {}
    remember(mem, seen, [(3.6, 0.0)], ['rock'], [1.3], 1.7)
    remember(mem, seen, [(3.0, 0.0)], ['crater'], [1.3], 1.7)
    assert not any(v[1] for v in mem.values())                       # elsewhere, or another kind: does not
    remember(mem, none, [(2.5, 0.0)], ['rock'], [0.6], 2.0)
    assert any(v[1] for v in mem.values())                           # right in front: at once


def test_false_rock_is_forgotten_real_one_stays():
    from zane_drive.cam_detect import forget_flat
    rock = lambda x, y: np.where((x >= 1.0) & (x <= 1.12) & (np.abs(y) <= 0.075), 0.10, 0.0)
    Z, g = render(rock)
    Hl = detect(Z, sand(), g)[3]['Hl']
    pose = (2.0, 3.0, np.pi / 2)                             # base_link in odom: facing +y, so ahead = +y, left = -x
    cell = lambda ahead, left: (int(round((2.0 - left) / 0.05)), int(round((3.0 + ahead) / 0.05)), 'rock')
    real, false, hidden = cell(1.25, 0.0), cell(1.0, 0.3), cell(-0.5, 0.0)
    crater = cell(1.0, -0.3)[:2] + ('crater',)
    mem = {k: (1.0, True, 0) for k in (real, false, hidden, crater)}
    forget_flat(mem, Hl, g, pose, 2.0)
    assert false in mem                                      # one look is not enough
    forget_flat(mem, Hl, g, pose, 3.0)
    assert false not in mem and {real, hidden, crater} <= set(mem)
    mem = {false: (1.0, True, 0)}                            # a corner that level() filled in is not seen ground
    for t in (2.0, 3.0, 4.0):
        forget_flat(mem, Hl, g, pose, t, inside=np.zeros(Hl.shape, bool))
    assert false in mem


def test_tilted_camera_sees_level_ground_and_the_rock():
    import cv2
    rock = lambda x, y: np.where((x >= 1.0) & (x <= 1.12) & (np.abs(y) <= 0.075), 0.10, 0.0)
    for tilt in (4.0, -4.0):
        for scene, n in ((lambda x, y: np.zeros_like(x), 0), (rock, 1)):
            Z, g = render(scene, noise=0.0)
            c = (CFG['cx'] * W / CFG['full_w'], CFG['cy'] * H / CFG['full_h'])
            M = cv2.getRotationMatrix2D(c, tilt, 1.0)            # the camera leans: the picture turns the other way
            Z = 1.0 / np.maximum(cv2.warpAffine(1.0 / Z, M, (W, H), borderMode=cv2.BORDER_REPLICATE), 1e-3)
            _, _, st, _ = detect(Z.astype(np.float32), sand(), g, roll_deg=tilt)
            assert st['ok'] and st['rocks'] == n and st['craters'] == 0, (tilt, n, st)


def test_front_kind_is_acted_on_at_once():
    from zane_drive.cam_detect import remember
    mem = {}
    remember(mem, {}, [(1.0, 0.0), (1.0, 0.1)], ['front', 'front'], [0.56, 0.56], 5.0)
    assert len(mem) == 2 and all(k[2] == 'front' and v[1] for k, v in mem.items())
