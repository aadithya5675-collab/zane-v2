"""cam_detect on ray-traced depth maps: flat sand, a low rock; with the model's far-floor bias + noise."""
import numpy as np

from zane_drive.cam_detect import CFG, Geometry, detect

H, W = 252, 448


def render(terrain, bias=0.15, noise=0.01, seed=0, cfg=CFG):
    """Optical-axis depth of the first terrain hit along each pixel ray; terrain(x, y) = height (m), x from the camera.
    bias: the model reads the floor up to 15 % short beyond 1 m (measured), noise: 1 % per pixel."""
    g = Geometry(H, W, cfg)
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
    json.dump({'rock_h': 0.06, 'map_x': [0.35, 1.5]}, open(p, 'w'))
    c, over = load_cfg(p)
    assert c['rock_h'] == 0.06 and c['map_x'] == (0.35, 1.5) and len(over) == 2
    json.dump({'rock_hh': 0.06}, open(p, 'w'))
    try:
        load_cfg(p)
        assert False, 'typo accepted'
    except ValueError:
        pass


def test_a_heap_over_half_the_view_does_not_sink_the_sand_beside_it():
    from zane_drive.hazard_map import craters
    heap = lambda edge: lambda x, y: np.where(y > edge, np.clip((x - 0.7) * 0.7, 0.0, 0.5), 0.0)            # edge: its right side
    for scene, rocks in ((heap(-0.3), 1), (heap(-0.1), 1), (heap(0.1), 1), (lambda x, y: np.where(x < 0.9, 0.0, np.where(y > -0.1, 0.035, -0.012)), 0)):
        Z, g = render(scene, bias=0.0)
        _, _, st, dbg = detect(Z, sand(), g, trusted=True)
        pits = craters(dbg['Hl'], g, CFG, dbg['inside'])[0]
        assert st['rocks'] >= rocks and not pits, (rocks, st, [(q.min(0), q.max(0), h) for _, q, h in pits])


def test_rows_the_network_never_saw_are_no_hole():
    from zane_drive.hazard_map import craters
    dip = dict(CFG, pitch_deg=6.0)                                       # nose down: the upper 60 % of the picture end 1.4 m ahead
    Z, g = render(lambda x, y: 0.0 * x, bias=0.0, cfg=dip)
    Z[:152] = 1000.0
    pits = []
    for first in (0, 153):
        _, _, st, dbg = detect(Z, sand(), g, dip, 1.0, True, first)
        pits.append(len(craters(dbg['Hl'], g, dip, dbg['inside'])[0]))
    assert pits[0] and not pits[1] and st['ok'] and st['rocks'] == 0, (pits, st)


def test_the_slope_of_a_heap_right_in_front_is_not_the_ground():
    import collections
    import os
    import sys
    from types import SimpleNamespace as NS
    from zane_drive.camera_hazards import CameraHazards
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', '..', '..', 'bench'))
    import ground_align
    level = dict(CFG, pitch_deg=1.0)
    heap = lambda x, y: np.where(np.abs(y) < 0.55, np.clip((x - 0.35) * 0.6, 0.0, 0.5), 0.0)
    flat = 0.7 * render(lambda x, y: 0.0 * x, 0.0, cfg=level)[0]         # the network's own metres are shorter
    front = 0.7 * render(heap, 0.0, cfg=level)[0]
    node = NS(ga=ground_align, ga_cam=dict(ground_align.CAM, h=CFG['h']), cfg=level, seen0=-10.0, tol=(24.0, 23.0), rng=np.random.default_rng(0),
              tilts=collections.deque(maxlen=40))
    wide = ground_align.fit_level(front, node.ga_cam, -1.0, -10.0, (24.0, 23.0), np.random.default_rng(0))
    assert wide['ok'] and wide['seen'] < -15.0                           # alone it takes the slope for the ground
    for _ in range(12):
        assert abs(CameraHazards._ground(node, flat)['seen'] + 1.0) < 1.0
    node.tilts.extend([(-1.0, 0.7)] * 40)
    for _ in range(30):                                                  # for 12 s
        f = CameraHazards._ground(node, front)
        assert not f['ok'] or abs(f['seen'] + 1.0) <= 3.5, f
    assert abs(np.median(node.tilts, axis=0)[0] + 1.0) < 0.5             # and it learned nothing there
    bent = 0.7 * render(lambda x, y: 0.0 * x, 0.0, cfg=dict(CFG, pitch_deg=20.0))[0]
    for before, now, tilt, many in ((-1.0, bent, -20.0, 25), (-25.0, flat, -1.0, 45)):          # the mount was knocked; carried into the arena, scale 0.4
        node.tilts.extend([(before, 0.7 if now is bent else 0.4)] * 40)
        for _ in range(many):
            f = CameraHazards._ground(node, now)
        assert abs(f['seen'] - tilt) < 1.0, (before, f)


def test_light_measured_on_the_ground():
    import json
    import os
    import tempfile
    from zane_drive import camera_hazards as ch
    d = tempfile.mkdtemp()
    agc = dict(channels=[dict(exposure_modes=dict(short=dict(shutter=[100, 60000], gain=[1, 8])), metering_modes=dict(matrix=dict(weights=[1] * 225)))])
    stock, ch.STOCK_TUNING = ch.STOCK_TUNING, os.path.join(d, 'stock.json')
    json.dump(dict(algorithms=[{'rpi.agc': agc}]), open(ch.STOCK_TUNING, 'w'))
    try:
        for ground in (False, True):
            a = json.load(open(ch.cap20_tuning(os.path.join(d, 't.json'), ground)))['algorithms'][0]['rpi.agc']['channels'][0]
            w = np.reshape(a['metering_modes']['matrix']['weights'], (15, 15))
            assert a['exposure_modes']['short']['shutter'] == [100, 20000]
            assert (w[8:] == 1).all() and (w[:8] == (0 if ground else 1)).all()
    finally:
        ch.STOCK_TUNING = stock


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
            assert st['ok'] and st['rocks'] == n, (tilt, n, st)


def test_front_kind_is_acted_on_at_once():
    from zane_drive.cam_detect import remember
    mem = {}
    remember(mem, {}, [(1.0, 0.0), (1.0, 0.1)], ['front', 'front'], [0.56, 0.56], 5.0)
    assert len(mem) == 2 and all(k[2] == 'front' and v[1] for k, v in mem.items())


def test_a_stone_does_not_make_the_flat_sand_beside_it_a_hollow():
    from zane_drive.cam_detect import _side_ground
    Hm = np.zeros((40, W), np.float32)
    Hm[:, 100:330] = 0.2                                   # it fills most of the strips to the side
    ref = _side_ground(Hm, np.ones(Hm.shape, bool), CFG)
    assert np.abs(ref[:, 340:]).max() < 0.011 and np.abs(ref[:, :90]).max() < 0.011          # was 3 cm: that much deeper it looked
    Hm[:] = -0.02                                          # the whole ground lower than the plane says: that is taken out
    assert np.allclose(_side_ground(Hm, np.ones(Hm.shape, bool), CFG), -0.02)
