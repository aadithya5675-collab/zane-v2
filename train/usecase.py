"""usecase (2026-12-22): one depth model tuned for "avoid small obstacles and craters on the way", judged by what the rover's own
detector (cam_detect) finds, not by metres. Shared part: cameras, pictures, models, alignment, detection.

Frames: the Pi camera (yard 12-17 level; room 12-22 14 deg down) and the old rover's webcam (12-08 / 12-09: a real dug crater, rocks,
bricks on red soil; 11-06: lab blocks). Every map is brought to 448x252, where cam_detect's thresholds live."""
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'bench'), os.path.join(HERE, '..', 'packages', 'zane_drive')]
import finetune as ft  # noqa: E402  (HF cache + offline switches come first)
import cv2  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402

import ground_align as ga  # noqa: E402
from zane_drive import cam_detect as C  # noqa: E402

H, W = 252, 448
OUT = os.path.join(HERE, 'out', 'usecase')
OLD = os.path.join(os.path.expanduser('~'), 'zane_ml', 'real_data')
V2 = os.path.join(HERE, '..')
PI = dict(h=0.24, fx=982.0, cx=768.0, cy=452.0, full_w=1536, full_h=864)
WEB = dict(h=0.22, fx=712.0, cx=640.0, cy=360.0, full_w=1280, full_h=720)       # rover_params.yaml 2026-12-09 (fit on a brick)
CAMS = {'yard': dict(PI, pitch_deg=0.0), 'room': dict(PI, pitch_deg=14.0), 'web': dict(WEB, pitch_deg=8.7)}
_geo = {}


# DA3-Small: the pitch its ground plane shows on level ground, per input size and camera (bare floor and training runs, never test runs)
SEEN = {(448, 252): dict(room=-16.8, web=-16.6, yard=-3.1), (392, 224): dict(room=-16.6, web=-17.2, yard=-3.9),
        (350, 196): dict(room=-17.9, web=-19.6, yard=-3.9), (336, 182): dict(room=-19.0, web=-20.4, yard=-4.6)}


def cam_cfg(cam):
    return dict(C.CFG, **CAMS[cam])


def geometry(cam):
    if cam not in _geo:
        _geo[cam] = C.Geometry(H, W, cam_cfg(cam))
    return _geo[cam]


def align(raw, kind, cam, prior=None):
    """Raw network output (any size) -> metres at H x W, or None when the ground fit is refused. kind: 'metric' | 'rel'.
    prior: (s0, t0) of a metric network for this camera (ground_align.fit)."""
    c = CAMS[cam]
    if raw.shape != (H, W):
        raw = cv2.resize(raw, (W, H)) if kind == 'rel' else 1 / cv2.resize(1 / np.maximum(raw, 1e-6), (W, H))
    gc = dict(ga.CAM, h=c['h'], fx=c['fx'], fy=c['fx'], cx=c['cx'], cy=c['cy'], full_w=c['full_w'], full_h=c['full_h'])
    f = ga.fit(raw, kind, 'affine', gc, np.random.default_rng(0), -c['pitch_deg'], prior)
    if not f['ok'] or (prior is None and f['inliers'] < 0.55):
        return None, f
    return ga.apply(raw, kind, f['s'], f['t'], gc).astype(np.float32), f


def see(raw, kind, bgr, cam, prior=None):
    """Raw network output -> (points, kinds, status, debug, fit): alignment + detection, as the rover does it."""
    sm = bgr if bgr.shape[:2] == (H, W) else cv2.resize(bgr, (W, H))
    if kind != 'level':
        Z, f = align(raw, kind, cam, prior)
        return (*find(Z, sm, cam, f['roll'], prior is not None), f)
    c = CAMS[cam]
    if raw.shape != (H, W):
        raw = 1 / cv2.resize(1 / np.maximum(raw, 1e-6), (W, H))
    gc = dict(ga.CAM, h=c['h'], fx=c['fx'], fy=c['fx'], cx=c['cx'], cy=c['cy'], full_w=c['full_w'], full_h=c['full_h'])
    f = ga.fit_level(raw, gc, -c['pitch_deg'], prior)
    if not f['ok']:                                         # no ground in view: something stands right in front
        x = np.full(13, C.CFG['cam_x'] + 0.2)
        return np.column_stack((x, np.linspace(-0.3, 0.3, 13))), ['rock'] * 13, {'ok': True, 'rocks': 1, 'craters': 0, 'blocked': True}, {}, f
    Z = ga.apply(raw, 'metric', f['s'], f['t'], gc).astype(np.float32)
    return (*C.detect(Z, sm, geometry(cam), cam_cfg(cam), f['roll'], True), f)


def find(Z, bgr, cam, roll=0.0, trusted=False):
    """cam_detect on one aligned map (roll = the fit's). -> (points, kinds, status, debug)."""
    if Z is None:
        return np.zeros((0, 2)), [], {'ok': False, 'reason': 'ground fit rejected'}, {}
    return C.detect(Z, bgr, geometry(cam), cam_cfg(cam), roll, trusted)


# ---------------------------------------------------------------- networks
def load(name):
    """'S' un-tuned metric Small, 'B' / 'L' relative, 'DA3L' metric, or a .pt of a tuned S. -> (run(rgb01, (h, w)) -> raw, kind)."""
    from transformers import AutoModelForDepthEstimation
    if name == 'DA3S':                                      # relative depth, right up to one factor
        from depth_anything_3.api import DepthAnything3
        net = DepthAnything3.from_pretrained('depth-anything/DA3-SMALL').model.to(ft.DEV).eval()
        mean, std = (torch.tensor(v, device=ft.DEV)[None, :, None, None] for v in (ft.MEAN, ft.STD))

        def run(bgr, hw, cam='room'):                       # the true lens goes in as DA3's camera token (cam_enc: field of view only)
            c, K = CAMS[cam], torch.eye(3, device=ft.DEV)[None, None].clone()
            K[..., 0, 0], K[..., 1, 1] = c['fx'] * hw[1] / c['full_w'], c['fx'] * hw[0] / c['full_h']
            eye = torch.eye(4, device=ft.DEV)[None, None]
            rgb = cv2.resize(bgr, (hw[1], hw[0]), interpolation=cv2.INTER_AREA)[:, :, ::-1].astype(np.float32) / 255
            x = torch.from_numpy(rgb.transpose(2, 0, 1).copy())[None].to(ft.DEV)
            with torch.no_grad(), torch.autocast('cuda', torch.float16, enabled=ft.DEV == 'cuda'):
                return net(((x - mean) / std)[None], extrinsics=eye, intrinsics=K)['depth'].squeeze().float().cpu().numpy()
        return run, 'level'
    if name == 'DA3L':
        from depth_anything_3.api import DepthAnything3
        m = DepthAnything3.from_pretrained('depth-anything/DA3METRIC-LARGE').to(ft.DEV).eval()

        def run(bgr, hw):
            with torch.no_grad():
                p = m.inference([bgr[:, :, ::-1]], process_res=hw[1])
            return np.asarray(p.depth[0], np.float32)
        return run, 'metric'
    ident = {'S': ft.OUTDOOR, 'B': 'depth-anything/Depth-Anything-V2-Base-hf', 'L': 'depth-anything/Depth-Anything-V2-Large-hf'}
    if name in ('B', 'L'):                                  # these live in the user's own HF cache
        os.environ['HF_HUB_OFFLINE'] = '1'
        root = os.path.join(os.path.expanduser('~'), '.cache', 'huggingface', 'hub', 'models--' + ident[name].replace('/', '--'), 'snapshots')
        path = os.path.join(root, os.listdir(root)[0])
    else:
        path = ident.get(name, ft.OUTDOOR)
    m = AutoModelForDepthEstimation.from_pretrained(path).to(ft.DEV).eval()
    if name.endswith('.pt'):
        m.load_state_dict(torch.load(name, map_location=ft.DEV))
    mean, std = (torch.tensor(v, device=ft.DEV)[None, :, None, None] for v in (ft.MEAN, ft.STD))

    def run(bgr, hw):
        rgb = cv2.resize(bgr, (hw[1], hw[0]), interpolation=cv2.INTER_AREA)[:, :, ::-1].astype(np.float32) / 255
        x = torch.from_numpy(rgb.transpose(2, 0, 1).copy())[None].to(ft.DEV)
        with torch.no_grad(), torch.autocast('cuda', torch.float16, enabled=ft.DEV == 'cuda'):
            return m(pixel_values=(x - mean) / std).predicted_depth[0].float().cpu().numpy()
    return run, 'rel' if name in ('B', 'L') else 'metric'


# ---------------------------------------------------------------- pictures: {run: (camera, [paths])}
def runs():
    r = {}
    for d in sorted(glob.glob(os.path.join(V2, 'data', 'depth', 'run_20261217_*'))):
        if not d.endswith('101219'):                        # 140 blank frames
            r['yard/' + d[-6:]] = ('yard', sorted(glob.glob(d + '/*.jpg')))
    for d in sorted(glob.glob(os.path.join(V2, 'bags', 'run_20261222_*', 'camera'))):
        r['room/' + os.path.basename(os.path.dirname(d))[-6:]] = ('room', sorted(f for f in glob.glob(d + '/*.jpg') if '_ov' not in f))
    r['room/floor'] = ('room', sorted(glob.glob(os.path.join(HERE, 'out', 'cam_tune', 'raw2', '*.jpg'))))
    for day in ('2026-12-08', '2026-12-09'):
        for d in sorted(glob.glob(os.path.join(OLD, day, '*')) + glob.glob(os.path.join(OLD, day, 'pairs', '*'))):
            f = sorted(glob.glob(d + '/*.jpg'))
            if len(f) >= 10:
                r[f'web{day[-2:]}/' + os.path.basename(d)] = ('web', f)
    return r


# ---------------------------------------------------------------- split, fixed 2026-12-22 before any training (whole runs, never frames)
TEST = ['yard/103246', 'yard/103510', 'yard/120019',               # also held out by the earlier fine-tunes
        'web09/arena1', 'web09/arena_frames',                      # the other day; the same crater is also in 12-08 runs
        'web08/sun9', 'web08/sun10']
DEV = ['yard/102935', 'web08/sun5', 'web08/run1208d']              # to choose between training variants


def split():
    """-> {'test': runs, 'dev': runs, 'train': runs}. Everything from tonight's room is test only (the only frames with the pose
    the rover has now)."""
    r = runs()
    s = {'test': {}, 'dev': {}, 'train': {}}
    for k, v in r.items():
        s['test' if k in TEST or k.startswith('room/') else 'dev' if k in DEV else 'train'][k] = v
    return s


def lane(bgr, cam, half=0.30, x0=0.35, x1=1.5):
    """Picture with the rover's lane drawn on flat ground (for hand labels)."""
    c, img = CAMS[cam], bgr.copy()
    p, k = np.radians(c['pitch_deg']), img.shape[1] / c['full_w']

    def px(x, y):                                           # ground point (x ahead of the camera, y left) -> pixel
        z = x * np.cos(p) + c['h'] * np.sin(p)
        return int((c['cx'] - c['fx'] * y / z) * k), int((c['cy'] + c['fx'] * (c['h'] * np.cos(p) - x * np.sin(p)) / z) * k)
    xs = np.linspace(x0, x1, 12)
    for y in (-half, half):
        cv2.polylines(img, [np.array([px(x, y) for x in xs])], False, (0, 255, 255), 2)
    for x in (0.5, 1.0, 1.5):
        cv2.line(img, px(x, half), px(x, -half), (0, 255, 255), 1)
        cv2.putText(img, f'{x} m', (max(px(x, half)[0] - 52, 2), px(x, half)[1] + 4), 0, 0.5, (0, 255, 255), 1)
    return img


# ---------------------------------------------------------------- score against the hand labels
def labels():
    """[{id, part, run, cam, path, truth}], truth = 'obstacle' | 'crater' | 'clear' | None (doubtful: not scored)."""
    import json
    L = {int(k): v for k, v in json.load(open(os.path.join(OUT, 'labels.json'))).items()}
    items = json.load(open(os.path.join(OUT, 'labelset.json')))
    for it in items:
        o, c = L[it['id']]['obstacle'], L[it['id']]['crater']
        it['truth'] = 'obstacle' if o == 'yes' else 'crater' if c == 'yes' else 'clear' if (o, c) == ('no', 'no') else None
    return items


def verdict(st, pts, half=0.32, x0=0.10, x1=1.55):
    """What the rover would do about its lane: 'hazard' | 'clear' | 'stop' (frame not usable). pts in base_link."""
    if not st['ok']:
        return 'stop'
    x = pts[:, 0] - C.CFG['cam_x'] if len(pts) else np.zeros(0)
    return 'hazard' if len(pts) and np.any((np.abs(pts[:, 1]) <= half) & (x >= x0) & (x <= x1)) else 'clear'


def score(res, items, parts=('test',)):
    """res {id: verdict} -> one line: hazards noticed / missed / stopped, craters, clear lanes left alone / false alarms / stopped."""
    n = {}
    for it in items:
        if it['part'] in parts and it['truth']:
            n[it['truth'], res[it['id']]] = n.get((it['truth'], res[it['id']]), 0) + 1
    g = lambda t, v: n.get((t, v), 0)
    tot = lambda t: max(sum(v for (a, _), v in n.items() if a == t), 1)
    return '  '.join(f"{t}: seen {g(t, 'hazard')}/{tot(t)} missed {g(t, 'clear')} stop {g(t, 'stop')}" for t in ('obstacle', 'crater')) + \
        f"  clear lane: ok {g('clear', 'clear')}/{tot('clear')} false {g('clear', 'hazard')} stop {g('clear', 'stop')}"
