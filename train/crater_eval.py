"""What does the rover's own camera chain (ground_align, cam_detect for rocks, hazard_map for craters: all read off the depth) find with a network?
  python train/crater_eval.py none train/out/craters/depth.pt truth [--parts made,dev,arena] [--tune '{"pit_deep": 0.05}'] [--sheet out.jpg]
     'none' = the untuned network, 'truth' = the exact depth: what the rules themselves miss
  made   (not for a fine network, export_da3.SIZES: bench/cam_approach.py) 800 rendered scenes with known craters and rocks (data/craters/val: crater shapes, sand and background never trained on; train = those it was trained on): how many
         are found from which distance, how exactly they are placed, how often plain sand is taken for a crater
  dev    hand-labelled frames of the runs kept for choosing        test   those of the test runs (LOCKED: for the final number)
  arena  photos of the four arena runs with the most in them, only looked at, never trained on: there was no crater in the arena"""
import argparse
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'bench'), os.path.join(HERE, '..', 'packages', 'zane_drive')]
import da3_batch as D  # noqa: E402  (offline switches first)
import cv2  # noqa: E402
import ground_align as ga  # noqa: E402
import numpy as np  # noqa: E402
from zane_drive import cam_detect as C  # noqa: E402
from zane_drive import hazard_map as HM  # noqa: E402

DATA = os.path.join(HERE, '..', 'data', 'craters')
SEEN = -5.0                                          # deg, camera_hazards.DA3_SEEN of the untuned network (tuned: --seen, else 0)
OWN = False                                          # tuned: tilt read from every picture (camera_hazards own_tilt)
VW, VH = 448, 252
_geo = {}


def detect(raw, bgr, pose, over):
    """As camera_hazards does it. pose: h, pitch (nose down). bgr: any size. -> (points ahead of the CAMERA, kinds, status, debug, fit, Z);
    status['placed'] = the craters as they go onto the map."""
    h, pitch = float(pose[0]), float(pose[1])
    raw = 1 / cv2.resize(1 / np.maximum(raw, 1e-6), (VW, VH))
    cam = dict(ga.CAM, h=h)
    f = ga.fit_level(raw, cam, -pitch, -pitch + SEEN)
    if not f['ok']:
        return np.zeros((0, 2)), np.array([]), {'ok': False, 'reason': 'no ground', 'placed': []}, {}, f, None
    if OWN:
        pitch = SEEN - f['seen']
        f['s'], f['t'] = ga.lay(f['plane'], h, -pitch)
    k = round(h, 3), round(pitch, 2)
    if k not in _geo:
        cfg = dict(C.CFG, h=h, pitch_deg=pitch, **over)
        _geo[k] = cfg, C.Geometry(VH, VW, cfg)
    cfg, g = _geo[k]
    Z = ga.apply(raw, 'metric', f['s'], f['t'], cam).astype(np.float32)
    small = cv2.resize(bgr, (VW, VH), interpolation=cv2.INTER_AREA if bgr.shape[1] > VW else cv2.INTER_LINEAR)
    pts, kinds, st, dbg = C.detect(Z, small, g, cfg, f['roll'], True)
    pts, kinds, st['placed'] = pts - [cfg['cam_x'], 0.0] if len(pts) else pts, np.array(kinds), []
    if dbg:
        st['placed'], _, dbg['pits'] = HM.craters(dbg['Hl'], g, cfg, dbg['inside'])
        st['craters'] = len(st['placed'])
        for _, q, _ in st['placed']:
            pts, kinds = np.vstack((pts, q)), np.concatenate((kinds, ['crater'] * len(q)))
    return pts, kinds, st, dbg, f, Z


class Tally:
    """Craters found, by distance, and where they were put against where they are."""
    def __init__(self):
        self.hit, self.place = [], []

    def add(self, craters, pose, mask, z, found):
        """craters: [(x, y, width, depth, ..)] true, ahead of the camera; pose: h, pitch, roll, fx, cx, cy; mask, z: true picture."""
        pits = [q for _, q, _ in found]
        _, pitch, roll, fx, cx, cy = map(float, pose)
        X, Y = ga.grid(D.H, D.W, dict(ga.CAM, fx=fx, fy=fx, cx=cx, cy=cy))
        r, p, z = np.radians(roll), np.radians(pitch), z.astype(np.float32)
        low = np.cos(r) * Y - np.sin(r) * X
        gx, gy = z * (np.cos(p) - low * np.sin(p)), -z * (np.cos(r) * X + np.sin(r) * Y)
        for x, y, w, d, *_ in craters:
            near = x - w / 2
            see = np.count_nonzero((mask == 1) & (np.hypot(gx - x, gy - y) < w * .6))
            if not (.42 < near < 1.45 and abs(y) < .55 * x and w >= .22 and d >= .05 and see > 60 / max(near, .6) ** 2):
                continue
            best = min(pits, key=lambda q: np.hypot(*(q.mean(0) - (x, y))), default=None)
            ok = best is not None and np.hypot(*(best.mean(0) - (x, y))) < w / 2 + .15
            self.hit.append((ok, near, d))
            if ok and x + w / 2 < 1.55 and abs(y) + w / 2 < .7 * near:      # wholly in view: is it where it should be?
                a, b = best[:, 1].min(), best[:, 1].max()
                self.place.append((best[:, 0].min() - near, (a + b) / 2 - y, (b - a) - w, near))

    def __str__(self):
        q = lambda a, b: f'{100 * np.mean([h[0] for h in self.hit if a <= h[1] < b] or [np.nan]):.0f} % of {sum(a <= h[1] < b for h in self.hit)}'
        P = np.array(self.place).reshape(-1, 4)
        e = lambda c, s: f'{100 * np.median(P[s, c]):+.0f} (+-{100 * np.median(np.abs(P[s, c] - np.median(P[s, c]))) * 1.48:.0f})' if s.any() else '-'
        return (f'craters by distance of the near rim .4-.8 m {q(0, .8)}, .8-1.1 {q(.8, 1.1)}, 1.1-1.45 {q(1.1, 2)}' + ''.join(
            f'\n       placed, cm, {name} ({int(s.sum())}): near rim {e(0, s)}, sideways {e(1, s)}, width {e(2, s)}' for s, name in ((P[:, 3] < .8, 'nearer than .8 m'), (P[:, 3] >= .8, 'farther'))))


def made(model, over, n=800, sheet=None, part='val'):
    R = {k: np.load(os.path.join(DATA, part, k + '.npy'), mmap_mode='r') for k in ('rgb', 'depth', 'mask', 'pose')}
    meta = json.load(open(os.path.join(DATA, part, 'meta.json')))
    idx = np.arange(0, len(meta), max(1, len(meta) // n))[:n]
    raw = np.where(R['depth'][idx] > 0, R['depth'][idx], 20).astype(np.float32) if model == 'truth' else D.infer(model, [R['rgb'][i] for i in idx])
    T, err, share, rock, false, bad, tilt, cells = Tally(), [], [], [], {}, 0, [], []
    for k, i in enumerate(idx):
        m, mask, zt = meta[i], R['mask'][i], R['depth'][i].astype(np.float32)
        pts, kinds, st, dbg, f, Z = detect(raw[k], R['rgb'][i][:, :, ::-1], R['pose'][i], over)
        bad += not st['ok']
        if not f['ok']:
            continue
        tilt.append(f['seen'] - SEEN + m['pitch'])
        # height of crater pixels under the ground: right camera pose, the network's own ground fit
        z = cv2.resize(Z, (D.W, D.H))
        X, Y = ga.grid(D.H, D.W, dict(ga.CAM, fx=m['fx'], fy=m['fx'], cx=m['cx'], cy=m['cy']))
        r, p = np.radians(m['roll']), np.radians(m['pitch'])
        low = np.cos(r) * Y - np.sin(r) * X
        fall, ahead = np.sin(p) + low * np.cos(p), zt * (np.cos(p) - low * np.sin(p))
        for a, b in ((mask == 1, share), (mask == 0, err)):
            q = a & (zt > 0) & (ahead > .45) & (ahead < 1.5)
            if q.sum() > 40:
                true, got = m['h'] - zt[q] * fall[q], m['h'] - z[q] * fall[q]
                b.append(np.median(got) / min(np.median(true), -.02) if b is share else np.median(np.abs(got - true)))
        T.add(m['craters'], [m[q] for q in ('h', 'pitch', 'roll', 'fx', 'cx', 'cy')], mask, zt, st['placed'])
        for x, y, r, h in m['rocks']:
            if .45 < x - r < 1.4 and abs(y) < .55 * x and h >= .06 and np.count_nonzero(mask == 2) > 60:
                rock.append(bool(len(pts) and np.any((kinds == 'rock') & (np.hypot(pts[:, 0] - x, pts[:, 1] - y) < r + .2))))
        lane = lambda kind: bool(len(pts) and np.any((kinds == kind) & (np.abs(pts[:, 1]) < .32) & (pts[:, 0] < 1.5)))
        if not any(x - w < 2.2 for x, _, w, *_ in m['craters']):
            for name, there, kind in (('crater on bare sand', not np.any(mask == 2), 'crater'), ('crater beside rocks', np.any(mask == 2), 'crater'),
                                      ('rock on bare sand', not m['rocks'] and not np.any(mask == 3), 'rock')):
                if there:
                    a = false.setdefault(name, [0, 0])
                    a[0], a[1] = a[0] + lane(kind), a[1] + 1
        if sheet and k % 20 == 0 and dbg:
            ov = C.overlay(R['rgb'][i], dbg, st)
            cv2.drawContours(ov, cv2.findContours(cv2.resize((mask == 1).astype(np.uint8), (VW, VH)), 0, 2)[0], -1, (0, 255, 0), 1)
            cells.append(np.hstack((ov, cv2.applyColorMap(np.clip((dbg['Hl'] + .1) * 1275, 0, 255).astype(np.uint8), cv2.COLORMAP_JET))))
    print(f'  {"made" if part == "val" else part}: {T}\n        depth of craters: {100 * np.median(share):.0f} % of the true one (over half of it in {100 * np.mean(np.array(share) > .5):.0f} %)  |  ground error {100 * np.median(err):.1f} cm  |  '
          f'low obstacles found {100 * np.mean(rock):.0f} % of {len(rock)}  |  false in the lane: ' + ', '.join(f'{k} {a}/{b}' for k, (a, b) in false.items())
          + f'  |  unusable {bad}/{len(idx)}  |  ground tilt reads {np.median(tilt):+.1f} deg ({np.percentile(tilt, 10):+.1f}..{np.percentile(tilt, 90):+.1f})', flush=True)
    save(sheet, cells, 2)


def save(sheet, cells, n=4):
    if sheet and cells:
        cells = cells[:40] + [cells[0] * 0] * (-len(cells[:40]) % n)
        cv2.imwrite(sheet, np.vstack([np.hstack(cells[i:i + n]) for i in range(0, len(cells), n)]), [1, 85])


def as_pi(bgr, cam):
    """Old webcam pictures (fx 712 of 1280) cut to the view of the Pi camera, whose lens is built into the network."""
    return bgr[32:659, 83:1197] if cam == 'web' else bgr


def labelled(model, over, part, sheet=None):
    import usecase as U
    items = [it for it in U.labels() if it['part'] == part and it['truth']]
    res, named, cells = {}, [], []
    for it in items:
        it['bgr'] = C.brighten(as_pi(cv2.imread(it['path']), it['cam']))
    raws = D.infer(model, [cv2.cvtColor(it['bgr'], cv2.COLOR_BGR2RGB) for it in items])
    for it, raw in zip(items, raws):
        c = U.CAMS[it['cam']]
        pts, kinds, st, dbg, f, Z = detect(raw, it['bgr'], (c['h'], c['pitch_deg']), over)
        if st.get('reason') == 'no ground':                  # the node reports something right in front
            res[it['id']] = 'hazard'
            named.append((it['truth'], False))
            continue
        p = pts + [C.CFG['cam_x'], 0.0] if len(pts) else pts
        res[it['id']] = U.verdict(st, p)
        named.append((it['truth'], U.verdict(st, p[kinds == 'crater'] if len(p) else p) == 'hazard'))
        if sheet and (it['truth'] == 'crater' or (res[it['id']] == 'hazard') != (it['truth'] != 'clear')):
            ov = C.overlay(it['bgr'], dbg, st)
            cv2.putText(ov, f"{it['truth']} -> {res[it['id']]}  {it['run']}", (4, 245), 0, .5, (255, 255, 255), 1)
            cells.append(np.hstack((ov, cv2.applyColorMap(np.clip((dbg['Hl'] + .1) * 1275, 0, 255).astype(np.uint8), cv2.COLORMAP_JET) if dbg else ov * 0)))
    print(f'  {part}:', U.score(res, items, (part,)), ' | called a crater:', ', '.join(f'{t} {sum(n for q, n in named if q == t)}/{sum(q == t for q, _ in named)}' for t in ('crater', 'obstacle', 'clear')), flush=True)
    save(sheet, cells, 2)


def arena(model, over, sheet=None):
    files = sum((sorted(glob.glob(os.path.join(HERE, '..', 'bags', 'frames_20261222', 'run_20261222_' + r, '*.jpg'))) for r in ('174124', '174203', '174244', '174313')), [])
    pics = [C.brighten(b) for b in map(cv2.imread, files) if b is not None]
    n, tilt, cells = dict(rock=0, crater=0, bad=0), [], []
    for k, (b, raw) in enumerate(zip(pics, D.infer(model, [cv2.cvtColor(b, cv2.COLOR_BGR2RGB) for b in pics]))):
        pts, kinds, st, dbg, f, _ = detect(raw, b, (.24, -.2), over)
        n['bad'] += not st['ok']
        for kind in ('rock', 'crater'):
            n[kind] += bool(len(pts) and np.any((kinds == kind) & (np.abs(pts[:, 1]) < .32) & (pts[:, 0] < 1.5)))
        if f['ok']:
            tilt.append(f['seen'] - SEEN - .2)
        if sheet and k % 8 == 0:
            cells.append(C.overlay(cv2.resize(b, (VW, VH)), dbg, st))
    print(f"  arena photos ({len(pics)}, no crater in them), in the lane: crater {n['crater']}, rock {n['rock']}, unusable {n['bad']}  |  ground tilt reads {np.median(tilt):+.1f} deg "
          f"({np.percentile(tilt, 10):+.1f}..{np.percentile(tilt, 90):+.1f})", flush=True)
    save(sheet, cells)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('ckpt', nargs='+')
    ap.add_argument('--parts', default='made,dev,arena')
    ap.add_argument('--tune', default='{}')
    ap.add_argument('--n', type=int, default=800)
    ap.add_argument('--seen', type=float, default=0., help="deg the tuned network's ground reads steeper than it is")
    ap.add_argument('--sheet')
    ap.add_argument('--device', default='cuda')
    a = ap.parse_args()
    over = {k: tuple(v) if isinstance(v, list) else v for k, v in json.loads(a.tune).items()}
    for ck in a.ckpt:
        model = ck if ck == 'truth' else D.load(ck, a.device, half=True)
        SEEN, OWN = (-5.0, False) if ck == 'none' else (a.seen, ck != 'truth')
        print(os.path.basename(ck), over or '', flush=True)
        for part in a.parts.split(','):
            _geo.clear()
            sheet = a.sheet and a.sheet.replace('.jpg', f'_{part}.jpg')
            if part in ('made', 'train'):
                made(model, over, a.n, sheet, 'val' if part == 'made' else part)
            elif model == 'truth':
                continue
            elif part == 'arena':
                arena(model, over, sheet)
            else:
                labelled(model, over, part, sheet)
        del model
