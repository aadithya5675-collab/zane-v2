"""Is a crater (or a low rock) on the map before the rover gets there, and where? Rendered drives straight at one of a shape and on sand the network
never saw (train/sand_scenes.py, split val), through the rover's own camera program (stand-ins of cam_map_replay.py) with the Pi's 2.4 pictures/s and
0.6 s delay, rocking as measured on sand.
The sand keeps its place, so the hint from an earlier picture can be tested too (the program itself picks that one). A fine network (export_da3.SIZES) gets
the same drives rendered as fine.
  train/.venv/Scripts/python bench/cam_approach.py train/out/depth_opt/x_mm.onnx train/out/craters/x.pt [drives=80] [what=crater|deep|rock|boulder|mound|none] [tilt=1.0]
      [seed=1] [v=0.42] [pit_deep=0.035 ...]           settings of cam_detect.CFG; the drives are kept in train/out/approach.
      [net=onnx]: the exported network itself answers (slow, no graphics card); [first=20]: only the first drives; [hint=none]: the hint is left out;
      [hz=1.9]: pictures/s, 2.4 if not given (working out the hint takes the Pi about 0.12 s more; its answer comes later by as much)
      [light=dusk]: only the light of the arena runs (ground at 5-17 of 255); [light=sunny,overcast]: only daylight"""
import sys

import cv2
import numpy as np

import cam_map_replay as R
from types import SimpleNamespace as NS

sys.path.insert(0, str(R.ROOT / 'train'))
STEP, FRONT, CAM = 0.0875, 0.31, 0.23          # STEP m between the rendered pictures: at 0.21 m/s it gets every one, at 0.42 every second
OUT = R.ROOT / 'train' / 'out' / 'approach'
HOLES = 'crater', 'deep'
SIZES = {'rock': ((.10, .30), (.06, .18), 2), 'boulder': ((.30, .40), (.15, .40), 2), 'mound': ((.8, 1.4), (.4, .6), 6)}          # width, height, material


def scene(S, what):
    """One crater 20-50 cm wide or one rock 6-18 cm high, 2.2-2.6 m ahead and up to 25 cm beside the middle; heights, material, (x, y, width, height).
    boulder, deep: as the rulebook has them, 30-40 cm wide and 15-40 cm high, craters 35-50 cm wide and 20-40 cm deep;
    mound: a heap of sand 0.8-1.4 m wide, 40-60 cm high."""
    import torch
    G, m = S._ground(), dict(craters=[])
    Z, M = G.clone(), torch.zeros_like(G)
    x, y, w, h = S.u(2.2, 2.6), S.u(-.25, .25), S.u(.20, .50), 0.
    if what in HOLES:
        w = w if what == 'crater' else S.u(.35, .50)
        S._carve(G, Z, M, m, x, y, w, S.u(.20, .40) if what == 'deep' else None)
        h = -m['craters'][0][3]
    if what in SIZES:
        (w0, w1), (h0, h1), code = SIZES[what]
        w, h = S.u(w0, w1), S.u(h0, h1)
        q, a, b = S._window(x, y, .8 * w)
        a, b = S._rotate(a, b, S.u(0, 3.14))
        d = ((a / (w / 2)) ** 2 + (b / (w / 2 * S.u(.6, 1))) ** 2).sqrt() * (1 + .11 * torch.sin(5 * torch.atan2(b, a)))
        top = G[q] + h * (1 - d ** S.u(1.4, 3)).clamp_min(0) ** S.u(.32, .85)
        take = (d < 1) & (top > Z[q])
        Z[q] = torch.where(take, top, Z[q])
        M[q].masked_fill_(take, code)
    return G, Z, M, (x, y, w, h)


def pictures(what, tilt, seed, N, light='', fine=False):
    """[pictures, every STEP m], [what stands there] of N drives; the light, colours and exposure stay the same all the way. fine: 504 x 280, only the rows
    that the fine network gets."""
    import torch
    from export_da3 import SIZES
    from sand_scenes import SandScenes
    f = OUT / f'{"fine" if fine else "fixed"}_{what}_{tilt:g}_{seed}_{N}{"_" + light if light else ""}.npz'
    if not f.exists():
        W, H, top = SIZES[288] if fine else SIZES[312]
        S, rgb, truth = SandScenes('', H=H, W=W, top=top, split='val', seed=seed), [], []
        if light:
            S.MODES, S.DUSK = {k: p / sum(S.MODES[q] for q in light.split(',')) for k, p in S.MODES.items() if k in light.split(',')}, (5, 17)
        with torch.no_grad():
            for _ in range(N):
                G, Z, M, t = scene(S, what)
                look, roll = int(S.i(1 << 30)), S.u(-5, 1)          # as it hung in the arena
                for x in np.arange(0, t[0] - .1, STEP):
                    cam = dict(h=0.24 + float(G[480, int(round(x / S.S))]), pitch=tilt + S.rng.normal(0, 1.2), roll=roll + S.rng.normal(0, .8), fx=982., cx=768., cy=452., x0=x)
                    _, surface = S._surface(G, Z, M, cam)
                    kept, S.rng = S.rng, np.random.default_rng(look)
                    S.u, S.i = S.rng.uniform, S.rng.integers
                    S.gen.manual_seed(look)
                    S.grain = int(kept.integers(1 << 30))
                    rgb.append(S._render(Z, surface)[0].cpu().numpy())
                    S.rng, S.u, S.i, S.grain = kept, kept.uniform, kept.integers, None
                truth.append((*t, len(np.arange(0, t[0] - .1, STEP))))
        OUT.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(f, rgb=np.stack(rgb), truth=np.array(truth))
    d = np.load(f)
    return d['rgb'], d['truth']


def main():
    import da3_batch as D
    import torch
    a = dict(v.split('=') for v in sys.argv[3:])
    N, what, tilt, seed, v = int(a.pop('drives', 80)), a.pop('what', 'crater'), float(a.pop('tilt', 1.0)), int(a.pop('seed', 1)), float(a.pop('v', .42))
    light, onnx, first_n, hint = a.pop('light', ''), a.pop('net', '') == 'onnx', int(a.pop('first', N)), a.pop('hint', '')
    dt = 1 / float(a.pop('hz', 2.4))
    late = 0.6 + dt - 1 / 2.4
    fine = torch.load(sys.argv[2], map_location='cpu', weights_only=True)['pos'].shape[1] == 288 if sys.argv[2].lower() != 'none' else False
    rgb, truth = pictures(what, tilt, seed, N, light, fine)
    if a.pop('only', ''):
        return
    net = None if onnx else D.load(sys.argv[2], half=True)

    def answer(_, feed):
        with torch.no_grad(), torch.autocast('cuda', torch.bfloat16):
            return [net(*(torch.from_numpy(x).cuda() for x in feed.values())).cpu().numpy()]
    ch, metres, wrong, first, off, wide, k0 = R.stand_ins(), 0., 0, [], [], [], 0
    R.over.update(a, model=sys.argv[1], bench_dir=str(R.ROOT / 'bench'), tune_file='none', overlay_port=0)
    mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
    for i, (tx, ty, w, h, many) in enumerate(truth[:first_n]):
        R.said.clear()
        n = R.node(ch)
        t0, done, was, on, last = 1000. * (i + 1), None, False, [], None
        n.odom.extend((t0 + t, v * t, 0., 0.) for t in np.arange(-1, 18, .05))
        if net:
            n.sess = NS(run=answer, get_inputs=n.sess.get_inputs)
        if hint == 'none' and n.view:
            n.view.both = lambda *_: (np.zeros(n.sess.get_inputs()[1].shape[1:], np.int8), None)
        for k in np.unique(np.round(np.arange(0, many * STEP / v, dt) * v / STEP).astype(int)):
            if k >= many:
                break
            cap = t0 + k * STEP / v
            img = rgb[k0 + k][:, :, ::-1]
            img = cv2.resize(np.vstack((np.repeat(img[:1], img.shape[1] * 9 // 16 // 14 * 14 - len(img), 0), img)), (1536, 864), interpolation=cv2.INTER_CUBIC)
            R.clock[0], n.frame = cap + late, (cv2.imencode('.jpg', img, [1, 92])[1].tobytes(), cap)
            done = n._step(n.cfg, mean, std, done)
            n._publish()
            now = k * STEP + v * late + FRONT                                  # where the bumper is when the answer is there
            q, all_ = (np.array(R.said.get('camera/' + s, []), float).reshape(-1, 2) - (CAM, 0) for s in ('craters' if what in HOLES else 'hazards', 'hazards'))
            q, gap = q[np.hypot(q[:, 0] - tx, q[:, 1] - ty) < w / 2 + .15], tx + CAM - w / 2 - now
            away = all_[np.hypot(all_[:, 0] - tx, all_[:, 1] - ty) > (w / 2 + .25 if what != 'none' else 0)] + (CAM, 0)
            bad = ((np.abs(away[:, 1]) < .39) & (away[:, 0] > now) & (away[:, 0] < now + .6)).sum() >= 3
            wrong, was = wrong + (bad and not was), bad
            on.append((gap, len(q) >= 3))
            if len(q) >= 3 and gap > 0:
                last = q.mean(0) - (tx, ty), np.ptp(q[:, 1]) + .05 - w
        k0, metres = k0 + int(many), metres + many * STEP
        first.append([next((o for p, o in reversed(on) if p >= g), False) for g in (.6, .4, .2, 0)])          # there then, not only once before
        if last:
            off.append(last[0] * 100)
            wide.append(last[1] * 100)
    p, truth = np.array(first), truth[:first_n]
    say = f'{what} {light} {tilt:+.0f} deg {v:.2f} m/s {a or "as set"}{", no hint" * (hint == "none")}: stops for nothing {wrong} in {metres:.0f} m'
    if what != 'none':
        big = np.abs(truth[:, 3]) >= np.median(np.abs(truth[:, 3]))
        say += (f' | {len(p)} drives, on the map 60/40/20/0 cm before the bumper: {"/".join(f"{v * 100:.0f}" for v in p.mean(0))} %'
                f' (the {np.median(np.abs(truth[:, 3])) * 100:.0f}+ cm ones {"/".join(f"{v * 100:.0f}" for v in p[big].mean(0))})')
        if off:
            off = np.array(off)
            say += f' | placed {np.median(off[:, 0]):+.0f}+-{off[:, 0].std():.0f} cm along, {np.median(off[:, 1]):+.0f}+-{off[:, 1].std():.0f} beside, width {np.median(wide):+.0f}+-{np.std(wide):.0f}'
    print(say, flush=True)


if __name__ == '__main__':
    main()
