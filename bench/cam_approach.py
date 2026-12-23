"""Is a crater (or a low rock) on the map before the rover gets there, and where? Rendered drives straight at one of a shape and on sand the network
never saw (train/sand_scenes.py, split val), through the rover's own camera program (stand-ins of cam_map_replay.py) with the Pi's 2.4 pictures/s and
0.6 s delay, rocking as measured on sand.
  train/.venv/Scripts/python bench/cam_approach.py train/out/depth_opt/x_mm.onnx train/out/craters/x.pt [drives=80] [what=crater|rock|none] [tilt=1.0]
      [seed=1] [v=0.42] [pit_deep=0.035 ...]           settings of cam_detect.CFG; the drives and the network's answers are kept in train/out/approach.
      [net=onnx]: the exported network itself answers (slow); [first=20]: only the first drives
      [light=dusk]: only the light of the arena runs (ground at 5-17 of 255); [light=sunny,overcast]: only daylight"""
import sys

import cv2
import numpy as np

import cam_map_replay as R

sys.path.insert(0, str(R.ROOT / 'train'))
STEP, DT, LATE, FRONT, CAM = 0.0875, 1 / 2.4, 0.6, 0.31, 0.23          # STEP m between the rendered pictures: at 0.21 m/s it gets every one, at 0.42 every second
OUT = R.ROOT / 'train' / 'out' / 'approach'


def scene(S, what):
    """One crater 20-50 cm wide or one rock 6-18 cm high, 2.2-2.6 m ahead and up to 25 cm beside the middle; heights, material, (x, y, width, height)."""
    import torch
    G, m = S._ground(), dict(craters=[])
    Z, M = G.clone(), torch.zeros_like(G)
    x, y, w, h = S.u(2.2, 2.6), S.u(-.25, .25), S.u(.20, .50), 0.
    if what == 'crater':
        S._carve(G, Z, M, m, x, y, w)
        h = -m['craters'][0][3]
    if what == 'rock':
        w, h = S.u(.10, .30), S.u(.06, .18)
        q, a, b = S._window(x, y, .8 * w)
        a, b = S._rotate(a, b, S.u(0, 3.14))
        d = ((a / (w / 2)) ** 2 + (b / (w / 2 * S.u(.6, 1))) ** 2).sqrt() * (1 + .11 * torch.sin(5 * torch.atan2(b, a)))
        top = G[q] + h * (1 - d ** S.u(1.4, 3)).clamp_min(0) ** S.u(.32, .85)
        take = (d < 1) & (top > Z[q])
        Z[q] = torch.where(take, top, Z[q])
        M[q].masked_fill_(take, 2)
    return G, Z, M, (x, y, w, h)


def pictures(what, tilt, seed, N, light=''):
    """[pictures, every STEP m], [what stands there] of N drives; the light, colours and exposure stay the same all the way."""
    import torch
    from sand_scenes import SandScenes
    f = OUT / f'{what}_{tilt:g}_{seed}_{N}{"_" + light if light else ""}.npz'
    if not f.exists():
        S, rgb, truth = SandScenes('', split='val', seed=seed), [], []
        if light:
            S.MODES, S.DUSK = {k: p / sum(S.MODES[q] for q in light.split(',')) for k, p in S.MODES.items() if k in light.split(',')}, (5, 17)
        with torch.no_grad():
            for _ in range(N):
                G, Z, M, t = scene(S, what)
                look, roll = int(S.i(1 << 30)), S.u(-2, 2)
                for x in np.arange(0, t[0] - .1, STEP):
                    c = int(round(x / S.S))
                    g, z, m = (torch.cat((q[:, c:], q[:, -1:].expand(-1, c)), 1) for q in (G, Z, M))
                    cam = dict(h=0.24, pitch=tilt + S.rng.normal(0, 1.2), roll=roll + S.rng.normal(0, .8), fx=982., cx=768., cy=452.)
                    _, surface = S._surface(g - g[480, 0], z - g[480, 0], m, cam)
                    kept, S.rng = S.rng, np.random.default_rng(look)
                    S.u, S.i = S.rng.uniform, S.rng.integers
                    S.gen.manual_seed(look)
                    rgb.append(S._render(z - g[480, 0], surface)[0].cpu().numpy())
                    S.rng, S.u, S.i = kept, kept.uniform, kept.integers
                truth.append((*t, len(np.arange(0, t[0] - .1, STEP))))
        OUT.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(f, rgb=np.stack(rgb), truth=np.array(truth))
    d = np.load(f)
    return d['rgb'], d['truth'], f


def depths(ckpt, rgb, f):
    q = f.with_name(f.stem + '_' + ckpt.replace('\\', '/').split('/')[-1] + '.npy')
    if not q.exists():
        import da3_batch as D
        np.save(q, D.infer(D.load(ckpt, half=True), list(rgb)).astype(np.float32))
    return np.load(q)


def main():
    a = dict(v.split('=') for v in sys.argv[3:])
    N, what, tilt, seed, v = int(a.pop('drives', 80)), a.pop('what', 'crater'), float(a.pop('tilt', 1.0)), int(a.pop('seed', 1)), float(a.pop('v', .42))
    rgb, truth, f = pictures(what, tilt, seed, N, light := a.pop('light', ''))
    raw = depths(sys.argv[2], rgb, f)
    if a.pop('only', ''):
        return
    net, first_n = a.pop('net', ''), int(a.pop('first', N))
    ch, metres, wrong, first, off, wide, k0 = R.stand_ins(), 0., 0, [], [], [], 0
    R.over.update(a, model=sys.argv[1], bench_dir=str(R.ROOT / 'bench'), tune_file='none', overlay_port=0)
    mean, std = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
    for i, (tx, ty, w, h, many) in enumerate(truth[:first_n]):
        R.said.clear()
        n = R.node(ch)
        t0, done, was, on, last = 1000. * (i + 1), None, False, [], None
        n.odom.extend((t0 + t, v * t, 0., 0.) for t in np.arange(-1, 18, .05))
        for k in np.unique(np.round(np.arange(0, many * STEP / v, DT) * v / STEP).astype(int)):
            if k >= many:
                break
            cap = t0 + k * STEP / v
            if net != 'onnx':
                n.sess.run = lambda *_, z=raw[k0 + k]: [z[None]]
            img = cv2.resize(rgb[k0 + k][:, :, ::-1], (1536, 864), interpolation=cv2.INTER_CUBIC)
            R.clock[0], n.frame = cap + LATE, (cv2.imencode('.jpg', img, [1, 92])[1].tobytes(), cap)
            done = n._step(n.cfg, mean, std, done)
            n._publish()
            now = k * STEP + v * LATE + FRONT                                  # where the bumper is when the answer is there
            q, all_ = (np.array(R.said.get('camera/' + s, []), float).reshape(-1, 2) - (CAM, 0) for s in ('craters' if what == 'crater' else 'hazards', 'hazards'))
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
    say = f'{what} {light} {tilt:+.0f} deg {v:.2f} m/s {a or "as set"}: stops for nothing {wrong} in {metres:.0f} m'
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
