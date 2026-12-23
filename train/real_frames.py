"""The rover's own photos as training material (operator 2026-12-23): each with the untuned network's depth, laid on the level ground plane.
  python train/real_frames.py            -> data/craters/real/*.npy   (photo 672x364, rgb and depth 336x182, bare ground, camera pose, run)
  python train/real_frames.py --graft 6000 [--sheet out.jpg]   -> data/craters/graft: craters cut into them (sand_scenes.graft)
  python train/real_frames.py --graft 1500 --decoy             -> data/craters/decoy: the same cutting, but flat
  python train/real_frames.py --fine                           -> data/craters504/real: the same photos for the fine network (export_da3.SIZES), each with the
                                                                  hint of an earlier one (zane_drive/parallax.py)
  ... --graft 6000 --pairs [--decoy]                           -> data/craters504/graftp, decoyp: the photo as the earlier picture of a pair and what a camera
                                                                  a little further on would see of the same sand
Only the yard's training runs of 2026-12-17: none with a labelled frame or a real hole. Nothing from the arena (operator 2026-12-23)."""
import argparse
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'bench'), os.path.join(HERE, '..', 'packages', 'zane_drive')]
import da3_batch as D  # noqa: E402  (offline switches first)
import cv2  # noqa: E402
import ground_align as ga  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from zane_drive.cam_detect import brighten  # noqa: E402
from zane_drive.parallax import View  # noqa: E402

DATA = os.path.join(HERE, '..', 'data')
POSE = dict(h=0.24, fx=982.0, cx=768.0, cy=452.0)
YARD = ('102035', '102153', '102330', '102749', '115840', '120209')                 # pitch 0


def files():
    for r in YARD:
        yield from ((r, 0.0, f) for f in sorted(glob.glob(os.path.join(DATA, 'depth', 'run_20261217_' + r, '*.jpg'))))


def on_plane(raw, pitch, seen=-5.0):
    """Relative depth of the untuned network -> (depth in m with the ground exactly on the level plane, bare ground, roll), or None.
    Its floor reads progressively short with distance; that factor, by distance, is taken out of everything standing there too."""
    cam = dict(ga.CAM, h=POSE['h'])
    f = ga.fit_level(raw, cam, -pitch, -pitch + seen)
    if not f['ok'] or f['inliers'] < 0.45:
        return None
    z = ga.apply(raw, 'metric', f['s'], f['t'], cam).astype(np.float32)
    X, Y = ga.grid(*raw.shape, cam)
    r, p = np.radians(f['roll']), np.radians(pitch)
    down = np.cos(r) * Y + np.sin(r) * X
    fall = np.sin(p) + down * np.cos(p)
    flat = np.where(fall > 1e-3, POSE['h'] / np.maximum(fall, 1e-3), np.inf)
    ahead = flat * (np.cos(p) - down * np.sin(p))
    ratio, edges = z / flat, np.geomspace(0.4, 8.0, 22)
    prof = []
    for a, b in zip(edges, edges[1:]):
        q = ratio[(ahead >= a) & (ahead < b)]
        q = q[(q > 0.45) & (q < 1.35)]
        prof.append(np.median(q) if len(q) > 40 else np.nan)
    prof = np.array(prof)
    if np.isfinite(prof).sum() < 5:
        return None
    mid = np.sqrt(edges[1:] * edges[:-1])
    ok = np.isfinite(prof)
    prof = np.convolve(np.pad(np.interp(mid, mid[ok], prof[ok]), 1, mode='edge'), np.ones(3) / 3, 'valid')
    z = z / np.interp(np.minimum(ahead, 8.0), mid, prof)
    height = POSE['h'] - z * fall
    ground = (np.abs(height) < 0.02 + 0.012 * np.minimum(ahead, 4.0)) & (ahead < 4.0)
    ground = cv2.erode(cv2.morphologyEx(ground.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)), np.ones((3, 3), np.uint8)) > 0
    return z.astype(np.float32), ground, -f['roll']        # sand_scenes counts roll the other way round


def prepare(device):
    model = D.load(device=device)
    out = {k: [] for k in ('photo', 'rgb', 'depth', 'mask', 'cam', 'run')}
    todo = list(files())
    to = os.path.join(DATA, 'craters', 'real')
    for i in range(0, len(todo), 16):
        part = [(r, p, cv2.imread(f)) for r, p, f in todo[i:i + 16]]
        part = [(r, p, brighten(im)[:, :, ::-1]) for r, p, im in part if im is not None]
        net = [cv2.resize(im, (D.W, D.H), interpolation=cv2.INTER_AREA) for _, _, im in part]
        for (r, p, im), raw in zip(part, D.infer(model, net)):
            got = on_plane(raw, p)
            if got is None or got[1].mean() < 0.08:
                continue
            for k, v in zip(out, (cv2.resize(im, (2 * D.W, 2 * D.H), interpolation=cv2.INTER_AREA), cv2.resize(im, (D.W, D.H), interpolation=cv2.INTER_AREA),
                                  got[0].astype(np.float16), np.where(got[1], 0, 3).astype(np.uint8), (POSE['h'], p, got[2], POSE['fx'], POSE['cx'], POSE['cy']), r)):
                out[k].append(v)
        if i % 160 == 0:
            print(f'{i + len(part)}/{len(todo)} photos, {len(out["run"])} usable', flush=True)
    os.makedirs(to, exist_ok=True)
    for k, v in out.items():
        np.save(os.path.join(to, k + '.npy'), np.array(v))
    runs, n = np.unique(out['run'], return_counts=True)
    print('usable photos per run', dict(zip(runs.tolist(), n.tolist())), 'roll', {r: round(float(np.median([c[2] for c, q in zip(out['cam'], out['run']) if q == r])), 1) for r in runs})


def finer(run):
    """One run's photos of data/craters/real at the fine network's size, with the hint of the best of the photos up to 3 s before. How the rover moved between
    them is not known, so several distances are tried."""
    cv2.setNumThreads(1)
    W, H, top = D.ex.SIZES[288]
    R = {k: np.load(os.path.join(DATA, 'craters', 'real', k + '.npy'), mmap_mode='r') for k in ('photo', 'depth', 'mask', 'cam', 'run')}
    todo, V, was, out = list(np.flatnonzero(R['run'] == run)), View(W, H, top), [], []
    for r, _, f in files():
        im = cv2.imread(f) if r == run and todo else None
        if im is None:
            continue
        im, t = brighten(im)[:, :, ::-1], int(os.path.splitext(os.path.basename(f))[0]) / 1e9
        small, k = cv2.resize(im, (W, H), interpolation=cv2.INTER_AREA), todo[0]
        grey = cv2.cvtColor(small[top:], cv2.COLOR_RGB2GRAY)
        if np.array_equal(cv2.resize(im, (2 * D.W, 2 * D.H), interpolation=cv2.INTER_AREA), R['photo'][k]):                # prepare() took this one
            tilt, best = np.radians(R['cam'][k][1:3]), (None, 0.)
            for g in [g for q, g in was[-6:] if t - q < 3.2]:
                for x in (-.1, -.25, -.4):
                    way, like = V.line_up(grey, g, (x, 0, 0, 0, *tilt, *tilt))
                    if way is not None and np.hypot(way[0], way[1]) > .08 and like > best[1]:
                        best = g, like, way
            hint = V.both(grey, best[0], best[2])[0] if best[0] is not None else V.both(grey, grey, np.zeros(8))[0]
            depth = 1 / cv2.resize(1 / np.maximum(R['depth'][k].astype(np.float32), 1e-3), (W, H))
            out.append((k, cv2.resize(im, (2 * W, 2 * H), interpolation=cv2.INTER_AREA), small, depth, cv2.resize(R['mask'][k], (W, H), interpolation=cv2.INTER_NEAREST), hint))
            todo.pop(0)
        was.append((t, grey))
    return out


def fine():
    from multiprocessing import Pool
    W, H, top = D.ex.SIZES[288]
    old, to = os.path.join(DATA, 'craters', 'real'), os.path.join(DATA, 'craters504', 'real')
    os.makedirs(to, exist_ok=True)
    run = np.load(os.path.join(old, 'run.npy'))
    spec = dict(photo=(np.uint8, (2 * H, 2 * W, 3)), rgb=(np.uint8, (H, W, 3)), depth=(np.float16, (H, W)), mask=(np.uint8, (H, W)), hint=(np.int8, (D.ex.HINT, (H - top) // 2, W // 2)))
    f, n = {k: np.lib.format.open_memmap(os.path.join(to, k + '.npy'), 'w+', t, (len(run), *s)) for k, (t, s) in spec.items()}, 0
    with Pool(int(os.environ.get('J', 6))) as pool:
        for part in pool.imap_unordered(finer, np.unique(run)):
            for k, *v in part:
                for q, x in zip(f.values(), v):
                    q[k] = x
            n += len(part)
    for k in ('cam', 'run'):
        np.save(os.path.join(to, k + '.npy'), np.load(os.path.join(old, k + '.npy')))
    print(f'{n} of {len(run)} photos found again, {int(f["hint"].any((1, 2, 3)).sum())} with a hint')


def graft(n, sheet, decoy, seed=3, pairs=False, device='cuda'):
    import sand_scenes as SS
    data, (W, H, top) = os.path.join(DATA, 'craters' + '504' * pairs), D.ex.SIZES[288 if pairs else 312]
    R = {k: np.load(os.path.join(data, 'real', k + '.npy'), mmap_mode='r') for k in ('photo', 'depth', 'mask', 'cam', 'run')}
    seed += decoy + 10 * pairs
    runs = np.unique(R['run'])
    out = os.path.join(data, ('decoy' if decoy else 'graft') + 'p' * pairs)
    os.makedirs(out, exist_ok=True)
    spec = dict(rgb=(np.uint8, (n, H - top, W, 3)), depth=(np.float16, (n, H - top, W)), mask=(np.uint8, (n, H - top, W)), pose=(np.float32, (n, 6)))
    if pairs:
        spec.update(rgb_old=spec['rgb'], pose_old=(np.float32, (n, 9)))
    f = None if sheet else SS.maps(out, spec)
    i, cells = 0 if sheet else SS.filled(f['pose']), []                         # stopped before: it goes on, with other pictures
    S, rng = SS.SandScenes('unused', device, H=H, W=W, split='train', seed=seed + i), np.random.default_rng(seed + i)
    while i < n:
        k = rng.choice(np.flatnonzero(R['run'] == rng.choice(runs)))                # every run counts the same
        cam = dict(zip(('h', 'pitch', 'roll', 'fx', 'cx', 'cy'), map(float, R['cam'][k])))
        step = None
        if pairs:                                               # driven on straight, or turned as well (SandScenes.pair)
            u, N, turn = rng.uniform, rng.normal, rng.random() < .15
            step = dict(x0=u(0, .2) if turn else u(.06, .45), y0=N(0, .015), yaw=np.radians(u(-14, 14) if turn else N(0, 1.5)),
                        pitch=cam['pitch'] + N(0, 1.3), roll=cam['roll'] + N(0, .9), h=cam['h'] + N(0, .006))
        got = S.graft(np.array(R['photo'][k]), R['depth'][k].astype(np.float32), R['mask'][k] == 0, cam, decoy, step)
        if got is None:
            continue
        if pairs:
            rgb, z, mask, old = got[0].permute(1, 2, 0), got[1], got[2], got[3].permute(1, 2, 0)
            rgb, old, z, mask = (v[top:].cpu().numpy() for v in (rgb.round().byte(), old.round().byte(), z, mask))
            if (mask < 5).mean() < .5:                     # hardly anything of it is known
                continue
            c, s, x, y = np.cos(step['yaw']), np.sin(step['yaw']), step['x0'], step['y0']
            if sheet:
                cells.append(np.hstack((old[:, :, ::-1], rgb[:, :, ::-1], cv2.applyColorMap(np.uint8(mask) * 50, cv2.COLORMAP_JET))))
            else:
                f['rgb'][i], f['rgb_old'][i], f['depth'][i], f['mask'][i] = rgb, old, z, mask
                f['pose'][i], f['pose_old'][i] = [step[k] if k in step else cam[k] for k in cam], (*cam.values(), -c * x - s * y, s * x - c * y, -step['yaw'])
            i += 1
            if i % 500 == 0:
                print(f'{i}/{n}', flush=True)
            continue
        rgb = got[0].permute(1, 2, 0).round().byte().cpu().numpy()
        z, mask = got[1].cpu().numpy(), got[2].cpu().numpy()
        if sheet:
            old = cv2.resize(R['photo'][k], (D.W, D.H), interpolation=cv2.INTER_AREA)
            fall = POSE['h'] - z * _fall(cam)
            h = cv2.applyColorMap(np.clip((fall + .2) * 637, 0, 255).astype(np.uint8), cv2.COLORMAP_COOL)
            cells.append(np.hstack((old[:, :, ::-1], rgb[:, :, ::-1], h)))
        else:
            f['rgb'][i], f['depth'][i], f['mask'][i], f['pose'][i] = rgb, z, mask, R['cam'][k]
        i += 1
        if i % 500 == 0:
            print(f'{i}/{n}', flush=True)
    if sheet:
        cv2.imwrite(sheet, np.vstack([np.hstack(cells[j:j + 2]) for j in range(0, len(cells) - 1, 2)]), [1, 92])


def _fall(cam):
    X, Y = ga.grid(D.H, D.W, dict(ga.CAM, h=cam['h']))
    r, p = np.radians(cam['roll']), np.radians(cam['pitch'])
    return np.sin(p) + (np.cos(r) * Y - np.sin(r) * X) * np.cos(p)


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('--graft', type=int, default=0)
    ap.add_argument('--decoy', action='store_true')
    ap.add_argument('--pairs', action='store_true')
    ap.add_argument('--fine', action='store_true')
    ap.add_argument('--sheet')
    ap.add_argument('--device', default='cuda')
    a = ap.parse_args()
    if a.graft:
        graft(a.graft, a.sheet, a.decoy, pairs=a.pairs, device=a.device)
    elif a.fine:
        fine()
    else:
        if a.device == 'cpu':
            torch.set_num_threads(4)
        prepare(a.device)
