"""ft4 (2026-12-17 afternoon): calibration of the ground alignment against lidar, IMU pitch, temporal smoothing, and a
lidar + pseudo-label fine-tune. Result: nothing beat the un-tuned model + ground_align on the held-out runs (RESULTS.md).

  .venv\\Scripts\\python ft4.py prep                 label every run (out\\ft4\\labels), cache un-tuned outputs (out\\ft4\\cache.npz, 0.9 GB)
  .venv\\Scripts\\python ft4.py calib                joint fit of camera height / horizon pitch / lidar offset to the lidar labels
  .venv\\Scripts\\python ft4.py variants [sets]      alignment variants (auto, smoothed, affine, scale, fixed) scored on lidar
  .venv\\Scripts\\python ft4.py margin               how far above the truth the current recipe reads, per distance
  .venv\\Scripts\\python ft4.py train NAME k=v ...   fine-tune (CFG below) -> out\\ft4\\NAME.pt (best on validation), NAME_last.pt
  .venv\\Scripts\\python ft4.py soup OUT A B C       mean of the weights of several runs
  .venv\\Scripts\\python ft4.py test NAME sets       tuned model vs the current recipe on lidar
  .venv\\Scripts\\python ft4.py export base|NAME     fp32 + int8 ONNX, int8 vs fp32, CPU ms / frame
out\\ft4\\imu_test.py = IMU pitch in the aligner; out\\ft4\\summ.py = summary of the training logs.

Split by run (101219 is all blank frames). TRAIN: 102035 102153 102330 102749 115840 120209. VAL (selection): 102935 +
lab_01 photos 9-11. TEST (never trained or selected on): 103246 103510 120019 outdoor, test4 (4 bricks) indoor.
"""
import glob
import json
import os
import sys

import cv2
import numpy as np
import torch
from transformers import AutoModelForDepthEstimation

import finetune as ft
import finetune2 as ft2
from finetune import DEV, H, W, FULL_H, FULL_W, OUTDOOR, gather, norm
import ground_align as ga
import label_bag as lb

OUT = os.path.join(ft.HERE, 'out', 'ft4')
R = 'run_20261217_'
TRAIN = [R + r for r in ('102035', '102153', '102330', '102749', '115840', '120209')]
VAL = [R + '102935']
HELD = [R + r for r in ('103246', '103510', '120019')]
IMU_RUNS = [R + r for r in ('115840', '120019', '120209')]
LAB4 = os.path.join(OUT, 'labels')            # my own labels (all runs, relaxed gyro gate on the IMU runs)
BINS = ((0, 1), (1, 2), (2, 4), (4, 1e9))


# ---------------------------------------------------------------- bags
def read_imu(run):
    """(t, pitch_up_deg, roll_deg, gyro_z rad/s, accel xyz) from /imu/data. pitch from the fused quaternion, + = nose up."""
    from mcap_ros2.reader import read_ros2_messages
    rows = []
    for m in read_ros2_messages(glob.glob(os.path.join(lb.DATA, 'bags', run, '*.mcap'))[0], topics=['/imu/data']):
        r = m.ros_msg
        q, a = r.orientation, r.linear_acceleration
        pitch = np.arcsin(np.clip(2 * (q.w * q.y - q.z * q.x), -1, 1))            # ROS: + = nose down
        roll = np.arctan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        rows.append((lb.t(r.header.stamp), -np.degrees(pitch), np.degrees(roll), r.angular_velocity.z, a.x, a.y, a.z))
    return np.array(rows)


def label_all():
    """Same as label_bag.label_run but written to out\\ft4\\labels, every sharp frame kept (also frames with no label, for
    the IMU pitch test), no duplicate filter, and on the IMU runs the gate is |gyro z| smoothed over 0.5 s < 8 deg/s
    (raw gyro on dirt is vibration: std 5-8 deg/s). Adds pitch / roll (deg, IMU quaternion) where the IMU is alive."""
    for run in TRAIN + VAL + HELD:
        frames = sorted(glob.glob(os.path.join(lb.DATA, 'depth', run, '*.jpg')))
        scans, rate, odo, src = lb.read_bag(glob.glob(os.path.join(lb.DATA, 'bags', run, '*.mcap'))[0])
        imu = read_imu(run) if run in IMU_RUNS else None
        if imu is not None:
            k = np.ones(50) / 50
            rate = np.stack([imu[:, 0], np.convolve(imu[:, 3], k, 'same')], 1)
        st = np.array([s[0] for s in scans])
        out = os.path.join(LAB4, run)
        os.makedirs(out, exist_ok=True)
        n = dict(frames=len(frames), no_scan=0, turning=0, blank=0, close=0, kept=0, labels=0)
        for f in frames:
            t = int(os.path.basename(f)[:-4]) * 1e-9
            i = int(np.argmin(np.abs(st - t)))
            grey = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            if cv2.Laplacian(grey, cv2.CV_64F).var() < lb.BLANK:
                n['blank'] += 1
                continue
            w = (rate[:, 0] > t - 0.6) & (rate[:, 0] < t + 0.2)
            yr = float(np.degrees(np.abs(rate[w, 1]).max())) if w.any() else 0.0
            u = v = z = np.zeros(0)
            if abs(st[i] - t) > lb.MAX_DT:
                n['no_scan'] += 1
            elif yr > (8.0 if imu is not None else lb.MAX_YAW_RATE):
                n['turning'] += 1
            elif lb.near_in_view(*scans[i][1:]):
                n['close'] += 1
            else:
                u, v, z = lb.project(lb.drop_jumps(scans[i][1]), scans[i][2], scans[i][3])
                u, v, z = u[z > lb.Z_MIN], v[z > lb.Z_MIN], z[z > lb.Z_MIN]
            pr = (np.nan, np.nan)
            if imu is not None:
                j = int(np.argmin(np.abs(imu[:, 0] - t)))
                pr = (imu[j, 1], imu[j, 2])
            np.savez_compressed(os.path.join(out, os.path.basename(f)[:-4] + '.npz'), u=u, v=v, z=z, stamp=t, yaw_rate=yr,
                                pitch=pr[0], roll=pr[1], near=lb.near_in_view(*scans[i][1:]))
            n['kept'] += 1
            n['labels'] += len(z)
        print(run[-6:], src, n, flush=True)


def load_run(run, img=True):
    """Every sharp frame of a run in time order: img (float RGB 252x448), ui, vi, z (may be empty), pitch, roll, stamp."""
    fr = []
    for f in sorted(glob.glob(os.path.join(LAB4, run, '*.npz'))):
        d = np.load(f)
        fr.append({'name': run[-6:] + '/' + os.path.basename(f)[:-4], 'run': run[-6:],
                   'ui': np.clip((d['u'] * W / FULL_W).astype(int), 0, W - 1),
                   'vi': np.clip((d['v'] * H / FULL_H).astype(int), 0, H - 1), 'z': d['z'],
                   'pitch': float(d['pitch']), 'roll': float(d['roll']), 'stamp': float(d['stamp']), 'near': bool(d['near'])})
        if img:
            fr[-1]['img'] = ft.load_img(os.path.join(lb.DATA, 'depth', run, os.path.basename(f)[:-4] + '.jpg'))
    return fr


def prep():
    label_all()
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    cache = {}
    for run in TRAIN + VAL + HELD:
        fr = load_run(run)
        cache['raw_' + run[-6:]] = ft2.infer(model, fr).astype(np.float16)
        cache['img_' + run[-6:]] = (np.stack([f['img'] for f in fr]) * 255 + 0.5).astype(np.uint8)   # training only
        print(run[-6:], len(fr), flush=True)
    for k, fr in (('lab', ft.load_lab()), ('test4', ft.load_test())):
        cache['raw_' + k] = ft2.infer(model, fr).astype(np.float32)
    np.savez(os.path.join(OUT, 'cache.npz'), **cache)


_C = {}


def cached(key):
    if not _C:
        _C.update(np.load(os.path.join(OUT, 'cache.npz')))
    return _C[key]


def sets(names=('train', 'val', 'held', 'lab', 'test4')):
    """name -> (frames without images, raw outputs of the un-tuned model)."""
    S = {}
    for nm, runs in (('train', TRAIN), ('val', VAL), ('held', HELD)):
        if nm in names:
            fr = sum((load_run(r, img=False) for r in runs), [])
            S[nm] = (fr, np.concatenate([cached('raw_' + r[-6:]) for r in runs]).astype(np.float32))
    if 'lab' in names:
        S['lab'] = (ft.load_lab(), cached('raw_lab'))
    if 'test4' in names:
        S['test4'] = (ft.load_test(), cached('raw_test4'))
    return S


# ---------------------------------------------------------------- calibration
def pooled(frames, raws):
    """For every lidar label: xi = (q - C) / |A,B| of its frame's ground plane (so 1/z = cos(p)/h * xi - sin(p)/h),
    true z, frame index. Only frames whose ground fit is ok."""
    xi, z, fi, pit = [], [], [], []
    for i, (f, r) in enumerate(zip(frames, raws)):
        if 'ui' in f:
            if len(f['z']) == 0:
                continue
            q, zz = 1 / np.maximum(r[f['vi'], f['ui']], 1e-6), f['z']
        else:
            p, zz = ft.read(f, r)
            q = 1 / p
        g = ga.fit(r, 'metric', 'affine')
        if not g['ok']:
            continue
        A, B, C = g['plane']
        xi.append((q - C) / np.hypot(A, B)); z.append(zz); fi.append(np.full(len(zz), i))
        pit.append(np.full(len(zz), f.get('pitch', np.nan)))
    return np.concatenate(xi), np.concatenate(z), np.concatenate(fi), np.concatenate(pit)


def grid_fit(xi, z, zmax=4.0, d=0.0):
    """h, pitch (deg) minimising the median |log(pred / true)| over labels nearer than zmax. d = metres added to the labels."""
    m = z < zmax
    xi, z = xi[m], z[m] + d
    hs, ps = np.arange(0.15, 0.40, 0.0025), np.radians(np.arange(-6, 6.01, 0.1))
    inv = np.cos(ps)[None, :, None] / hs[:, None, None] * xi[None, None] - (np.sin(ps)[None, :, None] / hs[:, None, None])
    err = np.median(np.abs(np.log(np.maximum(inv, 1e-3) * z[None, None])), 2)
    i, j = np.unravel_index(err.argmin(), err.shape)
    return hs[i], np.degrees(ps[j]), err[i, j], err, hs, ps


def calib():
    S = sets()
    P = {k: pooled(*v) for k, v in S.items()}
    for k, (xi, z, fi, _) in P.items():
        print(f'\n{k}: {len(z)} labels in {len(np.unique(fi))} frames; <1 m {np.sum(z < 1)}, 1-2 {np.sum((z >= 1) & (z < 2))}, 2-4 {np.sum((z >= 2) & (z < 4))}')
        if len(z) < 20:
            for a, b in zip(xi, z):
                print(f'   z {b:.2f}  nominal (h .24, p 0) reads {0.24 / a:.2f}')
            continue
        e0 = np.median(np.abs(np.log(np.maximum(xi / 0.24, 1e-3) * z))[z < 4])
        print(f'   nominal h 0.240 p 0.0: median |log err| {e0:.3f}; signed rel per bin ' + ' '.join(
            f'{np.median(0.24 / xi[(z >= lo) & (z < hi)] / z[(z >= lo) & (z < hi)] - 1):+.2f}' for lo, hi in BINS[:3] if ((z >= lo) & (z < hi)).any()))
        h, p, e, err, hs, ps = grid_fit(xi, z)
        print(f'   free h, p : h {h:.3f}  p {p:+.1f} deg  err {e:.3f}')
        j0 = np.argmin(np.abs(ps))
        print(f'   p = 0     : h {hs[err[:, j0].argmin()]:.3f}  err {err[:, j0].min():.3f}')
        i0 = np.argmin(np.abs(hs - 0.24))
        print(f'   h = 0.24  : p {np.degrees(ps[err[i0].argmin()]):+.1f} deg  err {err[i0].min():.3f}')
        for d in (-0.1, -0.05, 0.05, 0.1, 0.2):
            h, p, e, *_ = grid_fit(xi, z, d=d)
            print(f'   labels {d:+.2f} m: h {h:.3f}  p {p:+.1f}  err {e:.3f}')
    np.savez(os.path.join(OUT, 'pooled.npz'), **{f'{k}_{n}': a for k, v in P.items() for n, a in zip(('xi', 'z', 'fi', 'pitch'), v)})


# ---------------------------------------------------------------- alignment variants scored on lidar
def metrics(p, z):
    """per bin: n, median abs error (m), d<1.25, share of readings more than 10 % ABOVE the truth (the unsafe side)."""
    out = []
    for lo, hi in BINS:
        m = (z >= lo) & (z < hi)
        out.append('-' if not m.any() else f'{m.sum()}: {np.median(np.abs(p[m] - z[m])):.2f} / '
                   f'{(np.maximum(p[m] / z[m], z[m] / p[m]) < 1.25).mean():.2f} / {100 * (p[m] > 1.1 * z[m]).mean():.0f}%')
    return ' | '.join(out)


def label_q(f, r):
    """model output at the frame's lidar labels (inverse: q), and the true z."""
    if 'ui' in f:
        return 1 / np.maximum(r[f['vi'], f['ui']], 1e-6), f['z']
    p, z = ft.read(f, r)
    return 1 / p, z


def all_fits(tag, frames, raws, modes=('auto', 'affine', 'scale')):
    import pickle
    path = os.path.join(OUT, f'fits_{tag}.pkl')
    if os.path.exists(path):
        return pickle.load(open(path, 'rb'))
    rng = np.random.default_rng(0)
    F = [{m: ga.fit(r, 'metric', m, rng=rng) for m in modes} for r in raws]
    for f, fr, r in zip(F, frames, raws):
        if np.isfinite(fr.get('pitch', np.nan)):
            f['imu_raw'] = fr['pitch']
    pickle.dump(F, open(path, 'wb'))
    return F


START = ga.START['dav2_metric_outdoor_small']


def run_seq(frames, F, pick, smooth=0, start=START, max_age=1e9):
    """Emulates the runtime over frames in time order (state reset at each run). pick(fitdict) -> (ok, s, t).
    smooth = N: median of the last N good fits not older than 3 s. Returns per-frame (s, t), share of frames not fresh."""
    st, out, hist, run, stale = start, [], [], None, 0
    for f, d in zip(frames, F):
        if f.get('run') != run:
            st, hist, run = start, [], f.get('run')
        ok, s, t = pick(d)
        if ok:
            hist = [h for h in hist if f.get('stamp', 0) - h[0] < 3.0][-(smooth - 1):] if smooth > 1 else []
            hist.append((f.get('stamp', 0), s, t))
            st = tuple(np.median(np.array(hist)[:, 1:], 0))
        else:
            stale += 1
        out.append(st)
    return out, stale / max(len(frames), 1)


def score_st(frames, raws, sts):
    P, Z = [], []
    for f, r, (s, t) in zip(frames, raws, sts):
        q, z = label_q(f, r)
        if len(z):
            P.append(1 / np.maximum(s * q + t, 1 / ga.CAM['z_max'])); Z.append(z)
    return np.concatenate(P), np.concatenate(Z)


def variants():
    names = sys.argv[2:] or ['train', 'val', 'lab', 'test4']
    S = sets(names)
    log = open(os.path.join(OUT, 'variants.md'), 'a')
    def say(x):
        print(x, flush=True); log.write(x + '\n')
    say('\nCells: n: median abs error m / d<1.25 / share read >10 % too far.   Columns <1 | 1-2 | 2-4 | >4 m')
    for k, (frames, raws) in S.items():
        F = all_fits(k, frames, raws)
        seq = k not in ('lab', 'test4')            # lab_01 and test4 are single photos: no carry-over between them
        V = {'auto (current recipe)': (lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t']), 0),
             'auto, median of 5': (lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t']), 5),
             'affine p=0': (lambda d: (d['affine']['ok'], d['affine']['s'], d['affine']['t']), 0),
             'scale t=0': (lambda d: (d['scale']['ok'], d['scale']['s'], d['scale']['t']), 0),
             'scale, t fixed -0.35': (lambda d: (d['scale']['ok'], d['scale']['s'], -0.35), 0),
             'scale, t fixed -0.35, median of 5': (lambda d: (d['scale']['ok'], d['scale']['s'], -0.35), 5),
             'fixed s, t (no fit)': (lambda d: (False, 0, 0), 0)}
        for name, (pick, sm) in V.items():
            if not seq:
                sts = [(pick(d)[1:] if pick(d)[0] else START) for d in F]
                stale = np.mean([not pick(d)[0] for d in F])
            else:
                sts, stale = run_seq(frames, F, pick, sm)
            say(f'| {k} | {name} (not fresh {100 * stale:.0f}%) | ' + metrics(*score_st(frames, raws, sts)) + ' |')
        if k == 'test4':
            for name, (pick, sm) in V.items():
                p, z = score_st(frames, raws, [(pick(d)[1:] if pick(d)[0] else START) for d in F])
                say(f'   test4 {name}: ' + '  '.join(f'{a:.2f}->{b:.2f} ({100 * (b / a - 1):+.0f}%)' for a, b in zip(z, p)))


# ---------------------------------------------------------------- training
def smooth_st(frames, F, win=1.5):
    """Offline (non-causal) version of the runtime: per frame the median 'auto' (s, t) of the good fits within +-win s of
    the same run. None where there is none."""
    ok = np.array([d['auto']['ok'] and d['auto']['inliers'] >= 0.5 for d in F])
    st = np.array([(d['auto']['s'] or 0, d['auto']['t']) for d in F], float)
    tt = np.array([f.get('stamp', i * 10.0) for i, f in enumerate(frames)])
    run = np.array([f.get('run', str(i)) for i, f in enumerate(frames)])
    out = []
    for i in range(len(frames)):
        m = ok & (run == run[i]) & (np.abs(tt - tt[i]) <= win)
        out.append(tuple(np.median(st[m], 0)) if m.any() else None)
    return out


def lidar_map(f):
    m = np.full((H, W), np.inf, np.float32)
    if 'ui' in f and len(f['z']):
        np.minimum.at(m, (f['vi'], f['ui']), f['z'])
    return np.where(np.isfinite(m), m, 0)


def train_data(runs=None):
    """Tensors on the GPU: img uint8 (N,H,W,3), tea (un-tuned raw), pse (ground-aligned pseudo-label, 0 = none), lid (0 = none)."""
    fr, raw = sets(['train'])['train']
    F = all_fits('train', fr, raw)
    img = np.concatenate([cached('img_' + r[-6:]) for r in TRAIN])
    if runs == 'trainval':                                        # final model: the validation run joins the training set
        vf, vraw = sets(['val'])['val']
        fr, raw, F = fr + vf, np.concatenate([raw, vraw]), F + all_fits('val', vf, vraw)
        img = np.concatenate([img, cached('img_' + VAL[0][-6:])])
    nl = 99 if runs == 'trainval' else LAB_TRAIN                  # the last 3 lab_01 photos are indoor validation (final model: all 11)
    lab = ft.load_lab()[:nl]
    rawl = cached('raw_lab')[:nl]
    Fl = all_fits('lab', ft.load_lab(), cached('raw_lab'))[:nl]
    rep = 10                                                      # indoor replay: 8 lab_01 photos x 10 = 8 % of the samples
    frames = fr + lab * rep
    raws = np.concatenate([raw] + [rawl] * rep)
    imgs = np.concatenate([img] + [(np.stack([f['img'] for f in lab]) * 255 + 0.5).astype(np.uint8)] * rep)
    sts = smooth_st(fr, F) + [(d['auto']['s'], d['auto']['t']) if d['auto']['ok'] else None for d in Fl] * rep
    pse = np.stack([ga.apply(r, 'metric', *st).astype(np.float32) if st else np.zeros((H, W), np.float32) for r, st in zip(raws, sts)])
    lid = np.stack([lidar_map(f) for f in frames])
    print(f'train: {len(fr)} outdoor frames + {len(lab)} lab_01 x {rep}; pseudo-labels on {sum(s is not None for s in sts)}, '
          f'lidar on {int((lid.reshape(len(lid), -1) > 0).any(1).sum())}', flush=True)
    return [torch.as_tensor(a, device=DEV) for a in (imgs, raws, pse, lid)]


def aug(img, maps, g, shift=12):
    """photometric jitter, flip, vertical shift (rows shifted in from outside get label 0). maps: (n,k,H,W)."""
    n = img.shape[0]
    r = lambda lo, hi, *s: torch.empty(n, *s, device=DEV).uniform_(lo, hi, generator=g)
    x = img.float() / 255 * r(0.7, 1.3, 1, 1, 1)
    mu = x.mean((1, 2, 3), keepdim=True)
    x = ((x - mu) * r(0.7, 1.3, 1, 1, 1) + mu).clamp(1e-4, 1) ** r(0.7, 1.4, 1, 1, 1) * r(0.9, 1.1, 1, 1, 3)
    grey = torch.rand(n, 1, 1, 1, device=DEV, generator=g) < 0.1
    x = torch.where(grey, x.mean(3, keepdim=True).expand_as(x), x)
    x = (x + 0.02 * torch.randn(x.shape, device=DEV, generator=g)).clamp(0, 1)
    flip = torch.rand(n, device=DEV, generator=g) < 0.5
    x = torch.where(flip.view(n, 1, 1, 1), x.flip(2), x)
    maps = torch.where(flip.view(n, 1, 1, 1), maps.flip(3), maps)
    s = torch.randint(-shift, shift + 1, (n, 1), device=DEV, generator=g)
    src = torch.arange(H, device=DEV)[None] - s
    real = (src >= 0) & (src < H)
    src, b = src.clamp(0, H - 1), torch.arange(n, device=DEV)[:, None]
    return x[b, src], maps.permute(0, 2, 1, 3)[b, src].permute(0, 2, 1, 3), real[:, None, :, None]


LAB_TRAIN = 8
CFG = dict(trainval=0, lidar=3.0, pseudo=1.0, ssi=0.5, asym=2.0, l2sp=0.0, lr=2e-5, bb_lr=0.0, bb_blocks=0, steps=3000, seed=0, batch=12)


def train():
    """ft4.py train NAME key=value ...   -> out\\ft4\\NAME.pt (best step on the validation run 102935, lidar)."""
    name, cfg = sys.argv[2], dict(CFG)
    cfg.update({k: type(CFG[k])(v) for k, v in (a.split('=') for a in sys.argv[3:])})
    log = open(os.path.join(OUT, f'train_{name}.txt'), 'w')
    def say(x):
        print(x, flush=True); log.write(x + '\n'); log.flush()
    say(f'{name} {cfg}')
    torch.manual_seed(cfg['seed'])
    g = torch.Generator(device=DEV).manual_seed(cfg['seed'])
    img, tea, pse, lid = train_data('trainval' if cfg['trainval'] else None)
    vf, vraw = sets(['val'])['val']
    vimg = cached('img_' + VAL[0][-6:])
    vF = all_fits('val', vf, vraw)
    vst = smooth_st(vf, vF)
    ilab = ft.load_lab()[LAB_TRAIN:]
    iimg = (np.stack([f['img'] for f in ilab]) * 255 + 0.5).astype(np.uint8)
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    for p in model.backbone.parameters():
        p.requires_grad = False
    groups = [{'params': list(model.neck.parameters()) + list(model.head.parameters()), 'lr': cfg['lr']}]
    if cfg['bb_blocks']:
        bb = [p for blk in model.backbone.encoder.layer[-cfg['bb_blocks']:] for p in blk.parameters()]
        for p in bb:
            p.requires_grad = True
        groups.append({'params': bb, 'lr': cfg['bb_lr']})
    params = [p for gr in groups for p in gr['params']]
    init = [p.detach().clone() for p in params]
    opt = torch.optim.AdamW(groups, weight_decay=0.0 if cfg['l2sp'] else 0.01)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, [gr['lr'] for gr in groups], total_steps=cfg['steps'], pct_start=0.1)
    scaler = torch.amp.GradScaler()

    @torch.no_grad()
    def predict(im):
        model.eval()
        return np.concatenate([model(pixel_values=norm(im[i:i + 32].astype(np.float32) / 255)).predicted_depth.float().cpu().numpy()
                               for i in range(0, len(im), 32)])

    def val():
        d = predict(vimg)
        P, Z, e = [], [], []
        for f, dd, r, st in zip(vf, d, vraw, vst):
            if len(f['z']):
                P.append(dd[f['vi'], f['ui']]); Z.append(f['z'])
            if st:                                                # agreement with the aligned un-tuned model on the near ground
                lab = ga.apply(r, 'metric', *st)[150::4, ::4]
                e.append(np.median(np.abs(np.log(np.maximum(dd[150::4, ::4], 1e-3) / lab))))
        p, z = np.concatenate(P), np.concatenate(Z)
        pi, zi = gather(ilab, predict(iimg))                      # indoor validation: lab_01 photos 9-11, lidar
        res = []
        for p_, z_ in ((p, z), (pi, zi)):
            m = z_ < 4
            res += [float(np.median(np.abs(np.log(np.maximum(p_[m], 1e-3) / z_[m])))), float((p_[m] > 1.1 * z_[m]).mean())]
        return (res[0] + 0.5 * res[1] + res[2] + 0.5 * res[3] + 0.5 * float(np.mean(e)), res[0], float(np.mean(e)), res[1],
                metrics(p, z) + f'  || indoor {res[2]:.3f} over {res[3]:.2f}  ' + metrics(pi, zi))

    best, step = (1e9, 0), 0
    v = val()
    say(f'step 0  val {v[0]:.3f} (lidar<4m {v[1]:.3f}, ground {v[2]:.3f}, over {v[3]:.2f})  {v[4]}')
    while step < cfg['steps']:
        for idx in torch.randperm(len(img), device=DEV, generator=g).split(cfg['batch']):
            if step >= cfg['steps']:
                break
            step += 1
            model.train()
            if not cfg['bb_blocks']:
                model.backbone.eval()
            x, maps, real = aug(img[idx], torch.stack([tea[idx].float(), pse[idx], lid[idx]], 1), g)
            t, ps, li = maps[:, 0], maps[:, 1] * real[:, 0], maps[:, 2] * real[:, 0]
            with torch.autocast('cuda', dtype=torch.float16):
                pred = model(pixel_values=norm(x)).predicted_depth.float()
            lp = pred.clamp_min(1e-3).log()

            def l1(lab, w):
                e = lp - lab.clamp_min(1e-3).log()
                w = w * (lab > 0) * torch.where(e > 0, cfg['asym'], 1.0)      # reading too far costs more
                return (e.abs() * w).sum() / w.sum().clamp_min(1)

            loss = cfg['pseudo'] * l1(ps, torch.where(ps <= 4, 1.0, 0.3)) + cfg['lidar'] * l1(li, (2 / li.clamp_min(0.3)).clamp(0.25, 2)) \
                + cfg['ssi'] * (ft.ssi(pred) - ft.ssi(t)).abs().mean()
            if cfg['l2sp']:
                loss = loss + cfg['l2sp'] * sum(((p - p0) ** 2).sum() for p, p0 in zip(params, init))
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            sched.step()
            if step % 100 == 0:
                v = val()
                if v[0] < best[0] and step >= 300:
                    best = (v[0], step)
                    torch.save(model.state_dict(), os.path.join(OUT, name + '.pt'))
                say(f'step {step}  loss {loss.item():.3f}  val {v[0]:.3f} (lidar<4m {v[1]:.3f}, ground {v[2]:.3f}, over {v[3]:.2f})  best @ {best[1]}  {v[4]}')
    torch.save(model.state_dict(), os.path.join(OUT, name + '_last.pt'))     # end of the schedule (lr -> 0): no selection noise


# ---------------------------------------------------------------- scoring a trained model
def load_model(name):
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    if name != 'base':
        model.load_state_dict(torch.load(os.path.join(OUT, name + '.pt'), map_location=DEV))
    return model.eval()


@torch.no_grad()
def predict(model, imgs, tta=False):
    """imgs: (N,H,W,3) float 0..1 or uint8. tta: geometric mean with the mirrored picture."""
    out = []
    for i in range(0, len(imgs), 32):
        x = norm(np.asarray(imgs[i:i + 32], np.float32) / (255 if imgs.dtype == np.uint8 else 1))
        d = model(pixel_values=x).predicted_depth.float()
        if tta:
            d = (d.clamp_min(1e-3).log() + model(pixel_values=x.flip(3)).predicted_depth.float().flip(2).clamp_min(1e-3).log()).mul(0.5).exp()
        out.append(d.cpu().numpy())
    return np.concatenate(out)


def set_imgs(k):
    if k in ('train', 'val', 'held'):
        return np.concatenate([cached('img_' + r[-6:]) for r in {'train': TRAIN, 'val': VAL, 'held': HELD}[k]])
    return np.stack([f['img'] for f in (ft.load_lab() if k == 'lab' else ft.load_test())])


def test():
    """ft4.py test NAME[,NAME2 = ensemble] set [set ...]   raw, + ground alignment, and min with the un-tuned recipe."""
    names, keys = sys.argv[2].split(','), sys.argv[3:]
    S = sets(keys)
    log = open(os.path.join(OUT, 'tables.md'), 'a')
    def say(x):
        print(x, flush=True); log.write(x + '\n')
    say(f'\nModel {"+".join(names)}. Cells: n: median abs error m / d<1.25 / share read >10 % too far.   Columns <1 | 1-2 | 2-4 | >4 m')
    models = [load_model(n) for n in names]
    for k, (frames, raws) in S.items():
        imgs = set_imgs(k)
        seq = k not in ('lab', 'test4')
        F0 = all_fits(k, frames, raws)
        pick = lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t'])
        st0 = run_seq(frames, F0, pick)[0] if seq else [(pick(d)[1:] if pick(d)[0] else START) for d in F0]
        base = [ga.apply(r, 'metric', *st) for r, st in zip(raws, st0)]
        res = {'un-tuned + ground auto (current recipe)': base}
        if names != ['base']:
            for tta in (False, True):
                d = np.exp(np.mean([np.log(np.maximum(predict(m, imgs, tta), 1e-3)) for m in models], 0))
                tag = 'tuned raw' + (' + flip TTA' if tta else '')
                res[tag] = d
                res[tag + ', min with current recipe'] = np.minimum(d, np.stack(base))
                if not tta:
                    al, da = ga.GroundAligner('metric', 'scale', start=(1.0, 0.0)), []
                    for f, x in zip(frames, d):
                        if not seq:
                            al = ga.GroundAligner('metric', 'scale', start=(1.0, 0.0))
                        da.append(al(x))
                    res['tuned + ground scale fit'] = da
        for tag, d in res.items():
            p, z = gather(frames, d)
            say(f'| {k} | {tag} | ' + metrics(p, z) + ' |')
            if k == 'test4':
                say('      ' + '  '.join(f'{a:.2f}->{b:.2f} ({100 * (b / a - 1):+.0f}%)' for a, b in zip(z, p)))
            if k == 'lab':
                say(f'| lab 9-11 (not trained) | {tag} | ' + metrics(*gather(frames[LAB_TRAIN:], d[LAB_TRAIN:])) + ' |')
            if k == 'held':
                for run in HELD:
                    I = [i for i, f in enumerate(frames) if f['run'] == run[-6:]]
                    say(f'| held {run[-6:]} only | {tag} | ' + metrics(*gather([frames[i] for i in I], [d[i] for i in I])) + ' |')


# ---------------------------------------------------------------- export
def export():
    """ft4.py export NAME  ->  out\\ft4\\zane_depth_ft4_fp32.onnx + _int8.onnx; int8 vs fp32; CPU ms / frame."""
    import time
    import onnxruntime as ort
    from onnxruntime.quantization import QuantType, quantize_dynamic

    class Wrap(torch.nn.Module):
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, pixel_values):
            return self.m(pixel_values=pixel_values).predicted_depth

    name = sys.argv[2]
    stem = 'dav2_metric_outdoor_small' if name == 'base' else 'zane_depth_ft4'
    fp32, int8 = (os.path.join(OUT, f'{stem}_{t}.onnx') for t in ('fp32', 'int8'))
    torch.onnx.export(Wrap(load_model(name).cpu()), torch.zeros(1, 3, H, W), fp32, input_names=['pixel_values'],
                      output_names=['predicted_depth'], opset_version=17, dynamo=False)
    quantize_dynamic(fp32, int8, weight_type=QuantType.QUInt8)   # weights only: the sigmoid head stays float
    log = open(os.path.join(OUT, 'tables.md'), 'a')
    def say(x):
        print(x, flush=True); log.write(x + '\n')
    say(f'\nONNX {stem} (from {name}), {"+ ground auto (runtime GroundAligner)" if name == "base" else "no alignment"}. Cells: n: median abs error m / d<1.25 / share read >10 % too far')
    S = sets(['held', 'lab', 'test4'] if name == 'base' else ['val', 'held', 'lab', 'test4'])
    step = 1 if name == 'base' else 3                                   # the aligner carries state: every frame
    out = {}
    for tag, path in (('fp32', fp32), ('int8', int8)):
        sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        assert sess.get_inputs()[0].name == 'pixel_values' and sess.get_inputs()[0].shape == [1, 3, H, W]
        assert sess.get_outputs()[0].name == 'predicted_depth'
        run = lambda im: sess.run(None, {'pixel_values': ((im - ft.MEAN) / ft.STD).transpose(2, 0, 1)[None].astype(np.float32)})[0].squeeze()
        for k, (frames, _) in S.items():
            imgs = set_imgs(k)
            imgs = imgs[::step] if k in ('val', 'held') else imgs
            fr = frames[::step] if k in ('val', 'held') else frames
            d = np.stack([run(np.asarray(im, np.float32) / (255 if im.dtype == np.uint8 else 1)) for im in imgs])
            assert d.shape[1:] == (H, W), d.shape
            if name == 'base':                                                  # exactly the runtime: one GroundAligner per run
                al, run_ = None, None
                for i, f in enumerate(fr):
                    if al is None or f.get('run') != run_ or 'run' not in f:
                        al, run_ = ga.GroundAligner('metric', start=START), f.get('run')
                    d[i] = al(d[i])
            out[tag, k] = d
            say(f'| {k}{" (every 3rd frame)" if k in ("val", "held") and step > 1 else ""} | {tag} | ' + metrics(*gather(fr, d)) + ' |')
            if k == 'test4':
                p, z = gather(fr, d)
                say('      ' + '  '.join(f'{a:.2f}->{b:.2f} ({100 * (b / a - 1):+.0f}%)' for a, b in zip(z, p)))
        im = np.asarray(set_imgs('test4')[0], np.float32)
        t0 = time.perf_counter()
        for _ in range(20):
            run(im)
        say(f'{tag}: {(time.perf_counter() - t0) / 20 * 1e3:.0f} ms / frame on the laptop CPU, {os.path.getsize(path) / 1e6:.0f} MB')
    for k in S:
        a, b = out['fp32', k], out['int8', k]
        near = a < 4
        rel = (np.abs(a - b) / a)[near]
        say(f'{k}: int8 vs fp32, pixels nearer than 4 m: median |diff| {np.median(np.abs(a - b)[near]):.3f} m, median relative '
            f'{np.median(rel):.3f}, 95th pct relative {np.percentile(rel, 95):.3f}, int8 farther by >10 %: {100 * ((b - a) / a > 0.1)[near].mean():.1f}% of pixels')


def soup():
    """ft4.py soup OUTNAME A B C ...   mean of the weights of runs that start from the same model (one file to deploy)."""
    sds = [torch.load(os.path.join(OUT, n + '.pt'), map_location='cpu') for n in sys.argv[3:]]
    torch.save({k: (sum(sd[k].float() for sd in sds) / len(sds)).to(sds[0][k].dtype) for k in sds[0]}, os.path.join(OUT, sys.argv[2] + '.pt'))


def margin():
    """Current recipe: how far above the truth does it read? Quantiles of reading / truth per bin, on the data used for
    development (train + val + lab_01) and, as a check, on the held-out runs and the 4 bricks."""
    S = sets()
    def ratios(keys):
        P, Z = [], []
        for k in keys:
            frames, raws = S[k]
            F = all_fits(k, frames, raws)
            pick = lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t'])
            sts = run_seq(frames, F, pick)[0] if k in ('train', 'val', 'held') else [(pick(d)[1:] if pick(d)[0] else START) for d in F]
            p, z = score_st(frames, raws, sts)
            P.append(p); Z.append(z)
        return np.concatenate(P), np.concatenate(Z)
    for name, keys in (('development (train + val + lab_01)', ['train', 'val', 'lab']), ('held-out runs', ['held']), ('4 bricks', ['test4'])):
        p, z = ratios(keys)
        print(name)
        for lo, hi in ((0, 0.6), (0.6, 1), (1, 1.5), (1.5, 2), (2, 3), (3, 4)):
            m = (z >= lo) & (z < hi)
            if m.sum() >= 3:
                r = p[m] / z[m]
                print(f'  {lo}-{hi} m  n {m.sum():5d}  reading/truth p5 {np.percentile(r, 5):.2f} p50 {np.median(r):.2f} p90 {np.percentile(r, 90):.2f} p95 {np.percentile(r, 95):.2f}'
                      f' | still >10 % too far after x0.8: {100 * (0.8 * r > 1.1).mean():.0f}%  x0.7: {100 * (0.7 * r > 1.1).mean():.0f}%')
            elif m.any():
                print(f'  {lo}-{hi} m  ' + ' '.join(f'{a:.2f}->{b:.2f}' for a, b in zip(z[m], p[m])))


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    globals()[sys.argv[1]]()
