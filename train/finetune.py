"""Fine-tune Depth Anything V2 Metric Outdoor Small on lidar-labelled rover frames (Fable 5.2 plan step 2, 2026-12-16).

  .venv\\Scripts\\python finetune.py           baselines, 4-fold CV, final model on all frames, held-out test -> out\\ft.pt, out\\tables.md
  .venv\\Scripts\\python finetune.py export    out\\ft.pt -> fp32 + int8 ONNX, re-evaluated with onnxruntime

Two test sets: lab_01 lidar points (baselines: all frames; fine-tuned: only frames held out by the fold) and the
4 lidar_points_2026-12-16 frames (never trained on).
"""
import csv
import glob
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault('HF_HOME', os.path.join(HERE, 'hf_cache'))
os.environ.setdefault('USE_HUB_KERNELS', '0')     # transformers otherwise asks the Hub for activation kernels on every forward
if os.path.isdir(os.path.join(os.environ['HF_HOME'], 'hub', 'models--depth-anything--Depth-Anything-V2-Metric-Outdoor-Small-hf')):
    os.environ.setdefault('HF_HUB_OFFLINE', '1')  # models already downloaded: no network (a Hub call hung the first run)
sys.path.insert(0, os.path.join(HERE, '..', 'bench'))

import cv2
import numpy as np
import torch
from transformers import AutoModelForDepthEstimation

import floor_align

DATA = os.path.join(HERE, '..', 'data', 'depth')
OUT = os.path.join(HERE, 'out')
H, W, FULL_H, FULL_W = 252, 448, 864, 1536
FX, CX, CY, DH = 982.0, 768.0, 452.0, 0.048           # bench/collect.py CALIB
MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
OUTDOOR = 'depth-anything/Depth-Anything-V2-Metric-Outdoor-Small-hf'
INDOOR = 'depth-anything/Depth-Anything-V2-Metric-Indoor-Small-hf'
LIN = (0.0935, -0.281)                                 # the Pi's linear correction (fitted on the 4 lidar_points frames)
BINS = [('<1', 0, 1), ('1-2', 1, 2), ('2-4', 2, 4), ('>4', 4, 1e9), ('all', 0, 1e9)]
DEV = 'cuda' if torch.cuda.is_available() else 'cpu'   # cpu: scoring only (the GPU vanished mid-session 2026-12-17)


# ---------------------------------------------------------------- data
def load_img(path):
    """Same preprocessing as the Pi (bench/depth_vs_lidar.py): RGB 0..1, cv2 bilinear resize. Not yet normalised."""
    return cv2.resize(cv2.imread(path)[:, :, ::-1].astype(np.float32) / 255, (W, H))


def load_lab():
    frames = []
    for f in sorted(glob.glob(os.path.join(DATA, 'lab_01', '*.npz'))):
        try:
            d = np.load(f)
            u, v, z = d['u'], d['v'], d['z']
        except Exception:
            continue                                   # 0011 / 0012 are broken
        if len(z) == 0:
            continue
        ui = np.clip((u * W / FULL_W).astype(int), 0, W - 1)
        vi = np.clip((v * H / FULL_H).astype(int), 0, H - 1)
        frames.append({'name': os.path.basename(f)[:-4], 'img': load_img(f[:-4] + '.jpg'), 'ui': ui, 'vi': vi, 'z': z})
    return frames


def load_test():
    frames = []
    with open(os.path.join(DATA, 'lidar_points_2026-12-16', 'depth_vs_lidar.csv')) as fh:
        for r in csv.DictReader(fh):
            z = float(r['lidar_m'])
            # the csv u, v used fx=622 and dh=0.03; redo with the verified geometry so the patch sits on the object
            u = 0.5 + (float(r['u']) - 0.5) * FX / 622.0
            v = (CY - FX * DH / z) / FULL_H
            frames.append({'name': r['label'], 'z': z, 'r0': int(H * v), 'c0': int(W * u),
                           'img': load_img(os.path.join(DATA, 'lidar_points_2026-12-16', f"dvl_{r['label']}.jpg"))})
    return frames


def read(frame, d):
    """(predicted, true) depths at the frame's labelled pixels."""
    if 'ui' in frame:
        return d[frame['vi'], frame['ui']], frame['z']
    hw, hh = max(2, int(W * 0.012)), max(2, int(H * 0.03))
    r0, c0 = frame['r0'], frame['c0']
    return np.array([np.median(d[r0 - hh:r0 + hh + 1, c0 - hw:c0 + hw + 1])]), np.array([frame['z']])


def gather(frames, depths):
    pg = [read(f, d) for f, d in zip(frames, depths)]
    return np.concatenate([p for p, _ in pg]), np.concatenate([g for _, g in pg])


def table(method, dataset, p, g):
    lines = []
    for name, lo, hi in BINS:
        m = (g >= lo) & (g < hi)
        if not m.any():
            continue
        pp, gg = np.maximum(p[m], 1e-3), g[m]
        lines.append(f'| {method} | {dataset} | {name} | {m.sum()} | {np.abs(pp - gg).mean():.3f} | '
                     f'{(np.abs(pp - gg) / gg).mean():.3f} | {(np.maximum(pp / gg, gg / pp) < 1.25).mean():.2f} |')
    text = '\n'.join(lines)
    print(text, flush=True)
    with open(os.path.join(OUT, 'tables.md'), 'a') as fh:
        fh.write(text + '\n')


def mae(p, g):
    return float(np.abs(p - g).mean())


# ---------------------------------------------------------------- model helpers
def norm(x):
    """(N,H,W,3) 0..1 numpy or tensor -> normalised NCHW tensor on the GPU."""
    x = torch.as_tensor(x, device=DEV)
    return ((x - torch.as_tensor(MEAN, device=DEV)) / torch.as_tensor(STD, device=DEV)).permute(0, 3, 1, 2)


@torch.no_grad()
def infer(model, frames):
    model.eval()
    return model(pixel_values=norm(np.stack([f['img'] for f in frames]))).predicted_depth.float().cpu().numpy()


def floor_scaled(depths):
    """Per-frame floor alignment (bench/floor_align.py); keeps the last good scale, raw if there never was one."""
    al, out, bad = floor_align.FloorAligner('metric'), [], 0
    for d in depths:
        a = al(d)
        bad += al.frac < floor_align.CAM['min_inliers']
        out.append(d if a is None else a)
    return out, bad


# ---------------------------------------------------------------- labels
def build_labels(frames, teacher):
    """Dense (N,H,W) lidar and floor targets (0 = no label) for training."""
    zrow = floor_align.floor_depth_rows(H)
    rowok = (zrow >= floor_align.CAM['z_min']) & (zrow <= floor_align.CAM['z_max'])
    zfloor = np.where(rowok, zrow, 0)[:, None]
    lid, flo = np.zeros((len(frames), H, W), np.float32), np.zeros((len(frames), H, W), np.float32)
    for i, (f, t) in enumerate(zip(frames, teacher)):
        m = np.full((H, W), np.inf)
        np.minimum.at(m, (f['vi'], f['ui']), f['z'])
        lid[i] = np.where(np.isfinite(m), m, 0)
        colmin = np.full(W + 6, np.inf)                # nearest lidar return per column, widened +-3 px (lidar is sparse)
        for s in range(7):
            np.minimum.at(colmin, f['ui'] + s, f['z'])
        free = colmin[3:-3][None, :] >= zfloor         # nothing in this column in front of the floor pixel
        p, _ = floor_align.fit(t, 'metric')
        if p is None:
            continue
        agree = np.abs(p[0] * t / np.maximum(zfloor, 1e-6) - 1) < 0.15
        flo[i] = np.where(rowok[:, None] & free & agree, zfloor, 0)
    return lid, flo


# ---------------------------------------------------------------- training
def augment(img, lid, flo, tea, g):
    """Photometric jitter + horizontal flip only (no crop / scale / rotation: the floor geometry must stay valid)."""
    n = img.shape[0]
    r = lambda lo, hi, *s: torch.empty(n, *s, device=DEV).uniform_(lo, hi, generator=g)
    x = img * r(0.7, 1.3, 1, 1, 1)
    x = (x - x.mean((1, 2, 3), keepdim=True)) * r(0.7, 1.3, 1, 1, 1) + x.mean((1, 2, 3), keepdim=True)
    x = x.clamp(1e-4, 1) ** r(0.7, 1.4, 1, 1, 1)
    x = x * r(0.9, 1.1, 1, 1, 3)
    x = (x + 0.02 * torch.randn(x.shape, device=DEV, generator=g)).clamp(0, 1)
    flip = torch.rand(n, device=DEV, generator=g) < 0.5
    fl = lambda t, dim: torch.where(flip.view(-1, *[1] * (t.dim() - 1)), t.flip(dim), t)
    return fl(x, 2), fl(lid, 2), fl(flo, 2), fl(tea, 2)


def ssi(x):
    x = x.flatten(1)
    x = x - x.median(1, keepdim=True).values
    return x / x.abs().mean(1, keepdim=True).clamp_min(1e-6)


def loss_fn(pred, lid, flo, tea):
    lp = pred.clamp_min(1e-3).log()
    l1 = lambda t: ((lp - t.clamp_min(1e-3).log()).abs() * (t > 0)).sum() / (t > 0).sum().clamp_min(1)
    return l1(lid) + 0.3 * l1(flo) + 0.5 * (ssi(pred) - ssi(tea)).abs().mean()


def train(train_frames, teacher, val_frames=None, steps=1500, patience=100, seed=0, log=None):
    """One step = all training frames with fresh augmentation. With val_frames: early stop on val lidar MAE and
    return (best_step, val depths at best step, train MAE, val MAE). Without: train `steps` steps, return the model."""
    torch.manual_seed(seed)
    g = torch.Generator(device=DEV).manual_seed(seed)
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    for p in model.backbone.parameters():
        p.requires_grad = False
    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=5e-5, weight_decay=0.01)
    scaler = torch.amp.GradScaler()
    lid, flo = build_labels(train_frames, teacher)
    img, lid, flo, tea = (torch.as_tensor(np.stack(a), device=DEV) for a in
                          ([f['img'] for f in train_frames], lid, flo, teacher))
    best = (1e9, 0, None, None)
    for step in range(1, steps + 1):
        model.train()
        model.backbone.eval()
        x, l, f, t = augment(img, lid, flo, tea, g)
        with torch.autocast('cuda', dtype=torch.float16):
            pred = model(pixel_values=norm(x)).predicted_depth
        loss = loss_fn(pred.float(), l, f, t)
        opt.zero_grad()
        scaler.scale(loss).backward()
        scaler.step(opt)
        scaler.update()
        if val_frames is not None and step % 5 == 0:
            vd = infer(model, val_frames)
            v = mae(*gather(val_frames, vd))
            if log is not None:
                log.append((step, loss.item(), mae(*gather(train_frames, infer(model, train_frames))), v))
            if v < best[0]:
                best = (v, step, vd, mae(*gather(train_frames, infer(model, train_frames))))
            elif step - best[1] >= patience:
                break
    if val_frames is None:
        return model
    return best[1], best[2], best[3], best[0]


# ---------------------------------------------------------------- main
def main():
    os.makedirs(OUT, exist_ok=True)
    open(os.path.join(OUT, 'tables.md'), 'w').write('| method | set | bin (m) | n | MAE (m) | AbsRel | d<1.25 |\n|---|---|---|---|---|---|---|\n')
    lab, test = load_lab(), load_test()
    print(f'lab_01: {len(lab)} frames, {sum(len(f["z"]) for f in lab)} lidar points; test: {len(test)} frames', flush=True)

    outdoor = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    indoor = AutoModelForDepthEstimation.from_pretrained(INDOOR).to(DEV)
    raw = {'lab_01': infer(outdoor, lab), 'test4': infer(outdoor, test)}
    ind = {'lab_01': infer(indoor, lab), 'test4': infer(indoor, test)}
    sets = {'lab_01': lab, 'test4': test}
    del indoor

    # honest 2-parameter competitor: the same kind of linear correction, fitted on lab_01 lidar points only
    p_lab, g_lab = gather(lab, raw['lab_01'])
    lin_lab = np.polyfit(p_lab, g_lab, 1)
    print('linear fit on lab_01: d = %.4f*raw + %.3f' % tuple(lin_lab))
    for name, frames in sets.items():
        r = raw[name]
        table('a outdoor raw', name, *gather(frames, r))
        table('b outdoor + Pi linear (fit on test4)', name, *gather(frames, LIN[0] * r + LIN[1]))
        fs, bad = floor_scaled(r)
        table(f'c outdoor + floor ({bad} fits failed)', name, *gather(frames, fs))
        fs, bad = floor_scaled(ind[name])
        table(f'd indoor + floor ({bad} fits failed)', name, *gather(frames, fs))
    table('e outdoor + linear fit on lab_01', 'test4', *gather(test, lin_lab[0] * raw['test4'] + lin_lab[1]))

    # 4-fold CV over frames
    folds = np.array_split(np.random.default_rng(0).permutation(len(lab)), 4)
    cv_ft, cv_lin, best_steps = [None] * len(lab), [None] * len(lab), []
    for k, val_idx in enumerate(folds):
        tr = [i for i in range(len(lab)) if i not in val_idx]
        trf, vaf = [lab[i] for i in tr], [lab[i] for i in val_idx]
        log = []
        step, vd, tr_mae, va_mae = train(trf, raw['lab_01'][tr], vaf, log=log)
        best_steps.append(step)
        print(f'fold {k}: val frames {[f["name"] for f in vaf]}  best step {step}  train MAE {tr_mae:.3f}  val MAE {va_mae:.3f}')
        print('   step/loss/trainMAE/valMAE: ' + '  '.join(f'{s}/{l:.2f}/{a:.2f}/{b:.2f}' for s, l, a, b in log[::10]), flush=True)
        a, b = np.polyfit(*gather(trf, raw['lab_01'][tr]), 1)
        for j, i in enumerate(val_idx):
            cv_ft[i], cv_lin[i] = vd[j], a * raw['lab_01'][i] + b
    table('e outdoor + linear fit on train folds (CV)', 'lab_01', *gather(lab, cv_lin))
    table('f fine-tuned, early-stopped on the val fold (CV, optimistic)', 'lab_01', *gather(lab, cv_ft))

    # the early-stopped number above picked its step on the val fold; this one fixes the step count beforehand
    steps = int(np.median(best_steps))
    print(f'best steps per fold {best_steps} -> final training for {steps} steps')
    cv_fixed = [None] * len(lab)
    for val_idx in folds:
        tr = [i for i in range(len(lab)) if i not in val_idx]
        m = train([lab[i] for i in tr], raw['lab_01'][tr], steps=steps)
        for j, d in zip(val_idx, infer(m, [lab[i] for i in val_idx])):
            cv_fixed[j] = d
        del m
    table(f'g fine-tuned, fixed {steps} steps (CV)', 'lab_01', *gather(lab, cv_fixed))

    model = train(lab, raw['lab_01'], steps=steps)
    torch.save(model.state_dict(), os.path.join(OUT, 'ft.pt'))
    table(f'h fine-tuned on all 11, {steps} steps (TRAIN error)', 'lab_01', *gather(lab, infer(model, lab)))
    ft = infer(model, test)
    table(f'h fine-tuned on all 11, {steps} steps', 'test4', *gather(test, ft))
    table('i fine-tuned + floor', 'test4', *gather(test, floor_scaled(ft)[0]))
    for f, d, r in zip(test, ft, raw['test4']):
        print(f'  {f["name"]}: lidar {f["z"]:.3f}  ft {read(f, d)[0][0]:.3f}  raw {read(f, r)[0][0]:.3f}  '
              f'lin_lab {read(f, lin_lab[0] * r + lin_lab[1])[0][0]:.3f}')


def export():
    import onnxruntime as ort
    from onnxruntime.quantization import QuantType, quantize_dynamic

    class Wrap(torch.nn.Module):
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, pixel_values):
            return self.m(pixel_values=pixel_values).predicted_depth

    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR)
    model.load_state_dict(torch.load(os.path.join(OUT, 'ft.pt'), map_location='cpu'))
    model.eval()
    fp32 = os.path.join(OUT, 'dav2_metric_outdoor_small_ft_fp32.onnx')
    int8 = os.path.join(OUT, 'dav2_metric_outdoor_small_ft_int8.onnx')
    torch.onnx.export(Wrap(model), torch.zeros(1, 3, H, W), fp32, input_names=['pixel_values'],
                      output_names=['predicted_depth'], opset_version=17, dynamo=False)
    quantize_dynamic(fp32, int8, weight_type=QuantType.QUInt8)
    sets = {'lab_01 (TRAIN frames)': load_lab(), 'test4': load_test()}
    res = {}
    for tag, path in (('fp32 onnx', fp32), ('int8 onnx', int8)):
        s = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        for name, frames in sets.items():
            ds = [s.run(None, {'pixel_values': ((f['img'] - MEAN) / STD).transpose(2, 0, 1)[None]})[0].squeeze()
                  for f in frames]
            assert ds[0].shape == (H, W), ds[0].shape
            p, g = gather(frames, ds)
            table(f'fine-tuned {tag}', name, p, g)
            res[tag, name] = mae(p, g)
    for name in sets:
        ratio = res['int8 onnx', name] / res['fp32 onnx', name]
        print(f'{name}: int8 MAE / fp32 MAE = {ratio:.2f}' + ('   <-- int8 more than 10% worse' if ratio > 1.1 else ''))


if __name__ == '__main__':
    if sys.argv[1:] == ['export']:
        export()
    else:
        main()
