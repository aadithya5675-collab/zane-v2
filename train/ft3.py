"""Camera-only metric depth (2026-12-17, no lidar in training). Lidar is used ONLY to score.

  .venv\\Scripts\\python ft3.py align     un-tuned models + per-frame ground alignment on every lidar set -> out\\ft3\\tables.md
  .venv\\Scripts\\python ft3.py train     distil into the deploy model, early stop on held-out run 103510 -> out\\ft3\\ft3.pt
  .venv\\Scripts\\python ft3.py test      tuned model on every lidar set
  .venv\\Scripts\\python ft3.py export    fp32 + int8 ONNX, int8 vs fp32, CPU ms per frame

Runs 103246 and 103510 are never trained on. lab_01 is indoor replay in training, so the indoor test is test4 only.
"""
import glob
import os
import sys

import cv2
import numpy as np
import torch
from transformers import AutoModelForDepthEstimation

import finetune as ft
import finetune2 as ft2
from finetune import DEV, H, W, OUTDOOR, INDOOR, gather, norm, table
import ground_align as ga
import floor_align

ft.OUT = OUT = os.path.join(ft.HERE, 'out', 'ft3')
REL = 'depth-anything/Depth-Anything-V2-Small-hf'
MODELS = {'rel': REL, 'outdoor': OUTDOOR, 'indoor': INDOOR}
HELD = ['run_20261217_103246', 'run_20261217_103510']
SEEN = ['run_20261217_102330', 'run_20261217_102935']
UNLAB = ['run_20261217_102035', 'run_20261217_102153', 'run_20261217_102330', 'run_20261217_102749', 'run_20261217_102935']


def sets():
    return {'out held (103246+103510)': ft2.load_runs(HELD), 'out 103510 only': ft2.load_runs(HELD[1:]),
            'out other (102330+102935)': ft2.load_runs(SEEN), 'lab_01': ft.load_lab(), 'test4': ft.load_test()}


def gray(frames):
    return [{**f, 'img': np.repeat(cv2.cvtColor(f['img'], cv2.COLOR_RGB2GRAY)[..., None], 3, 2)} for f in frames]


def aligned(raws, kind, mode):
    """Runtime behaviour: per-frame fit, last good fit kept; frames before the first good fit get the set's median fit."""
    al, out, bad, fits = ga.GroundAligner(kind, mode), [], 0, []
    for r in raws:
        d = al(r)
        bad += not al.last['ok']
        if al.last['ok']:
            fits.append(al.st)
        out.append(d)
    med = np.median(fits, 0) if fits else (1.0, 0.0)
    return [ga.apply(r, kind, *med) if d is None else d for r, d in zip(raws, out)], bad


def old_floor(raws, kind):
    al, out, bad = floor_align.FloorAligner(kind), [], 0
    for r in raws:
        d = al(r)
        bad += al.frac < floor_align.CAM['min_inliers']
        out.append(r if d is None else d)
    return out, bad


def score(method, k, frames, depths, fh=None):
    """One line per method and set: for each range bin  n: MAE / median abs error / median signed relative error / d<1.25."""
    p, g = gather(frames, depths)
    cells = []
    for lo, hi in ((0, 1), (1, 2), (2, 4), (4, 1e9)):
        m = (g >= lo) & (g < hi)
        cells.append('-' if not m.any() else f'{m.sum()}: {np.abs(p[m] - g[m]).mean():.2f} / {np.median(np.abs(p[m] - g[m])):.2f} / '
                     f'{np.median(p[m] / g[m] - 1):+.2f} / {(np.maximum(p[m] / g[m], g[m] / p[m]) < 1.25).mean():.2f}')
    line = f'| {k} | {method} | ' + ' | '.join(cells) + ' |'
    print(line, flush=True)
    with open(os.path.join(OUT, 'tables.md'), 'a') as f:
        f.write(line + '\n')


def unlabeled(runs):
    """Sharp frames of the given runs (blank white frames, Laplacian variance < 30, dropped)."""
    frames = []
    for run in runs:
        for f in sorted(glob.glob(os.path.join(ft.DATA, run, '*.jpg'))):
            if cv2.Laplacian(cv2.imread(f, 0), cv2.CV_64F).var() >= 30:
                frames.append({'name': run[-6:] + '/' + os.path.basename(f)[:-4], 'img': ft.load_img(f)})
    return frames


def align():
    """Step 1: every un-tuned model x colour x alignment on every lidar set, plus a fixed (s, t) per model learnt from the
    ground of today's unlabeled training runs (no lidar) -> calib.json."""
    import json
    open(os.path.join(OUT, 'tables.md'), 'w').write(
        'Cells: n: MAE m / median abs error m / median signed relative error / d<1.25\n\n'
        '| set | method | <1 m | 1-2 m | 2-4 m | >4 m |\n|---|---|---|---|---|---|\n')
    S, U, calib = sets(), unlabeled(UNLAB), {}
    print(len(U), 'unlabeled training frames', flush=True)
    for mname, mid in MODELS.items():
        model = AutoModelForDepthEstimation.from_pretrained(mid).to(DEV)
        kind = 'rel' if mname == 'rel' else 'metric'
        fits = [ga.fit(r, kind) for r in ft2.infer(model, U)]
        st = np.array([(f['s'], f['t']) for f in fits if f['ok']])
        calib[mname] = {'s': float(np.median(st[:, 0])), 't': float(np.median(st[:, 1])), 'frames_ok': len(st), 'frames': len(U),
                        's_p10_p90': np.percentile(st[:, 0], [10, 90]).round(4).tolist(),
                        't_p10_p90': np.percentile(st[:, 1], [10, 90]).round(4).tolist()}
        print(mname, calib[mname], flush=True)
        for col in ('rgb', 'gray'):
            for k, frames in S.items():
                fr = frames if col == 'rgb' else gray(frames)
                raw = ft2.infer(model, fr)
                for mode in ('auto', 'affine', 'scale'):
                    d, bad = aligned(raw, kind, mode)
                    score(f'{mname} {col} + ground {mode} (rejected {bad}/{len(fr)})', k, fr, d)
                d, bad = old_floor(raw, 'relative' if kind == 'rel' else 'metric')
                score(f'{mname} {col} + old floor_align (rejected {bad}/{len(fr)})', k, fr, d)
                if col == 'rgb':
                    score(f'{mname} rgb + fixed s,t from the training runs (no per-frame fit)', k, fr,
                          [ga.apply(r, kind, calib[mname]['s'], calib[mname]['t']) for r in raw])
        del model
    json.dump(calib, open(os.path.join(OUT, 'calib.json'), 'w'), indent=1)


CKPT = os.path.join(OUT, 'ft3.pt')
BASE = OUTDOOR                      # student = the model already on the Pi; its own ground-aligned output is the teacher


def pseudo(model, frames):
    """Dense pseudo-labels with no lidar: the model's own output, ground-aligned per frame. Frames whose fit is weak are dropped.
    Returns kept frames, raw outputs (N,H,W), metric labels (N,H,W) and weights (N,H,W)."""
    raw = ft2.infer(model, frames)
    keep, lab = [], []
    for i, r in enumerate(raw):
        f = ga.fit(r, 'metric')
        if f['ok'] and f['inliers'] >= 0.5 and abs(f['pitch']) < 8 and abs(f['roll']) < 8:
            keep.append(i)
            lab.append(ga.apply(r, 'metric', f['s'], f['t']))
    lab = np.stack(lab).astype(np.float32)
    w = np.where(lab <= 4, 1.0, 0.3).astype(np.float32)          # far range is where the alignment is least sure
    return [frames[i] for i in keep], raw[keep], lab, w


def train():
    torch.manual_seed(0)
    g = torch.Generator(device=DEV).manual_seed(0)
    model = AutoModelForDepthEstimation.from_pretrained(BASE).to(DEV)
    lab01 = [{'name': 'lab/' + f['name'], 'img': f['img']} for f in ft.load_lab()]
    tr, tea, lab, w = pseudo(model, unlabeled(UNLAB) + lab01 * 8)            # indoor replay: lab_01 pictures, no lidar
    va, _, vlab, vw = pseudo(model, unlabeled(HELD[1:]))
    print(f'train {len(tr)} frames ({sum(f["name"].startswith("lab") for f in tr)} indoor replay), val {len(va)} (103510)', flush=True)
    for p in model.backbone.parameters():
        p.requires_grad = False
    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=2e-5, weight_decay=0.01)
    scaler = torch.amp.GradScaler()
    img, tea, lab, w = (torch.as_tensor(a, device=DEV) for a in (np.stack([f['img'] for f in tr]), tea, lab, w))

    def val():
        d = ft2.infer(model, va)
        return float((np.abs(np.log(np.maximum(d, 1e-3) / vlab)) * vw).sum() / vw.sum())

    best, step = (val(), 0), 0
    print(f'step 0  val log-L1 to the pseudo-labels {best[0]:.3f} (un-tuned raw output)', flush=True)
    while step < 3000:
        for idx in torch.randperm(len(tr), device=DEV, generator=g).split(12):
            step += 1
            model.train()
            model.backbone.eval()
            x, l, ww, t = ft.augment(img[idx], lab[idx], w[idx], tea[idx], g)
            x, l, t = ft2.vshift(x, l, t, g)                                 # pitch-like shift; rows shifted in get l = 0
            with torch.autocast('cuda', dtype=torch.float16):
                pred = model(pixel_values=norm(x)).predicted_depth.float()
            ww = ww * (l > 0)
            loss = ((pred.clamp_min(1e-3).log() - l.clamp_min(1e-3).log()).abs() * ww).sum() / ww.sum().clamp_min(1) \
                + 0.5 * (ft.ssi(pred) - ft.ssi(t)).abs().mean()             # keep the original model's shapes
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            if step % 50 == 0:
                v = val()
                if v < best[0]:
                    best = (v, step)
                    torch.save(model.state_dict(), CKPT)
                print(f'step {step}  loss {loss.item():.3f}  val {v:.3f}  best {best[0]:.3f} @ {best[1]}', flush=True)
                if step - best[1] >= 400:
                    return


def load_ft():
    model = AutoModelForDepthEstimation.from_pretrained(BASE).to(DEV)
    model.load_state_dict(torch.load(CKPT, map_location=DEV))
    return model


def test():
    with open(os.path.join(OUT, 'tables.md'), 'a') as f:
        f.write('\nDistilled model (ft3.pt)\n\n| set | method | <1 m | 1-2 m | 2-4 m | >4 m |\n|---|---|---|---|---|---|\n')
    model = load_ft()
    for k, fr in sets().items():
        raw = ft2.infer(model, fr)
        score('distilled raw (no alignment)', k, fr, raw)
        d, bad = aligned(raw, 'metric', 'auto')
        score(f'distilled + ground auto (rejected {bad}/{len(fr)})', k, fr, d)


def export():
    """ft3.py export base|ft|rel  ->  out\\ft3\\<name>_fp32.onnx + _int8.onnx, int8 vs fp32 with ground alignment, CPU ms / frame."""
    import time
    import onnxruntime as ort
    from onnxruntime.quantization import QuantType, quantize_dynamic

    class Wrap(torch.nn.Module):
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, pixel_values):
            return self.m(pixel_values=pixel_values).predicted_depth

    which = sys.argv[2]
    model, name, kind = {'base': lambda: (AutoModelForDepthEstimation.from_pretrained(BASE), 'dav2_metric_outdoor_small', 'metric'),
                         'ft': lambda: (load_ft(), 'dav2_metric_outdoor_small_ft3', 'metric'),
                         'rel': lambda: (AutoModelForDepthEstimation.from_pretrained(REL), 'dav2_small_relative', 'rel')}[which]()
    fp32, int8 = (os.path.join(OUT, f'{name}_{t}.onnx') for t in ('fp32', 'int8'))
    torch.onnx.export(Wrap(model.cpu().eval()), torch.zeros(1, 3, H, W), fp32, input_names=['pixel_values'],
                      output_names=['predicted_depth'], opset_version=17, dynamo=False)
    quantize_dynamic(fp32, int8, weight_type=QuantType.QUInt8)
    with open(os.path.join(OUT, 'tables.md'), 'a') as f:
        f.write(f'\nONNX {name}\n\n| set | method | <1 m | 1-2 m | 2-4 m | >4 m |\n|---|---|---|---|---|---|\n')
    S = sets()
    S.pop('out 103510 only')
    out = {}
    for tag, path in (('fp32', fp32), ('int8', int8)):
        sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        run = lambda f: sess.run(None, {'pixel_values': ((f['img'] - ft.MEAN) / ft.STD).transpose(2, 0, 1)[None]})[0].squeeze()
        for k, fr in S.items():
            raw = [run(f) for f in fr]
            assert raw[0].shape == (H, W), raw[0].shape
            out[tag, k] = np.stack(aligned(raw, kind, 'auto')[0])
            score(f'{name} {tag} onnx + ground auto', k, fr, out[tag, k])
        t0 = time.perf_counter()
        for f in S['test4'] * 5:
            run(f)
        print(f'{tag}: {(time.perf_counter() - t0) / 20 * 1e3:.0f} ms / frame on the laptop CPU', flush=True)
    for k in S:
        a, b = out['fp32', k], out['int8', k]
        near = a < 4
        print(f'{k}: int8 vs fp32 aligned depth, pixels nearer than 4 m: median |diff| {np.median(np.abs(a - b)[near]):.3f} m, '
              f'median relative {np.median((np.abs(a - b) / a)[near]):.3f}, 95th pct relative {np.percentile((np.abs(a - b) / a)[near], 95):.3f}', flush=True)


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    {'align': align, 'train': train, 'test': test, 'export': export}[sys.argv[1]]()
