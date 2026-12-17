"""Second fine-tune (PLAN_2026-12-17 D4-D7) on the outdoor drive of 2026-12-17, labelled by label_bag.py.

  .venv\\Scripts\\python finetune2.py baseline      un-tuned models on the validation and test runs -> out\\ft2\\tables.md
  .venv\\Scripts\\python finetune2.py train [head]  fine-tune, early stop on the validation run -> out\\ft2\\ft2.pt
                                                    (head = neck frozen too)
  .venv\\Scripts\\python finetune2.py test          best model on the test run + lab_01 + test4 (run ONCE)
  .venv\\Scripts\\python finetune2.py export        fp32 + int8 ONNX, int8 vs fp32 on the test run

Split by run: train 102330 + 102935, validation 103510, test 103246. Helpers come from finetune.py (unchanged).
No floor term (uneven sand, and the IMU was frozen so "level" cannot be checked). No laser-line mask (no line outdoors).
"""
import glob
import os
import sys

import numpy as np
import torch
from transformers import AutoModelForDepthEstimation

import finetune as ft
from finetune import DEV, H, W, FULL_H, FULL_W, OUTDOOR, INDOOR, gather, mae, norm, ssi, table, floor_scaled

ft.OUT = OUT = os.path.join(ft.HERE, 'out', 'ft2')           # table() appends to OUT\tables.md
ft.BINS = [('0.35-1', 0, 1), ('1-2', 1, 2), ('2-4', 2, 4), ('>4', 4, 1e9), ('D6 0.3-2', 0, 2), ('all', 0, 1e9)]
LABELED = os.path.join(ft.HERE, '..', 'data', 'depth_labeled')
TRAIN, VAL, TEST = ['run_20261217_102330', 'run_20261217_102935'], ['run_20261217_103510'], ['run_20261217_103246']
BATCH, EVAL_EVERY, PATIENCE, MAX_STEPS = 12, 25, 400, 4000
SHIFT = 12                                                   # +-40 px of the full frame, in 252-row pixels
CKPT = os.path.join(OUT, 'ft2.pt')


def load_runs(runs):
    frames = []
    for run in runs:
        for f in sorted(glob.glob(os.path.join(LABELED, run, '*.npz'))):
            d = np.load(f)
            if len(d['z']) == 0:
                continue
            frames.append({'name': run[-6:] + '/' + os.path.basename(f)[:-4], 'img': ft.load_img(f[:-4] + '.jpg'),
                           'ui': np.clip((d['u'] * W / FULL_W).astype(int), 0, W - 1),
                           'vi': np.clip((d['v'] * H / FULL_H).astype(int), 0, H - 1), 'z': d['z']})
    return frames


@torch.no_grad()
def infer(model, frames):
    model.eval()
    return np.concatenate([model(pixel_values=norm(np.stack([f['img'] for f in frames[i:i + 32]])))
                           .predicted_depth.float().cpu().numpy() for i in range(0, len(frames), 32)])


def lidar_maps(frames):
    lid = np.zeros((len(frames), H, W), np.float32)
    for i, f in enumerate(frames):
        m = np.full((H, W), np.inf)
        np.minimum.at(m, (f['vi'], f['ui']), f['z'])
        lid[i] = np.where(np.isfinite(m), m, 0)
    return lid


def vshift(x, lid, tea, g):
    """Random vertical shift per sample (edge rows repeated), so the lidar row no longer encodes distance."""
    n = x.shape[0]
    s = torch.randint(-SHIFT, SHIFT + 1, (n, 1), device=DEV, generator=g)
    src = torch.arange(H, device=DEV)[None] - s
    real = ((src >= 0) & (src < H))[:, :, None]
    src, b = src.clamp(0, H - 1), torch.arange(n, device=DEV)[:, None]
    return x[b, src], lid[b, src] * real, tea[b, src]


def baseline():
    open(os.path.join(OUT, 'tables.md'), 'w').write('| method | set | bin (m) | n | MAE (m) | AbsRel | d<1.25 |\n|---|---|---|---|---|---|---|\n')
    tr, sets = load_runs(TRAIN), {'val 103510': load_runs(VAL), 'test 103246': load_runs(TEST)}
    print({k: (len(v), sum(len(f['z']) for f in v)) for k, v in {'train': tr, **sets}.items()}, flush=True)
    outdoor = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    p, g = gather(tr, infer(outdoor, tr))
    scale = float(np.median(g / p))                           # honest 1-parameter competitor, fitted on the train runs only
    print(f'global scale fitted on the train runs: {scale:.4f}; train MAE with it {mae(scale * p, g):.3f}')
    raw = {k: infer(outdoor, v) for k, v in sets.items()}
    del outdoor
    indoor = AutoModelForDepthEstimation.from_pretrained(INDOOR).to(DEV)
    ind = {k: infer(indoor, v) for k, v in sets.items()}
    for k, frames in sets.items():
        table('a outdoor raw', k, *gather(frames, raw[k]))
        fs, bad = floor_scaled(raw[k])
        table(f'c outdoor + floor ({bad}/{len(frames)} fits failed)', k, *gather(frames, fs))
        fs, bad = floor_scaled(ind[k])
        table(f'd indoor + floor ({bad}/{len(frames)} fits failed)', k, *gather(frames, fs))
        table(f'e outdoor x {scale:.4f} (scale fitted on train runs)', k, *gather(frames, scale * raw[k]))


def train(head_only):
    torch.manual_seed(0)
    g = torch.Generator(device=DEV).manual_seed(0)
    tr, va = load_runs(TRAIN), load_runs(VAL)
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    teacher = infer(model, tr)
    for p in list(model.backbone.parameters()) + (list(model.neck.parameters()) if head_only else []):
        p.requires_grad = False
    opt = torch.optim.AdamW([p for p in model.parameters() if p.requires_grad], lr=5e-5, weight_decay=0.01)
    scaler = torch.amp.GradScaler()
    img, lid, tea = (torch.as_tensor(a, device=DEV) for a in (np.stack([f['img'] for f in tr]), lidar_maps(tr), teacher))
    best, step = (1e9, 0, 0), 0
    print(f'train {len(tr)} frames, val {len(va)} frames, head_only={head_only}', flush=True)
    while step < MAX_STEPS:
        for idx in torch.randperm(len(tr), device=DEV, generator=g).split(BATCH):
            step += 1
            model.train()
            model.backbone.eval()
            x, l, _, t = ft.augment(img[idx], lid[idx], lid[idx], tea[idx], g)
            x, l, t = vshift(x, l, t, g)
            with torch.autocast('cuda', dtype=torch.float16):
                pred = model(pixel_values=norm(x)).predicted_depth.float()
            lp = pred.clamp_min(1e-3).log()
            loss = ((lp - l.clamp_min(1e-3).log()).abs() * (l > 0)).sum() / (l > 0).sum().clamp_min(1) \
                + 0.5 * (ssi(pred) - ssi(t)).abs().mean()
            opt.zero_grad()
            scaler.scale(loss).backward()
            scaler.step(opt)
            scaler.update()
            if step % EVAL_EVERY == 0:
                v = mae(*gather(va, infer(model, va)))
                if v < best[0]:
                    best = (v, step, mae(*gather(tr, infer(model, tr))))
                    torch.save(model.state_dict(), CKPT)
                if step % 100 == 0:
                    print(f'step {step}  loss {loss.item():.3f}  val MAE {v:.3f}  best {best[0]:.3f} @ {best[1]}', flush=True)
                if step - best[1] >= PATIENCE:
                    step = MAX_STEPS
                    break
    print(f'best step {best[1]}: val MAE {best[0]:.3f}, train MAE {best[2]:.3f}, val/train {best[0] / best[2]:.2f}'
          f'  (plan: > 1.5 -> rerun with "train head")', flush=True)
    model.load_state_dict(torch.load(CKPT))
    table('f fine-tuned (TRAIN error)', 'train runs', *gather(tr, infer(model, tr)))
    table('f fine-tuned (early-stopped on this run, optimistic)', 'val 103510', *gather(va, infer(model, va)))


def load_ft():
    model = AutoModelForDepthEstimation.from_pretrained(OUTDOOR).to(DEV)
    model.load_state_dict(torch.load(CKPT))
    return model


def test():
    sets = {'test 103246': load_runs(TEST), 'val 103510': load_runs(VAL), 'lab_01 (indoor)': ft.load_lab(),
            'test4 (indoor)': ft.load_test()}
    model = load_ft()
    for k, frames in sets.items():
        d = infer(model, frames)
        table('f fine-tuned raw', k, *gather(frames, d))
        fs, bad = floor_scaled(d)
        table(f'g fine-tuned + floor ({bad}/{len(frames)} fits failed)', k, *gather(frames, fs))


def export():
    import onnxruntime as ort
    from onnxruntime.quantization import QuantType, quantize_dynamic

    class Wrap(torch.nn.Module):
        def __init__(self, m):
            super().__init__()
            self.m = m

        def forward(self, pixel_values):
            return self.m(pixel_values=pixel_values).predicted_depth

    model = load_ft().cpu().eval()
    fp32 = os.path.join(ft.HERE, 'out', 'dav2_metric_outdoor_small_ft2_fp32.onnx')
    int8 = os.path.join(ft.HERE, 'out', 'dav2_metric_outdoor_small_ft2_int8.onnx')
    torch.onnx.export(Wrap(model), torch.zeros(1, 3, H, W), fp32, input_names=['pixel_values'],
                      output_names=['predicted_depth'], opset_version=17, dynamo=False)
    quantize_dynamic(fp32, int8, weight_type=QuantType.QUInt8)
    frames, res = load_runs(TEST), {}
    for tag, path in (('fp32 onnx', fp32), ('int8 onnx', int8)):
        s = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        ds = [s.run(None, {'pixel_values': ((f['img'] - ft.MEAN) / ft.STD).transpose(2, 0, 1)[None]})[0].squeeze()
              for f in frames]
        assert ds[0].shape == (H, W), ds[0].shape
        for name, dd in (('raw', ds), ('+ floor', floor_scaled(ds)[0])):
            p, g = gather(frames, dd)
            table(f'fine-tuned {tag} {name}', 'test 103246', p, g)
            res[tag, name] = mae(p, g)
    for name in ('raw', '+ floor'):
        print(f'{name}: int8 MAE / fp32 MAE = {res["int8 onnx", name] / res["fp32 onnx", name]:.2f} (D6: <= 1.10)')


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    if cmd == 'train':
        train(sys.argv[2:] == ['head'])
    else:
        {'baseline': baseline, 'test': test, 'export': export}[cmd]()
