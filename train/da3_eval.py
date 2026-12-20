"""da3_eval (2026-12-20): is Depth Anything 3 a better teacher / student for the rover camera than the current recipe?
Scores, on ft4's exact sets and lidar labels (ft4.py: VAL, HELD = never trained on, lab_01, test4 bricks):
  - the current recipe: DAv2 Metric-Outdoor-Small + ground_align 'auto' (as ft4.test 'base')
  - DA3METRIC-LARGE (teacher candidate, Apache-2.0): metric depth = net output * focal / 300 (depth_anything_3
    utils/alignment.apply_metric_scaling), raw and + ground 'scale' fit
  - DA3-SMALL (Pi student candidate, Apache-2.0): relative depth, + ground 'scale' fit only
Cells as ft4: n: median abs error m / d<1.25 / share read >10 % too far (the unsafe side). Columns <1 | 1-2 | 2-4 | >4 m.

  .venv\\Scripts\\python da3_eval.py [sets ...]        default: val held lab test4 -> out\\da3\\tables.md
"""
import os
import sys

import cv2
import numpy as np
import torch

import finetune as ft
import finetune2 as ft2
import ft4
import ground_align as ga
import label_bag as lb

OUT = os.path.join(ft.HERE, 'out', 'da3')
MODELS = {'DA3METRIC-LARGE': ('depth-anything/DA3METRIC-LARGE', True), 'DA3-SMALL': ('depth-anything/DA3-SMALL', False)}
PROCESS_RES = 504


def frame_paths(key, frames):
    """Full-resolution jpg of each frame (DA3 does its own resize; the DAv2 recipe keeps its 252x448 input)."""
    if key in ('val', 'held'):
        return [os.path.join(lb.DATA, 'depth', ft4.R + f['name'].split('/')[0], f['name'].split('/')[1] + '.jpg')
                for f in frames]
    if key == 'lab':                                                  # ft.DATA = data/depth (as ft.load_lab / load_test)
        return [os.path.join(ft.DATA, 'lab_01', f['name'] + '.jpg') for f in frames]
    return [os.path.join(ft.DATA, 'lidar_points_2026-12-16', f"dvl_{f['name']}.jpg") for f in frames]


def load_frames(key):
    if key in ('val', 'held'):
        return sum((ft4.load_run(r, img=True) for r in {'val': ft4.VAL, 'held': ft4.HELD}[key]), [])
    return ft.load_lab() if key == 'lab' else ft.load_test()


@torch.no_grad()
def run_da3(model, paths, metric):
    """Depth maps at the label grid (H x W). Metric: scaled to metres with the camera focal at DA3's output size."""
    out = []
    for p in paths:
        pred = model.inference([p], process_res=PROCESS_RES)
        d = np.asarray(pred.depth[0], np.float32)                     # (h_o, w_o) at DA3's processed resolution
        if metric:                                                    # as apply_metric_scaling: mean of scaled fx, fy
            f = 0.5 * (ga.CAM['fx'] * d.shape[1] / ga.CAM['full_w'] + ga.CAM['fy'] * d.shape[0] / ga.CAM['full_h'])
            d = d * f / 300.0
        out.append(cv2.resize(d, (ft.W, ft.H), interpolation=cv2.INTER_LINEAR))
    return np.stack(out)


def ground_scale(frames, depths, seq, start):
    """ft4.test's 'ground scale fit': GroundAligner('metric', 'scale'), reset at each run (as ft4.run_seq) or at every
    frame if not seq. start None (relative depth): no output until the first good fit -> NaN, left out of the score."""
    al, res, run = None, [], object()
    for f, x in zip(frames, depths):
        if not seq or f.get('run') != run:
            al, run = ga.GroundAligner('metric', 'scale', start=start), f.get('run')
        d = al(x)
        res.append(np.full_like(x, np.nan) if d is None else d)
    return res


def main(keys):
    os.makedirs(OUT, exist_ok=True)
    log = open(os.path.join(OUT, 'tables.md'), 'a')

    def say(x):
        print(x, flush=True)
        log.write(x + '\n')

    say('\n## da3_eval. Cells: n: median abs error m / d<1.25 / share read >10 % too far.   Columns <1 | 1-2 | 2-4 | >4 m')
    from depth_anything_3.api import DepthAnything3
    from transformers import AutoModelForDepthEstimation
    base_model = AutoModelForDepthEstimation.from_pretrained(ft.OUTDOOR).to(ft.DEV).eval()
    data = {}
    for k in keys:
        frames = load_frames(k)
        raws = ft2.infer(base_model, frames).astype(np.float32)
        seq = k not in ('lab', 'test4')
        F0 = ft4.all_fits(k, frames, raws)                           # ft4's cached fits (same frames, same model)
        pick = lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t'])
        st0 = ft4.run_seq(frames, F0, pick)[0] if seq else [(pick(d)[1:] if pick(d)[0] else ft4.START) for d in F0]
        data[k] = {'frames': frames, 'paths': frame_paths(k, frames), 'seq': seq,
                   'res': {'current recipe (DAv2 metric small + ground auto)':
                           [ga.apply(r, 'metric', *st) for r, st in zip(raws, st0)]}}
        for f in frames:
            f.pop('img', None)
    del base_model
    torch.cuda.empty_cache()
    for name, (repo, metric) in MODELS.items():
        model = DepthAnything3.from_pretrained(repo).to(ft.DEV).eval()
        for k, D in data.items():
            d = run_da3(model, D['paths'], metric)
            if metric:
                D['res'][f'{name} raw (metric)'] = list(d)
            D['res'][f'{name} + ground scale fit'] = ground_scale(D['frames'], d, D['seq'], (1.0, 0.0) if metric else None)
        del model
        torch.cuda.empty_cache()
    for k, D in data.items():
        for tag, d in D['res'].items():
            p, z = ft.gather(D['frames'], d)
            ok = np.isfinite(p)
            cover = '' if ok.all() else f' ({100 * ok.mean():.0f} % of labels scored)'
            say(f'| {k} | {tag}{cover} | ' + ft4.metrics(p[ok], z[ok]) + ' |')
            if k == 'test4':
                say('      ' + '  '.join(f'{a:.2f}->{b:.2f} ({100 * (b / a - 1):+.0f}%)' for a, b in zip(z[ok], p[ok])))


if __name__ == '__main__':
    main(sys.argv[1:] or ['val', 'held', 'lab', 'test4'])
