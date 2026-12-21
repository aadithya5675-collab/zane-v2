"""depth_res_eval (2026-12-22): is the current recipe still accurate at a smaller input (faster on the Pi)?
The current recipe (DAv2 Metric-Outdoor-Small + ground_align 'auto', as ft4.test 'base') run at each input size on
ft4's sets; the output is resized to the 252 x 448 label grid before alignment so every size is scored at the same
pixels with the same aligner. Pi CPU ms (int8, 2 threads, 2026-12-22): 448x252 907, 392x224 640, 336x182 380, 280x154 253.
Cells as ft4: n: median abs error m / d<1.25 / share read >10 % too far.

  .venv\\Scripts\\python depth_res_eval.py [sets ...]     default: val held lab test4 -> out\\depth_opt\\tables.md
"""
import os
import sys

import cv2
import numpy as np
import torch

import finetune as ft
import ft4
import ground_align as ga

OUT = os.path.join(ft.HERE, 'out', 'depth_opt')
SIZES = ((448, 252), (392, 224), (336, 182), (280, 154))


@torch.no_grad()
def infer_at(model, imgs, w, h):
    """imgs (N, 252, 448, 3) float 0..1 -> depth (N, 252, 448) predicted at w x h (cv2 resize, as the Pi does)."""
    out = []
    for im in imgs:
        x = cv2.resize(im, (w, h), interpolation=cv2.INTER_LINEAR) if (w, h) != (ft.W, ft.H) else im
        d = model(pixel_values=ft.norm(x[None])).predicted_depth[0].float().cpu().numpy()
        out.append(cv2.resize(d, (ft.W, ft.H), interpolation=cv2.INTER_LINEAR) if d.shape != (ft.H, ft.W) else d)
    return np.stack(out)


def recipe(frames, raws, seq):
    """ft4.test 'base': ground_align 'auto' fits, emulated per run (ft4.run_seq), fresh fits (no cache)."""
    rng = np.random.default_rng(0)
    F = [{'auto': ga.fit(r, 'metric', 'auto', rng=rng)} for r in raws]
    pick = lambda d: (d['auto']['ok'], d['auto']['s'], d['auto']['t'])
    st = ft4.run_seq(frames, F, pick)[0] if seq else [(pick(d)[1:] if pick(d)[0] else ft4.START) for d in F]
    return [ga.apply(r, 'metric', *s) for r, s in zip(raws, st)]


def main(keys):
    os.makedirs(OUT, exist_ok=True)
    log = open(os.path.join(OUT, 'tables.md'), 'a')

    def say(x):
        print(x, flush=True)
        log.write(x + '\n')

    from transformers import AutoModelForDepthEstimation
    model = AutoModelForDepthEstimation.from_pretrained(ft.OUTDOOR).to(ft.DEV).eval()
    say('\n## depth_res_eval: current recipe at smaller inputs. Cells: n: median abs error m / d<1.25 / share read >10 % too far.'
        '   Columns <1 | 1-2 | 2-4 | >4 m')
    for k in keys:
        if k in ('val', 'held'):
            frames = sum((ft4.load_run(r, img=True) for r in {'val': ft4.VAL, 'held': ft4.HELD}[k]), [])
        else:
            frames = ft.load_lab() if k == 'lab' else ft.load_test()
        imgs = np.stack([f['img'] for f in frames])
        for w, h in SIZES:
            d = recipe(frames, infer_at(model, imgs, w, h), k not in ('lab', 'test4'))
            p, z = ft.gather(frames, d)
            say(f'| {k} | {w}x{h} | ' + ft4.metrics(p, z) + ' |')


if __name__ == '__main__':
    main(sys.argv[1:] or ['val', 'held', 'lab', 'test4'])
