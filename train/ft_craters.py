"""Fine-tune the rover's depth network (DA3 Small, 336x182, lens baked in) so that it sees craters and low rocks (operator 2026-12-23).
  python train/ft_craters.py --out train/out/craters/depth.pt        (about 2 h; with only the last 4 encoder blocks it never learned the craters)
Material (nothing from the arena):
  data/craters/train   rendered sand scenes, exact depth                                                 train/sand_scenes.py
  data/craters/graft   craters cut into the rover's own photos: real sand, light and camera              train/real_frames.py --graft
  data/craters/decoy   the same cutting, but flat, so that not the cutting is learned as a crater
  data/craters/real    those photos as they are; the untuned network's depth is the answer, so what it already does well stays
Loss: the rover lays the ground of every picture on the known plane itself (ground_align.fit_level takes out scale and shift of 1/z), so
scale and shift are fitted on the bare ground here too and only what is left counts: relative error of 1/z (0.24 m x that = error in
height) and its differences to the neighbours at 1, 2, 4, 8 pixels, which keeps rims and rock edges sharp.
The ground's own tilt (no shift) counts too: with it right the rover need not trust that the camera still sits as it was mounted.
Depth is all it learns (operator 2026-12-23): what is a crater is read off the depth picture (zane_drive/hazard_map.py). The mask of a picture only
says how much a pixel counts. Half of the pictures get shadows drawn over them (shade), the answer stays the same: dark alone is no hole.
Trained as deployed: the last convolution at half size, 1/z enlarged afterwards."""
import argparse
import copy
import os
import queue
import threading
import time

import da3_batch as D
import numpy as np
import torch
import torch.nn.functional as F

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'data', 'craters')
WEIGHT = (1.0, 3.0, 3.0, 0.5, 0.1)                   # per pixel: ground, crater, low obstacle, large thing, nothing there. More for craters
#                                                      and they appear where a dark picture shows nothing (5 % of the pixels are crater)


def shade(x, pose, rng):
    """Shadows over half of the pictures x (N, H, W, 3), in place, as they would lie on level ground: the rover's own with the sun behind it,
    stripes of posts, ropes and people, sun through leaves, patches of the size of a crater. pose: h, pitch, roll, fx, cx, cy of each."""
    u, (H, W), dev = rng.uniform, x.shape[1:3], x.device
    v, w = torch.meshgrid((torch.arange(H, device=dev) + .5) * 864 / H, (torch.arange(W, device=dev) + .5) * 1536 / W, indexing='ij')
    for img, (h, p, r, fx, cx, cy) in zip(x, pose.tolist()):
        if u() < .5:
            continue
        X, Y, p, r = (w - cx) / fx, (v - cy) / fx, np.radians(p), np.radians(r)
        low = np.cos(r) * Y - np.sin(r) * X
        fall = np.sin(p) + low * np.cos(p)
        far = h / fall.clamp_min(.02)
        a, b = far * (np.cos(p) - low * np.sin(p)), -far * (np.cos(r) * X + np.sin(r) * Y)      # ahead and left of the camera, m
        soft, dark, kind = 10 ** u(-2.7, -1.2), torch.zeros_like(a), rng.integers(4)
        step = lambda d: torch.sigmoid(2 * d / soft)
        if kind == 0:
            A, L, half, front = u(-1.2, 1.2), u(.2, 1.6), u(.2, .32), u(0, .15)
            c, s = np.cos(A), np.copysign(max(abs(np.sin(A)), 1e-3), A)
            for half, L in ((half, L), (half * u(.1, .5), L * u(1, 1.8))):                      # the body, and what stands higher on it
                t = torch.stack(((b - half) / s, (b + half) / s))
                dark = torch.maximum(dark, step(t.amax(0).clamp_max(L) - torch.maximum(t.amin(0), (a - front) / c).clamp_min(0)))
        elif kind == 1:
            for _ in range(rng.integers(1, 5)):
                A = u(0, np.pi)
                q, along = a * np.cos(A) + b * np.sin(A) - u(-.5, 2), b * np.cos(A) - a * np.sin(A)
                dark = torch.maximum(dark, step(u(.01, .25) - (q + u(0, .05) * torch.sin(along * u(3, 15))).abs()))
        elif kind == 2:
            n = sum(torch.sin((a * np.cos(k) + b * np.sin(k)) * 6.28 / 10 ** u(-1.1, -.2) + u(0, 6.28)) for k in rng.uniform(0, 6.28, 7))
            dark = step((n - u(-2, 1.5)) * .03)
        else:
            for _ in range(rng.integers(1, 5)):
                x0 = u(.4, 2.)
                da, db, k = a - x0, b - u(-.55, .55) * x0, u(0, 3.14)
                ra, rb = (da * np.cos(k) + db * np.sin(k)) / u(.05, .4), (db * np.cos(k) - da * np.sin(k)) / u(.05, .4)
                th = torch.atan2(rb, ra)
                edge = 1 + .15 * torch.sin(3 * th + u(0, 6.28)) + .1 * torch.sin(5 * th + u(0, 6.28))
                dark = torch.maximum(dark, step((edge - torch.hypot(ra, rb)) * .2))
        light = 1 - dark * (fall > .02) * u(.2, .85)
        img *= light[..., None] ** (1 / 2.2) * (1 + dark[..., None] * torch.tensor(rng.uniform(-.06, .06, 3), device=dev, dtype=x.dtype))
    return x


class Material:
    """Batches (rgb, depth, mask, rendered?) from a background thread; parts = {'train': 8, 'graft': 5, ...} pictures of each."""
    def __init__(self, parts, seed=0):
        self.parts, self.rng, self.dice, self.m = parts, np.random.default_rng(seed), np.random.default_rng(seed + 1), {}
        for p in parts:
            self.m[p] = tuple(np.load(os.path.join(DATA, p, k + '.npy'), mmap_mode='r') for k in ('rgb', 'depth', 'mask', 'cam' if p == 'real' else 'pose'))
        if 'real' in parts:
            run = np.load(os.path.join(DATA, 'real', 'run.npy'))
            self.runs = [np.flatnonzero(run == r) for r in np.unique(run)]
        self.q = queue.Queue(8)
        threading.Thread(target=self._work, daemon=True).start()

    def _work(self):
        while True:
            got = []
            for p, n in self.parts.items():
                if p == 'real':                                  # every run counts the same
                    i = [self.rng.choice(self.runs[self.rng.integers(len(self.runs))]) for _ in range(n)]
                else:
                    i = np.sort(self.rng.choice(len(self.m[p][0]), n, replace=False))
                rgb, z, mask, pose = self.m[p]
                got.append([rgb[i], z[i], mask[i], np.full(n, p == 'train'), np.float32(pose[i])])
            self.q.put([torch.from_numpy(np.concatenate(v)) for v in zip(*got)])

    def next(self, dev, g):
        *got, pose = self.q.get()
        rgb, z, mask, made = (t.to(dev, non_blocking=True) for t in got)
        rgb = shade(rgb.float(), pose, self.dice)
        if torch.rand((), generator=g, device=dev) < .5:         # the lens is symmetric (cx 768 of 1536)
            rgb, z, mask = rgb.flip(2), z.flip(2), mask.flip(2)
        x = rgb
        r = lambda lo, hi, *s: lo + (hi - lo) * torch.rand((len(x), *(s or (1, 1, 1))), generator=g, device=dev)
        x = 255 * (x / 255).clamp_min(1e-4) ** r(.8, 1.25) * r(.75, 1.25) * r(.92, 1.08, 1, 1, 3)
        x = x + torch.randn(x.shape, generator=g, device=dev) * r(0, 2.5)
        return x.clamp(0, 255), z.float(), mask.long(), made


def fit(q, qt, w):
    """Scale and shift that lay q on qt where w counts (relative error; a little pull to shift 0 for pictures with hardly any ground)."""
    a = w / qt.clamp_min(.1) ** 2
    s = lambda v: (a * v).sum((1, 2), keepdim=True)
    n, m, mm, t, mt = s(1.0) + 1e-3 * s(1.0) + 1e-6, s(q), s(q * q), s(qt), s(q * qt)
    k = ((n * mt - m * t) / (n * mm - m * m).clamp_min(1e-9)).clamp_min(1e-3)      # never negative: near and far swapped is no fit
    return k, (t - k * m) / n


def loss(z, zt, mask, made):
    q = F.interpolate(1 / z[:, None], zt.shape[1:], mode='bilinear', align_corners=False)[:, 0]
    there = zt > 0
    qt = torch.where(there, 1 / zt.clamp_min(.05), 0.)
    ground = (there & (mask == 0) & (zt < 4)).float()
    q = q / q.detach().mean((1, 2), keepdim=True)
    s, t = fit(q, qt, ground)
    e = (s * q + t - qt) / (qt + .15)
    e = torch.where(there, e, (e - .8).clamp_min(0))             # sky and beyond 8.5 m: only 'nearer than 8 m' is wrong
    w = z.new_tensor(WEIGHT)[torch.where(there, mask, 4)]
    e = e.clamp(-3, 3)
    level = (w * e.abs()).sum() / w.sum()
    edge = 0.
    for k in (1, 2, 4, 8):
        for d in (1, 2):
            a, b = e.narrow(d, k, e.shape[d] - k), e.narrow(d, 0, e.shape[d] - k)
            v = torch.minimum(w.narrow(d, k, e.shape[d] - k), w.narrow(d, 0, e.shape[d] - k))
            edge = edge + (v * (a - b).abs()).sum() / v.sum() / 8
    # the ground's own tilt; the photos are only known to be about level (the rover rocks by 1-2 deg)
    s0 = (ground * q * qt).sum((1, 2), keepdim=True) / (ground * q * q).sum((1, 2), keepdim=True).clamp_min(1e-9)
    g = ground * torch.where(made, .3, .1)[:, None, None]
    tilt = (g * ((s0 * q - qt) / (qt + .15)).abs()).sum() / ground.sum().clamp_min(1)
    return level + .5 * edge + tilt, level.detach(), edge.detach(), tilt.detach()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--steps', type=int, default=40000)
    ap.add_argument('--blocks', type=int, default=12, help='last encoder blocks trained too: the last at 0.3 of the rate, each one before it at 0.85 of the next')
    ap.add_argument('--lr', type=float, default=2e-4)
    ap.add_argument('--parts', default='train=8,graft=4,decoy=1,real=3')
    ap.add_argument('--start')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    dev = 'cuda'
    torch.manual_seed(a.seed)
    model = D.load(a.start, half=True).train()
    for p in model.parameters():
        p.requires_grad_(False)
    head = [p for m in (model.h, model.depth) for p in m.parameters()]
    blocks = list(model.b.blocks)[::-1][:a.blocks]
    body = [p for b in blocks for p in b.parameters()]
    for p in head + body:
        p.requires_grad_(True)
    opt = torch.optim.AdamW([dict(params=head, lr=a.lr)] + [dict(params=list(b.parameters()), lr=a.lr * .3 * .85 ** k) for k, b in enumerate(blocks)], weight_decay=.01)
    rate = torch.optim.lr_scheduler.LambdaLR(opt, lambda i: min(1, (i + 1) / 200) * (.02 + .98 * .5 * (1 + np.cos(np.pi * min(1, i / a.steps)))))
    mean = copy.deepcopy(model).eval()                       # running average of the weights: what is kept
    keep = [(m, p) for m, p in zip(mean.parameters(), model.parameters()) if p.requires_grad]
    M, g = Material({k: int(v) for k, v in (x.split('=') for x in a.parts.split(','))}, a.seed), torch.Generator(dev).manual_seed(a.seed)
    os.makedirs(os.path.dirname(a.out), exist_ok=True)
    t0, log = time.time(), []
    print(f'{sum(p.numel() for p in head) / 1e6:.1f} M decoder + {sum(p.numel() for p in body) / 1e6:.1f} M encoder weights trained', flush=True)
    i = lost = 0
    while i < a.steps:
        try:
            rgb, z, mask, made = M.next(dev, g)
            with torch.autocast(dev, torch.bfloat16):
                out = model(D.norm(rgb))
            total, *part = loss(out, z, mask, made)
            opt.zero_grad(set_to_none=True)
            total.backward()
            torch.nn.utils.clip_grad_norm_(head + body, 1.0)
            opt.step(), rate.step()
            with torch.no_grad():
                k = min(.999, (i + 1) / (i + 21))
                for m, p in keep:
                    m.lerp_(p, 1 - k)
            log.append(torch.stack(part))
        except (torch.OutOfMemoryError, torch.AcceleratorError) as e:        # another program took the card's memory for a moment (2026-12-23)
            lost += 1
            if 'out of memory' not in str(e) or lost > 30:       # it does not get over it by itself: start again from the last model saved
                raise
            print(f'{i}: no memory on the card, going on in 10 s', flush=True)
            opt.zero_grad(set_to_none=True)
            time.sleep(10)
            continue
        i, lost = i + 1, 0
        if i % min(250, a.steps // 4) == 0 or i == a.steps:
            v = torch.stack(log or [torch.zeros(3)]).mean(0).tolist()
            print(f'{i:5d}  level {v[0]:.4f}  edges {v[1]:.4f}  tilt {v[2]:.4f}  {i / (time.time() - t0):.1f} steps/s  {torch.cuda.max_memory_allocated() / 2**30:.1f} GB', flush=True)
            log = []
            torch.save(mean.state_dict(), a.out)


if __name__ == '__main__':
    main()
