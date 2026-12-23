import argparse
import glob
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F

CACHE = Path(__file__).resolve().parents[1] / 'data' / 'craters'        # git-ignored


def lift(ground):
    """How much the rover brightens a picture whose ground has this median grey level (cam_detect.brighten)."""
    return min(max(80/max(ground, 1.), 1.), 10.)


class SandScenes:
    S = 0.0075
    MODES, DUSK = {'sunny': .35, 'overcast': .30, 'dusk': .25, 'indoor': .10}, (5, 60)          # DUSK: grey level the ground is left at
    NX, NY = 1135, 961

    def __init__(self, tex_dir, device='cuda', H=182, W=336, ss=2,
                 split='train', seed=0, bg_glob=None, top=0):         # top: only the picture's rows from there on
        if split not in ('train', 'val'):
            raise ValueError("split must be train or val")
        self.device = torch.device(device)
        self.H, self.W, self.ss, self.split = H-top, W, ss, split
        self.fine = W/336                                     # blur and noise below are given for a picture 336 pixels wide
        self.low, self.grain = int(H*.6)-top, None           # rows from there on: surely ground
        self.rng = np.random.default_rng(seed)
        self.gen = torch.Generator(device=self.device).manual_seed(seed)
        self.u, self.i = self.rng.uniform, self.rng.integers
        self.bg = sorted(glob.glob(bg_glob, recursive=True)) if bg_glob else []
        self.X = self.arange(self.NX)[None, :] * self.S
        self.Y = self.arange(self.NY)[:, None] * self.S - 3.6
        self.tex = self._textures(Path(tex_dir))
        self.pixels = []
        for k in (ss, 1):
            v = (self.arange(H * k) + .5)[top*k:] * (864 / (H * k))
            u = (self.arange(W * k) + .5) * (1536 / (W * k))
            self.pixels.append(torch.meshgrid(v, u, indexing='ij'))

    def t(self, x):
        return torch.as_tensor(x, device=self.device, dtype=torch.float32)

    def arange(self, n):
        return torch.arange(n, device=self.device, dtype=torch.float32)

    def randn(self, *shape):
        return torch.randn(shape, generator=self.gen, device=self.device)

    def _textures(self, root):
        cache = CACHE / f'sand_tex_{self.split}.npz'
        if cache.exists():
            return self.t(np.load(cache)['t'].astype(np.float32)/255*3.5).permute(0, 3, 1, 2).contiguous()
        regions = sorted(p for p in root.iterdir() if p.is_dir())
        photos = [[f for f in p.rglob('*') if f.suffix.lower() in
                   ('.jpg', '.jpeg', '.png')] for p in regions]
        photos = [p for p in photos if p]
        if len(photos) < 2:
            raise ValueError("Need at least two region folders containing photos")
        files = photos[-1] if self.split == 'val' else sum(photos[:-1], [])
        self.rng.shuffle(files)
        out = []
        for f in files:
            im = cv2.imread(str(f))
            if im is None:
                continue
            h, w = im.shape[:2]
            s = min(h, w)
            y, x = self.i(h - s + 1), self.i(w - s + 1)
            im = cv2.resize(im[y:y+s, x:x+s], (512, 512),
                            interpolation=cv2.INTER_AREA)
            im = (im[:, :, ::-1].astype(np.float32) / 255) ** 2.2
            low = cv2.resize(im, (32, 32), interpolation=cv2.INTER_AREA)
            low = cv2.GaussianBlur(low, (0, 0), 3)
            im = (im + .008) / (cv2.resize(low, (512, 512)) + .008)
            out.append((im.clip(.15, 3.5)/3.5*255).round().astype(np.uint8))
            if len(out) == (40 if self.split == 'val' else 160):
                break
        if not out:
            raise ValueError("No readable sand photos in selected split")
        CACHE.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(cache, t=np.stack(out))
        return self._textures(root)

    def _noise(self, wavelength):
        h = max(2, round(7.2 / wavelength) + 1)
        w = max(2, round(8.5 / wavelength) + 1)
        return F.interpolate(self.randn(1, 1, h, w), (self.NY, self.NX),
                             mode='bicubic', align_corners=True)[0, 0]

    def _window(self, x, y, rx, ry=None):
        ry = rx if ry is None else ry
        a = slice(max(0, int((x-rx)/self.S)), min(self.NX, int((x+rx)/self.S)+2))
        b = slice(max(0, int((y+3.6-ry)/self.S)),
                  min(self.NY, int((y+3.6+ry)/self.S)+2))
        return (b, a), self.X[:, a] - x, self.Y[b] - y

    @staticmethod
    def _rotate(x, y, a):
        c, s = math.cos(a), math.sin(a)
        return c*x + s*y, c*y - s*x

    def _ground(self):
        u = self.u
        rough = u(.1, 1.6)
        a = u(0, 6.283)
        G = (self.X*math.cos(a) + self.Y*math.sin(a))*math.tan(u(0, .05236))
        for w, amp in zip((3, 1, .3, .13, .06, .03), (.03, .015, .008, .006, .003, .0015)):
            G.add_(self._noise(w), alpha=rough*amp)
        G = G - G[480, 0]
        for _ in range(self.i(41) if u() < .75 else 0):
            q, x, y = self._window(u(.25, 5), u(-2, 2), .18)
            x, y = self._rotate(x, y, u(0, 6.283))
            r = ((x/.135)**2 + (y/.05)**2).sqrt()
            G[q] += u(.005, .04)*(.18*torch.exp(-45*(r-1)**2)
                                   - (1-r**4).clamp_min(0))
        for _ in range(self.i(4) if u() < .7 else 0):
            slope, off, gap = u(-.55, .55), u(-1.5, 1.5), u(.18, .42)
            width, deep = u(.03, .06), u(.005, .03)
            track = off + slope*self.X + .07*torch.sin(self.X*u(1, 4))
            for side in (-1, 1):
                d = self.Y - track - side*gap
                cleat = .8 + .2*torch.cos(115*self.X + 45*d.abs())
                G -= deep*cleat*(1-(d/width)**4).clamp_min(0)
        return G

    def _carve(self, G, Z, M, meta, x, y, w, depth=None):
        """One crater, w m wide, at (x, y): changes Z and M in place."""
        u = self.u
        families = ('flat', 'double') if self.split == 'val' else ('bowl', 'cone', 'asymmetric')
        depth = depth or u(.04, min(.20, .42*w))
        rim = u(.005, .06) if u() < .5 else 0.
        meta['craters'].append((x, y, w, depth, rim))
        q, a, b = self._window(x, y, w)
        a, b = self._rotate(a, b, u(0, 6.283))
        a, b = a/(w*.5), b/(w*.5*u(.7, 1))
        theta = torch.atan2(b, a)
        radius = 1 + sum(u(.015, .05)*torch.sin(k*theta+u(0, 6.283))
                         for k in (3, 5, 8))
        r = (a*a+b*b).sqrt()/radius
        family = self.rng.choice(families)
        if family == 'double':
            r = torch.minimum(((a-.32)**2+b*b).sqrt(),
                              ((a+.32)**2+b*b).sqrt())/(.76*radius)
        if family == 'flat':
            profile = ((1-r)*min(5., .866*w/depth)).clamp(0, 1)
        elif family == 'cone':
            profile = (1.02-(r*r+.0004).sqrt()).clamp_min(0)
        elif family == 'asymmetric':
            profile = (1-r*r).clamp_min(0)*(1+.45*a).clamp(.35, 1.5)
        else:
            profile = (1-r*r).clamp_min(0)
        lumps = F.interpolate(self.randn(1, 1, 10, 10), r.shape,
                              mode='bicubic', align_corners=True)[0, 0]
        cut = depth*profile*(1+.075*lumps).clamp(.65, 1.3)
        edge = rim*torch.exp(-35*(r-1.13)**2)*(1+.16*lumps)
        if u() < .4:
            edge += u(.01, .045)*torch.exp(-5*((a-1.27)**2+b*b))
        if u() < .5:                        # dug by hand: clods of 2-6 cm round it
            n = F.interpolate(self.randn(1, 1, *(max(4, int(2*w/u(.03, .06))),)*2), r.shape, mode='bicubic', align_corners=True)[0, 0]
            edge += u(.004, .022)*n.clamp_min(-.3)*torch.exp(-((r-1.25)/u(.15, .5))**2)
        inside = r < 1
        Z[q] = torch.where(inside, G[q]-cut, Z[q]+edge)
        M[q].masked_fill_(inside, 1)

    def _scene(self, kind):
        u, i = self.u, self.i
        h = u(.20, .28)
        p = u()
        pitch = u(-2, 3) if p < .45 else u(20, 26) if p < .65 else u(-3, 28)
        roll = u(-6, -3) if u() < .6 else u(-7, 7)
        meta = dict(h=h, pitch=pitch, roll=roll, fx=982*u(.985, 1.015),
                    cx=768+u(-8, 8), cy=452+u(-8, 8), craters=[], rocks=[],
                    kind=kind)
        G = self._ground()
        Z, M = G.clone(), torch.zeros_like(G)
        # Material codes: sand, crater, stone, concrete, brick, post, mound, wall, tarp.
        def put(q, mask, top, code):
            take = mask & (top > Z[q])
            Z[q] = torch.where(take, top, Z[q])
            M[q].masked_fill_(take, code)

        if kind != 'plain':
            for _ in range(i(4)):
                x, y, r = u(.8, 5.5), u(-2, 2), u(.15, .75)
                height = u(.04, min(.5, .69*r))
                q, a, b = self._window(x, y, r)
                d = (a*a+b*b).sqrt()/r
                tarp = u() < .22
                shape = (1-d).clamp_min(0)
                if tarp:
                    shape *= 1 + .045*torch.sin(38*a + 3*torch.sin(12*b))
                put(q, d < 1, G[q]+height*shape, 8 if tarp else 6)

        if kind == 'crater':
            for _ in range(i(1, 4)):
                x = u(.6, 2) if u() < .77 else u(.45, 3.5)
                self._carve(G, Z, M, meta, x, u(-.49, .49)*x, u(.20, .65))

        count = i(1, 9) if kind == 'rocks' else i(1, 5) if (
            kind == 'crater' and u() < .45) else 0
        row = count > 2 and u() < .28
        yaw, base = u(0, math.pi), u(.7, 2.4)
        for n in range(count):
            x = base if row else u(.38, 3.8)
            y = (n-(count-1)/2)*.215 if row else u(-.53, .53)*x
            code = 4 if row else int(self.rng.choice([2, 3, 4, 5], p=[.5,.2,.18,.12]))
            r, height = u(.025, .225), u(.03, .4)
            angle = math.pi/2 if row else u(0, math.pi)
            if code == 5:
                r, height = u(.025, .06), u(.25, 1)
            if code in (3, 4):
                r, half, height = (.1, .05, .07) if code == 4 else (
                    .2 if u() < .6 else .1, .1, .2)
                height *= u(.45, 1)
            q, a, b = self._window(x, y, 1.6*r)
            a, b = self._rotate(a, b, angle)
            d = (a*a+b*b).sqrt()/r
            top = G[round((y+3.6)/self.S), round(x/self.S)] + height
            if code == 2:
                d = ((a/r)**2+(b/(r*u(.55, 1)))**2).sqrt()
                d *= 1+.11*torch.sin(5*torch.atan2(b, a)+u(0, 6.28))
                shape = (1-d**u(1.4, 3)).clamp_min(0)**u(.32, .85)
                if u() < .5:
                    shape = torch.minimum(shape, .85+.22*a/r-.17*b/r)
                top = top-height+height*shape
            elif code in (3, 4):
                d = torch.maximum(a.abs()/r, b.abs()/half)
            put(q, d <= 1, top, code)
            meta['rocks'].append((x, y, r, height))

        if kind != 'plain' or u() < .25:
            for n in range(i(4)):
                a = yaw + n*math.pi/2
                d = self.X*math.cos(a)+self.Y*math.sin(a)-u(1.5, 7)
                put((slice(None), slice(None)), d.abs() < .075,
                    G+u(.4, 1.5), 7)
        return G, Z, M, meta

    def _sample(self, field, x, y, mode='bilinear'):
        grid = torch.stack((x*(2/((self.NX-1)*self.S))-1, y/3.6), -1)
        return F.grid_sample(field.reshape(1, -1, self.NY, self.NX),
                             grid.reshape(1, 1, -1, 2), mode=mode,
                             padding_mode='border', align_corners=True
                             )[0, :, 0].reshape(-1, *x.shape)

    def _trace(self, Z, m, pixels, coarse, floor):
        v, u = pixels
        a, b = (u-m['cx'])/m['fx'], (v-m['cy'])/m['fx']
        right, down = self._rotate(a, b, math.radians(m['roll']))
        p = math.radians(m['pitch'])
        dx = math.cos(p)-down*math.sin(p)
        dy, dz = -right, -math.sin(p)-down*math.cos(p)
        x0, y0 = m.get('x0', 0.), m.get('y0', 0.)            # another place in the scene than its origin (pair)
        dx, dy = self._rotate(dx, dy, -m.get('yaw', 0.))
        shape = dx.shape
        dx, dy, dz = [z.flatten() for z in (dx, dy, dz)]
        h, results = m['h'], []
        # A max-pooled bound rejects whole intervals before fine marching.
        step = .06
        ts = (self.arange(200)+.5)*step
        fine = (self.arange(12)+1)*.005
        for start in range(0, dx.numel(), 32768):
            sl = slice(start, start+32768)
            X, Y, D = dx[sl], dy[sl], dz[sl]
            x, y = x0+X[:, None]*ts, y0+Y[:, None]*ts
            ix = (x/.06).round().long().clamp_(0, coarse.shape[1]-1)
            iy = ((y+3.6)/.06).round().long().clamp_(0, coarse.shape[0]-1)
            ok = (x < 8.54) & (y.abs() < 3.65)
            zz = h+D[:, None]*ts
            # nothing after the first interval that is surely under the surface can be the first hit (this is most of them)
            under = ok & (zz+.03*D[:, None].abs() < floor[iy, ix])
            stop = torch.where(under.any(1), under.int().argmax(1), len(ts))
            ok &= zz-.03*D[:, None].abs() <= coarse[iy, ix]
            ok &= torch.arange(len(ts), device=self.device) <= stop[:, None]
            ids, bins = ok.nonzero(as_tuple=True)
            best = torch.full_like(X, float('inf'))
            for j in range(0, ids.numel(), 65536):
                k = ids[j:j+65536]
                t = bins[j:j+65536, None]*step+fine
                xx, yy = x0+X[k, None]*t, y0+Y[k, None]*t
                hit = (xx <= 8.5) & (yy.abs() <= 3.6)
                hit &= h+D[k, None]*t <= self._sample(Z, xx, yy)[0]
                first = t.masked_fill(~hit, float('inf')).amin(1)
                best.scatter_reduce_(0, k, first, reduce='amin')
            valid = best.isfinite()
            hi = best.masked_fill(~valid, 0)
            lo = hi-.005
            for _ in range(8):
                t = (lo+hi)*.5
                hit = h+D*t <= self._sample(Z, x0+X*t, y0+Y*t)[0]
                hi, lo = torch.where(hit, t, hi), torch.where(hit, lo, t)
            results.append(hi.masked_fill(~valid, float('inf')))
        depth = torch.cat(results).reshape(shape)
        t = depth.nan_to_num(posinf=0)
        return depth, x0+dx.reshape(shape)*t, y0+dy.reshape(shape)*t, h+dz.reshape(shape)*t

    def _surface(self, G, Z, M, m):
        coarse = F.max_pool2d(Z[None, None], 25, 8, 12)[0, 0]
        floor = -F.max_pool2d(-Z[None, None], 25, 8, 12)[0, 0]
        d, x, y, z = self._trace(Z, m, self.pixels[0], coarse, floor)
        if self.ss == 1:
            dc, xc, yc, zc = d, x, y, z
        elif self.ss % 2:
            s = slice(self.ss//2, None, self.ss)
            dc, xc, yc, zc = [a[s, s] for a in (d, x, y, z)]
        else:
            dc, xc, yc, zc = self._trace(Z, m, self.pixels[1], coarse, floor)
        tag = self._sample(M, xc, yc, 'nearest')[0]
        hag = (zc-self._sample(G, xc, yc)[0]).masked_fill(~dc.isfinite(), float('nan'))
        mask = torch.zeros_like(dc, dtype=torch.uint8)
        mask[tag == 1] = 1
        mask[(tag >= 2) & (tag <= 5)] = 2
        mask[((tag == 6) & (hag > .15)) | (tag >= 7)] = 3
        mask[~dc.isfinite()] = 4
        gy, gx = torch.gradient(Z, spacing=self.S)
        normal = self._sample(torch.stack((-gx, -gy, torch.ones_like(Z))), x, y)
        normal = F.normalize(normal, dim=0)
        ao = torch.zeros_like(x)
        for a in np.arange(8)*math.pi/4:
            horizon = torch.zeros_like(x)
            for r in (.025, .065, .15, .35, .8):
                zz = self._sample(Z, x+r*math.cos(a), y+r*math.sin(a))[0]
                horizon = torch.maximum(horizon, (zz-z)/r)
            ao += torch.atan(horizon)
        ao = torch.exp(-ao*.095)
        return (dc, hag, mask), (d, x, y, z, self._sample(M, x, y, 'nearest')[0],
                                 normal, ao)

    def _material(self, x, y, z, tag, normal):
        u = self.u
        steep = normal[2] < .65
        a = torch.where(steep, torch.where(normal[0].abs() > normal[1].abs(), y, x), x)
        b = torch.where(steep, z, y)
        def tile():
            p, q = self._rotate(a, b, u(0, 6.283))
            scale = u(.15, .6)
            grid = torch.stack((p, q), -1)*(2/scale)+self.t(u(-1, 1, 2))
            tex = self.tex[self.i(len(self.tex))][None]
            return F.grid_sample(tex, grid[None], padding_mode='reflection',
                                 align_corners=False)[0]
        mix = torch.sigmoid(self._sample(self._noise(.27), x, y)[0]*2)
        grain = torch.lerp(tile(), tile(), mix)
        grain = grain**u(1, 2.4)                                             # own pictures: contrast of 4-8 % at 2-6 pixels
        colors = [[.42,.39,.34], [.72,.53,.31], [.4,.25,.14],
                  [.58,.29,.16], [.18,.135,.095], [.75,.66,.48]]
        sand = self.t(colors[self.i(len(colors))])[:, None, None]*u(.65, 1.15)
        damp = self._sample(self._noise(u(.18, .8)), x, y)[0]
        gain = 1-u(.05, .55)*torch.sigmoid(4*damp-3)
        gain *= torch.where(tag == 1, float(self.rng.choice([u(.6,.95), 1., u(1.05,1.5)])), 1.)
        for _ in range(self.i(2, 10)):
            cx = u(.35, 3.8)
            r = ((x-cx)/u(.1,.33))**2+((y-u(-.55,.55)*cx)/u(.09,.3))**2
            gain += u(-.4,.4)*torch.sigmoid((1-r)*u(3, 15))
        post = [[.85,.85,.8], [.95,.2,.025], [.28,.29,.3]][self.i(3)]
        tarp = [[.035,.15,.55], [.04,.24,.12], [.55,.58,.6]][self.i(3)]
        palette = self.t([[0,0,0], [0,0,0], [.27,.24,.21], [.48,.47,.44],
                          [.58,.19,.08], post, [0,0,0], [.44,.42,.38], tarp])
        obj = palette[tag.long()].permute(2, 0, 1)
        mortar = ((z % .2) < .009) | (((a+.2*torch.floor(z/.2)) % .4) < .009)
        obj = torch.where((tag == 7) & mortar, obj*.55, obj)
        is_sand = (tag <= 1) | (tag == 6)
        color = torch.where(is_sand, sand*gain.clamp(.18, 1.8)*grain,
                            obj*(1+(grain-1)*torch.where(tag == 5, .08, .36)))
        for _ in range(self.i(3)):
            speck = torch.sigmoid((self._sample(self._noise(u(.012, .035)), x, y)[0]-u(1., 2.))*9)*is_sand
            color = color*(1+(float(self.rng.choice([u(.2, .6), u(1.4, 2.6)]))-1)*speck)
        gy, gx = torch.gradient(grain.mean(0))
        bump = torch.stack((gy, gx, torch.zeros_like(x)))*u(.12, .55)
        return color, F.normalize(normal+bump, dim=0)

    def _sky(self, shape):
        h, w = shape
        if self.bg:
            im = cv2.imread(self.bg[self.i(len(self.bg))])
            if im is not None:
                im = cv2.resize(im[:max(1, im.shape[0]//2)], (w, h))
                im = cv2.GaussianBlur(im, (0, 0), self.u(.6, 4))
                return (self.t(im[:, :, ::-1].copy()).permute(2, 0, 1)/255)**2.2
        top = self.t([self.u(.2,.65), self.u(.45,.8), 1.])[:, None, None]
        return torch.lerp(top, torch.ones_like(top), (self.arange(h)[:, None]/h)**.7)

    def _render(self, Z, surface):
        d, x, y, z, tag, normal, ao = surface
        u = self.u
        mode = str(self.rng.choice(list(self.MODES), p=list(self.MODES.values())))
        color, n = self._material(x, y, z, tag, normal)
        ambient = dict(sunny=.31, overcast=1., dusk=.12, indoor=.28)[mode]
        light = ambient*ao*(.58+.42*n[2].clamp_min(0))
        light = light[None]*self.t([.91,.96,1.])[:, None, None]
        if mode == 'sunny':
            a, e = u(0, 6.283), math.radians(u(4, 80))
            ca, sa = math.cos(a), math.sin(a)
            sun = self.t([ca*math.cos(e), sa*math.cos(e), math.sin(e)])
            diffuse = (n*sun[:, None, None]).sum(0).clamp_min(0)
            shadow = torch.ones_like(x)
            for r in np.geomspace(.014, min(9., 1.9/math.tan(e)), 72):
                xx, yy = x+r*ca, y+r*sa
                delta = z+.003+r*math.tan(e)-self._sample(Z, xx, yy)[0]
                inside = (xx >= 0) & (xx <= 8.5) & (yy.abs() <= 3.6)
                vis = (.5+delta/(.005+.012*r)).clamp(0, 1)
                shadow = torch.minimum(shadow, torch.where(inside, vis, 1.))
            light += self.t([1.,.91,.76])[:,None,None]*diffuse*shadow*u(1.1, 2.6)
        elif mode == 'indoor' or (mode == 'dusk' and u() < .65):
            for _ in range(self.i(1, 4) if mode == 'indoor' else 1):
                L = torch.stack((u(-.5, 3)-x, u(.6, 2)*self.rng.choice([-1,1])-y,
                                 u(.45, 2.5)-z))
                power = u(1., 5.) if mode == 'indoor' else u(.15, .85)
                cosine = (n*F.normalize(L, dim=0)).sum(0).clamp_min(0)
                light += self.t([1.,.84,.64])[:,None,None]*power*cosine/(.3+L.square().sum(0))
        if u() < .35:
            for _ in range(self.i(1, 5)):
                a, b = self._rotate(x-u(.35, 3.5), y-u(-1, 1), u(0, 6.28))
                r = (a/u(.08,.38))**2+(b/u(.08,.38))**2 if u() < .6 else (
                    a/u(.03,.26))**2
                light *= 1-u(.25,.85)*torch.sigmoid((1-r)*u(2, 35))
        rgb = color*light
        if mode in ('dusk','overcast') and u() < .4:
            angle = u(0, 6.28)
            plane = .27+math.tan(math.radians(u(-5,5)))*(x*math.cos(angle)+y*math.sin(angle))
            line = torch.exp(-((z-plane)/(.005+.003*d))**2)*(normal[2] < .65)
            rgb += self.t([3.,.035,.015])[:,None,None]*line*u(1, 5)
        sky = self._sky(x.shape)*(.04*10**u(-.6, 1.8) if mode == 'dusk' else u(.7, 4.))      # dusk: up to 100x the ground
        rgb = torch.where(d.isfinite()[None], rgb, sky)
        return self._sensor(rgb, mode), mode

    @torch.no_grad()
    def graft(self, photo, z, ground, cam, decoy=False, step=None):
        """Craters cut into a photo of bare ground: real sand, light and camera, exact depth.
        photo (2H, 2W, 3) uint8 as the camera gave it; z (H, W) its depth in m with level ground on the plane (0 = nothing); ground (H, W)
        bool: bare; cam: h, pitch, roll, fx, cx, cy. -> (rgb, depth, mask, [(x, y, width, depth, rim)]), or None when no spot is free.
        decoy: the same moved sand and noise, darker or lighter, but flat: so that not the cutting itself is learned as a crater.
        step: a camera a little further on (x0, y0, yaw, pitch, roll, h): what it sees of the same sand, the photo is then the earlier picture of a pair
        -> (rgb from there, depth, mask with 5 = unknown, rgb of the photo's own place)."""
        u, H, W = self.u, self.H, self.W
        m = dict(cam, craters=[], rocks=[])
        G = torch.zeros(self.NY, self.NX, device=self.device)
        Z, M = G.clone(), torch.zeros_like(G)
        p, r = math.radians(m['pitch']), math.radians(m['roll'])

        def pixel(x, y, z=0.):                              # point (rover frame) -> full-size pixel
            down, f = (m['h']-z)*math.cos(p)-x*math.sin(p), x*math.cos(p)+(m['h']-z)*math.sin(p)
            a, b = -y/f, down/f
            return (a*math.cos(r)-b*math.sin(r))*m['fx']+m['cx'], (a*math.sin(r)+b*math.cos(r))*m['fx']+m['cy']
        for _ in range(40):
            x, w = (u(.5, 2) if u() < .8 else u(.45, 3.2))+(step or m).get('x0', 0.), u(.20, .65)
            y = u(-.6, .6)*x
            if any(math.hypot(x-c[0], y-c[1]) < .75*(w+c[2]) for c in m['craters']):
                continue
            a, q = self.rng.uniform(0, 6.283, 80), .7*w*np.sqrt(self.rng.uniform(0, 1, 80))
            px, py = pixel(np.maximum(x+q*np.cos(a), .15), y+q*np.sin(a))
            i, j = (py*H/864).astype(int), (px*W/1536).astype(int)
            seen = (i >= 0) & (i < H) & (j >= 0) & (j < W)
            if seen.mean() > .35 and ground[i[seen], j[seen]].mean() > .97:
                self._carve(G, Z, M, m, x, y, w)
                if len(m['craters']) == 2 or u() < .6:
                    break
        if not m['craters']:
            return None
        # where the photo shows bare ground it now shows the ground of the cut surface: the sand that lay above that spot
        look = self.t(photo).permute(2, 0, 1)/255
        lin = look**2.2
        # going down a wall it takes sand from further and further in front: the photo sees the ground at a slant (x/h), so that much more
        # of it, or steep walls would be streaks
        k1, k2, e, az = u(.7, 1.2), u(-.5, .5), math.radians(u(12, 75)), u(0, 6.283)
        sun = self.t([math.cos(az)*math.cos(e), math.sin(az)*math.cos(e), math.sin(e)])
        amb, k3, k4 = 1. if u() < .55 else u(.15, .6), u(.8, 2.), u(.6, 1.1)               # share of the light that comes from the whole sky

        def seen(what, x, y, zz=0., mode='bilinear'):       # the photo (or its ground) at places of the scene
            px, py = pixel((x+k1*zz*x/m['h']).clamp_min(.2), y+k2*zz)
            grid = torch.stack((px/768-1, py/432-1), -1)
            return F.grid_sample(what[None], grid[None], mode, padding_mode='reflection', align_corners=False)[0]

        def lit(x, y, zz, n, ao):
            shade = torch.ones_like(x)
            for q in np.geomspace(.014, min(3., .5/math.tan(e)), 40):
                hit = zz+.003+q*math.tan(e)-self._sample(Z, x+q*math.cos(az), y+q*math.sin(az))[0]
                shade = torch.minimum(shade, (.5+hit/(.005+.012*q)).clamp(0, 1))
            return amb*ao**k3*(.58+.42*n[2].clamp_min(0))+(1-amb)*(n*sun[:, None, None]).sum(0).clamp_min(0)*shade/sun[2]
        (d1, _, mask), (d, x, y, zz, _, n, ao) = self._surface(G, Z, M, m)
        flat = [self._plane(m, k) for k in self.pixels]
        moved, light = seen(lin, x, y, zz), lit(x, y, zz, n, ao)
        damp = torch.where(zz < -.012, k4, 1.)              # freshly dug sand is often darker
        bare = F.interpolate(self.t(ground)[None, None], x.shape)[0, 0] > .5
        near = d.isfinite() & bare
        touched = near & (((d/flat[0]-1).abs() > .003) | ((light-1).abs() > .02))
        if decoy:
            soft = F.avg_pool2d(touched[None, None].float(), 9, 1, 4)[0, 0]
            light, damp = 1+(u(.45, 1.2)-1)*soft, 1.
            Z = torch.zeros_like(Z)
        new = torch.where(touched[None], torch.where(((d/flat[0]-1).abs() > .003)[None], moved, lin)*light*damp, lin)
        rgb = F.avg_pool2d(new[None], self.ss, self.ss)[0].clamp(0, 1)**(1/2.2)*255
        rgb = rgb+self.randn(3, H, W)*u(.2, .8)*self.fine*(F.avg_pool2d(touched[None, None].float(), self.ss)[0] > 0)      # averaging took its noise
        if step:
            now = dict(m, **step)
            (d1, _, mask), (d, x, y, zz, _, n, ao) = self._surface(G, Z, torch.zeros_like(M) if decoy else M, now)
            ok = d.isfinite()                               # what is over the horizon or stands there: its depth is not known, it only turns with the camera
            far = [torch.where(ok, a, b) for a, b in zip((x, y, zz), self._ray(now, self.pixels[0], 30.))]
            if decoy:                                       # flat: what the photo shows, spots and all
                px, py = pixel(*far)
                new = F.grid_sample(new[None], torch.stack((px/768-1, py/432-1), -1)[None], padding_mode='reflection', align_corners=False)[0]
            else:
                px, py = pixel(far[0], far[1], torch.where(ok, 0., far[2]))
                plain = F.grid_sample(lin[None], torch.stack((px/768-1, py/432-1), -1)[None], padding_mode='reflection', align_corners=False)[0]
                new = torch.where(ok & (zz.abs() > .003), seen(lin, x, y, zz), plain)*torch.where(ok, lit(x, y, zz, n, ao)*torch.where(zz < -.012, k4, 1.), 1.)
            inside = (px > 0) & (px < 1536) & (py > 0) & (py < 864)
            known = ok & inside & (seen(self.t(ground)[None], x, y, mode='nearest')[0] > .5)
            known = -F.max_pool2d(-known[None, None].float(), self.ss)[0, 0] > .5
            fresh = F.avg_pool2d(new[None], self.ss, self.ss)[0].clamp(0, 1)**(1/2.2)*255
            return ((fresh+self.randn(3, H, W)*u(.3, 1.2)*self.fine).clamp(0, 255), torch.where(d1.isfinite(), d1, 30.),
                    torch.where(known & d1.isfinite(), mask == 1, 5).to(torch.uint8), rgb.clamp(0, 255))
        z, ok = self.t(z), self.t(ground) > .5
        if decoy:
            return rgb.clamp(0, 255), z, torch.where(ok, 0, 3).to(torch.uint8), m['craters']
        depth = torch.where(ok & d1.isfinite() & flat[1].isfinite(), z*(d1/flat[1]).nan_to_num(1), z)
        return rgb.clamp(0, 255), depth, torch.where(ok, mask == 1, 3).to(torch.uint8), m['craters']      # 3: not bare ground (rocks, walls, trampled heaps)

    def _ray(self, m, pixels, t):
        """Where the rays of a camera are after t m along its axis."""
        v, u = pixels
        right, down = self._rotate((u-m['cx'])/m['fx'], (v-m['cy'])/m['fx'], math.radians(m['roll']))
        p = math.radians(m['pitch'])
        dx, dy = self._rotate(math.cos(p)-down*math.sin(p), -right, -m.get('yaw', 0.))
        return m.get('x0', 0.)+dx*t, m.get('y0', 0.)+dy*t, m['h']+(-math.sin(p)-down*math.cos(p))*t

    def _plane(self, m, pixels):
        """Depth of level ground at each pixel (inf over the horizon)."""
        v, w = pixels
        _, down = self._rotate((w-m['cx'])/m['fx'], (v-m['cy'])/m['fx'], math.radians(m['roll']))
        fall = math.sin(math.radians(m['pitch']))+down*math.cos(math.radians(m['pitch']))
        return torch.where(fall > 1e-3, m['h']/fall.clamp_min(1e-3), float('inf'))

    def _sensor(self, rgb, mode):
        u, H, W = self.u, self.H, self.W
        rgb = F.avg_pool2d(rgb[None], self.ss, self.ss)[0]
        if u() < .85:                                        # automatic white balance: the picture's mean turns grey
            m = rgb.clamp(0, rgb.mean()*3).mean((1, 2), keepdim=True)
            rgb = rgb*(m.mean()/m)**u(.6, 1.)
        rgb = rgb*self.t(u(.86, 1.16, 3))[:, None, None]     # and what it leaves (no infrared filter: purple or green)
        if u() < .25:
            rgb = torch.lerp(rgb, rgb.mean(0, keepdim=True), u(.12,.55))
            rgb *= self.t([u(1.05,1.3), u(.7,.95), u(1.,1.25)])[:,None,None]
        v, w = self.pixels[1]
        x, y = w/768-1, v/432-1
        rgb *= (1-u(.025,.22)*(x*x+y*y)).clamp_min(.35)
        sigma = u(.01, 1.2)*self.fine
        if sigma > .15:
            k = torch.exp(-.5*((self.arange(9)-4)/sigma)**2)
            k = (k/k.sum()).expand(3, 1, 9)
            rgb = F.conv2d(F.pad(rgb[None], (4,4,0,0), 'reflect'),
                           k[:, :, None, :], groups=3)
            rgb = F.conv2d(F.pad(rgb, (0,0,4,4), 'reflect'),
                           k[:, :, :, None], groups=3)[0]
        length, angle = u(0, 4) if u() < .8 else u(4, 10), self.rng.normal(0, .32)
        grid = torch.stack((x, ((self.arange(H)*2+1)/H-1)[:, None].expand_as(x)), -1)          # not y: with top the picture is only the lower part (2026-12-23)
        offset = self.t([math.sin(angle)/W, math.cos(angle)/H])*length*self.fine
        grids = grid[None]+(self.arange(7)/3-1)[:,None,None,None]*offset
        rgb = F.grid_sample(rgb[None].expand(7,-1,-1,-1), grids,
                            padding_mode='border', align_corners=False).mean(0)
        dusk = mode == 'dusk'
        gamma = u(1.95, 2.45)
        # exposure: the median of the ground in grey levels (arena at dusk 5-17, yard by day 60-160); the sky may burn out
        want = math.exp(u(*np.log(self.DUSK))) if dusk else u(45, 165)
        low = rgb[:, self.low:]
        for _ in range(2):
            rgb = rgb*(want/255/low.mean(0).clamp_min(1e-7).pow(1/gamma).median())**gamma
            low = rgb[:, self.low:]
        rgb = (rgb*(1+u(0, .3)*(want < 40))/(1+rgb*u(.0,.6))).clamp_min(0).pow(1/gamma)*255
        # noise at 336 pixels, measured in the own pictures: 0.7 levels in the dark, 1-1.5 in the light; colour noise is coarser
        if self.grain is not None:
            self.gen.manual_seed(self.grain)                 # the second picture of a pair has its own noise
        rgb = rgb+self.randn(3, H, W)*(u(.35, 1.1)+u(0, .9)*(rgb.clamp(0, 255)/255).sqrt())*self.fine       # less of it averaged away
        blot = F.interpolate(self.randn(1, 3, int(H/3/self.fine), int(W/3/self.fine)), (H, W), mode='bilinear')[0]
        rgb = rgb.clamp(0, 255)+blot*u(0, 1.)
        rgb = rgb*lift(float(rgb[:, self.low:].mean(0).median()))/255
        return (rgb.permute(1,2,0)*255).round().clamp(0,255).to(torch.uint8)

    @torch.no_grad()
    def pair(self, kind):
        """One scene as the camera sees it now and as it saw it a moment before, up to 45 cm further back: the same sand, light and colours,
        but each picture with its own rocking, noise and blur. -> (rgb, depth, mask, pose), (rgb, depth, mask, pose); the second pose with x0, y0, yaw."""
        u, N = self.u, self.rng.normal
        G, Z, M, m = self._scene(kind)
        if u() < .85:                                        # the camera sits level (operator 2026-12-23: fixed mount); the rover rocks by 1.7 deg
            m['pitch'], m['roll'] = u(-4, 5), u(-8, 3)
        old = dict(m)
        way = u()
        if way < .15:                                        # it stood still
            old.update(x0=N(0, .002), y0=N(0, .002), yaw=N(0, .002), pitch=m['pitch']+N(0, .1), roll=m['roll']+N(0, .1))
        else:                                                # driven on straight, or turned as well
            a = math.radians(N(0, 1.5) if way < .85 else u(-14, 14))
            old.update(x0=-(u(.06, .45) if way < .85 else u(0, .2)), y0=N(0, .015), yaw=a, pitch=m['pitch']+N(0, 1.3), roll=m['roll']+N(0, .9), h=m['h']+N(0, .006))
        look, out = int(self.i(1 << 30)), []
        for cam in (m, old):
            (d, _, mask), surface = self._surface(G, Z, M, cam)
            grain, kept, self.rng = int(self.i(1 << 30)), self.rng, np.random.default_rng(look)
            self.u, self.i = self.rng.uniform, self.rng.integers
            self.gen.manual_seed(look)
            self.grain = grain
            out.append((self._render(Z, surface)[0], d, mask, cam))
            self.grain, self.rng, self.u, self.i = None, kept, kept.uniform, kept.integers
            self.gen.manual_seed(grain+1)
        return out

    @torch.no_grad()
    def batch(self, B, lights=1, kind=None):
        kinds = ('crater','rocks','negatives','plain')
        if kind is not None and kind not in kinds:
            raise ValueError(f"Unknown kind {kind}")
        if B < 1 or lights < 1:
            raise ValueError("B and lights must be positive")
        out = {k: [] for k in ('rgb','depth','hag','mask','meta')}
        for _ in range(B):
            k = kind or str(self.rng.choice(kinds, p=[.45,.25,.20,.10]))
            G, Z, M, m = self._scene(k)
            labels, surface = self._surface(G, Z, M, m)
            for _ in range(lights):
                rgb, mode = self._render(Z, surface)
                out['rgb'].append(rgb)
                for key, value in zip(('depth','hag','mask'), labels):
                    out[key].append(value)
                out['meta'].append(dict(m, light=mode))
            del G, Z, M, surface
        return {k: v if k == 'meta' else torch.stack(v) for k, v in out.items()}


def make(scenes, n, out, lights=2):
    """n pictures as plain .npy files (the trainer maps them): rgb, depth (0 = nothing there), hag in cm, mask, pose (h, pitch, roll, fx, cx, cy)."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    H, W = scenes.H, scenes.W
    spec = dict(rgb=(np.uint8, (n, H, W, 3)), depth=(np.float16, (n, H, W)), hag=(np.float16, (n, H, W)), mask=(np.uint8, (n, H, W)),
                pose=(np.float32, (n, 6)))
    f = {k: np.lib.format.open_memmap(out / f'{k}.npy', 'w+', t, s) for k, (t, s) in spec.items()}
    t0, meta = time.time(), []
    for i in range(0, n, 8):
        b = scenes.batch(8 // lights, lights)
        m = min(8, n-i)
        f['rgb'][i:i+m] = b['rgb'].cpu().numpy()[:m]
        f['depth'][i:i+m] = b['depth'].nan_to_num(0, 0, 0).cpu().numpy()[:m]
        f['hag'][i:i+m] = (b['hag'].nan_to_num(0)*100).cpu().numpy()[:m]
        f['mask'][i:i+m] = b['mask'].cpu().numpy()[:m]
        f['pose'][i:i+m] = [[q[k] for k in ('h', 'pitch', 'roll', 'fx', 'cx', 'cy')] for q in b['meta'][:m]]
        meta += b['meta'][:m]
        if i % 800 == 0:
            print(f'{i+m}/{n}  {(i+m)/(time.time()-t0):.1f} pictures/s', flush=True)
            (out / 'meta.json').write_text(json.dumps(meta, default=float))
    (out / 'meta.json').write_text(json.dumps(meta, default=float))
    print('done', n, out, flush=True)


def maps(out, spec):
    """The .npy files of a part, opened again if they are there (a run that was stopped)."""
    f = {}
    for k, (t, s) in spec.items():
        q = Path(out) / f'{k}.npy'
        f[k] = np.lib.format.open_memmap(q, 'r+') if q.exists() else np.lib.format.open_memmap(q, 'w+', t, s)
        if f[k].shape != s:
            raise ValueError(f'{q} is {f[k].shape}, not {s}')
    return f


def filled(pose):
    return int((pose[:, 0] > 0).sum())


def make_pairs(scenes, n, out):
    """n pairs of pictures (SandScenes.pair) for a network that compares two: rgb, depth, mask, pose of the picture now, rgb_old, pose_old (.., x0, y0, yaw).
    Stopped before, it goes on: give it another --seed then."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    H, W = scenes.H, scenes.W
    spec = dict(rgb=(np.uint8, (n, H, W, 3)), rgb_old=(np.uint8, (n, H, W, 3)), depth=(np.float16, (n, H, W)), mask=(np.uint8, (n, H, W)),
                pose=(np.float32, (n, 6)), pose_old=(np.float32, (n, 9)))
    f = maps(out, spec)
    t0, keys, i0 = time.time(), ('h', 'pitch', 'roll', 'fx', 'cx', 'cy'), filled(f['pose'])
    for i in range(i0, n):
        (rgb, d, mask, m), (old, _, _, o) = scenes.pair(str(scenes.rng.choice(('crater', 'rocks', 'negatives', 'plain'), p=(.5, .25, .15, .1))))
        f['rgb'][i], f['rgb_old'][i] = rgb.cpu().numpy(), old.cpu().numpy()
        f['depth'][i], f['mask'][i] = d.nan_to_num(0, 0, 0).cpu().numpy(), mask.cpu().numpy()
        f['pose'][i], f['pose_old'][i] = [m[k] for k in keys], [o[k] for k in (*keys, 'x0', 'y0', 'yaw')]
        if i % 400 == 0:
            print(f'{i+1}/{n}  {(i+1-i0)/(time.time()-t0):.1f} pairs/s', flush=True)
    print('done', n, out, flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--tex', required=True)
    parser.add_argument('--n', type=int, default=24)
    parser.add_argument('--out', default='sheet.jpg')
    parser.add_argument('--kind', choices=['crater','rocks','negatives','plain'])
    parser.add_argument('--split', choices=['train','val'], default='train')
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--bg-glob')
    parser.add_argument('--make', help='folder: write --n pictures there for training instead of a sheet')
    parser.add_argument('--pairs', action='store_true', help='--make pairs of pictures instead, a short way apart')
    parser.add_argument('--top', type=int, default=0)
    parser.add_argument('--fine', action='store_true', help='for a fine network: 504x280 (export_da3.SIZES), the rows from --top 168 on')
    args = parser.parse_args()
    W, H = (504, 280) if args.fine else (336, 182)
    scenes = SandScenes(args.tex, H=H, W=W, split=args.split, seed=args.seed, bg_glob=args.bg_glob, top=args.top)
    if args.make:
        return (make_pairs if args.pairs else make)(scenes, args.n, args.make)
    torch.cuda.synchronize()
    torch.cuda.reset_peak_memory_stats()
    elapsed, cells = 0., []
    for start in range(0, args.n, 8):
        t0 = time.perf_counter()
        batch = scenes.batch(min(8, args.n-start), kind=args.kind)
        torch.cuda.synchronize()
        elapsed += time.perf_counter()-t0
        rgb, depth, hag = [batch[k].cpu().numpy() for k in ('rgb','depth','hag')]
        for im, d, a in zip(rgb, depth, hag):
            valid = np.isfinite(d)
            dep = np.clip(255*(1-np.log1p(d)/np.log(9.5)), 0, 255)
            ht = np.clip((np.nan_to_num(a)+.2)*637.5, 0, 255)
            dep = cv2.applyColorMap(dep.astype(np.uint8), cv2.COLORMAP_TURBO)
            ht = cv2.applyColorMap(ht.astype(np.uint8), cv2.COLORMAP_COOL)
            dep[~valid] = ht[~valid] = 0
            cells.append(np.hstack((im[:, :, ::-1], dep, ht)))
    cols = 2 if args.n > 1 else 1
    while len(cells) % cols:
        cells.append(np.zeros_like(cells[0]))
    sheet = np.vstack([np.hstack(cells[j:j+cols]) for j in range(0, len(cells), cols)])
    if not cv2.imwrite(args.out, sheet, [cv2.IMWRITE_JPEG_QUALITY, 95]):
        raise OSError(f"Cannot write {args.out}")
    print(f"{args.n/elapsed:.2f} images/s, "
          f"peak {torch.cuda.max_memory_allocated()/2**30:.2f} GiB")


if __name__ == '__main__':
    main()
