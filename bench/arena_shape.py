"""The arena simulator with the true shape of the sand instead of a model of the camera, no graphics card needed: what the lens sees of it, as blurred as the
fine-tuned network's answers are, goes through the rover's own camera program, and its marks go to the driver.
  EYES=shape WAVES=0.045,1.0,0.010 PITCH_SD=1.0 LZ=0.27 MOUNT=-1.4 ... python bench/arena_sim.py ...            (the settings of arena_sim.py; this sand is as rough as
                                                       in the arena recordings of 2026-12-22, 0.06,1.0,0.018 is rougher, 0.08,1.0 twice as rough)
BLUR, SAND, PIT, LUCK: fitted to the network on 80 drawn drives (bench/cam_approach.py). Of the craters 52 74 90 91 % are on the map 60, 40, 20 and 0 cm before the bumper (network 51 69 88 92),
stops for nothing on empty sand 13 in 91 m (network 15 in 93). Rocks it sees sharply. python bench/arena_shape.py checks the geometry."""
import math
import os
from types import SimpleNamespace as NS

import cv2
import numpy as np

import arena_eyes
import cam_map_replay as R
from arena_sim import CAM_LENS, H, W, Camera, stand

BLUR, SAND, PIT, LUCK = (float(v) for v in os.environ.get('SHAPE', '6,0.45,1.2,0.4').split(','))          # pixels of 336, share of the depth of plain sand and of a crater, how much that differs from crater to crater
NET = NS(get_inputs=lambda: [NS(name='pixel_values', shape=[1, 3, 182, 336])], get_outputs=lambda: [NS(name='predicted_depth', shape=[1, 91, 168])],
         get_modelmeta=lambda: NS(custom_metadata_map={'tuned': 'like the real one'}))                      # what the program asks about its network
C, EDGE, once = 0.02, 1.0, {}                             # m per cell of the height map; it goes on EDGE m past the arena
JPG = cv2.imencode('.jpg', np.full((864, 1536, 3), 120, np.uint8))[1].tobytes()


class Look:
    """The first point of a height map on the ray of every pixel, as depth along the lens' axis."""
    def __init__(self, h=91, w=168, near=0.3, far=6.5, n=150):
        a, b = np.meshgrid(((np.arange(w) + .5) * 1536 / w - 768) / 982, ((np.arange(h) + .5) * 864 / h - 452) / 982)
        self.a, self.b, self.t, self.shape = a.ravel().astype(np.float32), b.ravel().astype(np.float32), np.geomspace(near, far, n).astype(np.float32), (h, w)

    def rays(self, m):
        """Per m of depth: along x, y and up; m as in arena_eyes.lens"""
        r, p, w = math.radians(m['roll']), math.radians(m['pitch']), m['yaw']
        right, down = self.a * math.cos(r) + self.b * math.sin(r), self.b * math.cos(r) - self.a * math.sin(r)
        fx, fy = math.cos(p) - down * math.sin(p), -right
        return fx * math.cos(w) - fy * math.sin(w), fx * math.sin(w) + fy * math.cos(w), -math.sin(p) - down * math.cos(p)

    def __call__(self, Z, m):
        """-> depth (30 = nothing), the cell it hits, all flat"""
        dx, dy, dz = self.rays(m)
        out, cell, go = np.full(len(dx), 30., np.float32), np.zeros(len(dx), np.int64), np.nonzero(dz < .02)[0]
        i = ((m['y0'] + dy[go, None] * self.t + EDGE) / C).astype(np.int32)
        j = ((m['x0'] + dx[go, None] * self.t + EDGE) / C).astype(np.int32)
        inside = (i >= 0) & (i < Z.shape[0]) & (j >= 0) & (j < Z.shape[1])
        at = np.where(inside, i * Z.shape[1] + j, 0)
        over = np.where(inside, m['h'] + dz[go, None] * self.t - Z.ravel()[at], 1.)
        q, k = np.arange(len(go)), np.maximum((over <= 0).argmax(1), 1)
        g0, g1, there = over[q, k - 1], over[q, k], over[q, k] <= 0
        t = self.t[k - 1] + (self.t[k] - self.t[k - 1]) * np.clip(g0 / np.maximum(g0 - g1, 1e-6), 0, 1)
        out[go[there]], cell[go[there]] = t[there], at[q, k][there]
        return out, cell


class Shape(arena_eyes.Eyes):
    def __init__(self, rng, obs, sand):
        Camera.__init__(self, rng, obs)
        if not once:
            R.loaded['da3s.onnx'] = NET
            once.update(ch=arena_eyes.program('da3s.onnx'), look=Look())
        self.hung, self.sand, self.answers = rng.uniform(-5, 1), sand, {}
        self._draw(obs, sand)
        R.said.clear()
        self.node = R.node(once['ch'])
        self.node.sess = NS(run=lambda *_: [self.answers.pop(round(self.node.frame[1], 3))[None]], get_inputs=NET.get_inputs)
        self.map, self.done, self.was = self.node.map, None, 0.0

    def _draw(self, obs, sand):
        y, x = np.mgrid[-EDGE:H + EDGE:C, -EDGE:W + EDGE:C].astype(np.float32)
        G = cv2.remap(sand.astype(np.float32), (x + 1) * 20 - .5, (y + 1) * 20 - .5, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)
        Z, self.high, self.fate, pits = G.copy(), np.zeros(G.shape, bool), np.ones(G.shape, np.float32), 0 * G
        for a, b, r, h in obs:
            d = np.hypot(x - a, y - b) / r
            if h < 0:                                       # a crater: flat floor and steep sides, or a bowl; how well the network sees it is its luck
                deep, w = -h if h != -.1 else self.rng.uniform(.05, min(.20, .84 * r)), 2 * r
                cut = np.clip((1 - d) * min(5., .866 * w / deep), 0, 1) if self.rng.random() < .5 else np.clip(1 - d * d, 0, None)
                pits += deep * cut
                self.fate[d < 1.3] = np.clip(self.rng.normal(1, LUCK), .1, 2)
                continue
            top = G + h * (np.clip(1 - d, 0, None) if r > .5 else (d < 1) if r <= .05 or h > 1 else np.sqrt(np.clip(1 - d * d, 0, None)))
            take = (d < 1) & (top > Z)
            Z[take], self.high[take] = top[take], True
        wall = (x < 0) | (x > W) | (y < 0) | (y > H)
        Z[wall], self.high[wall] = G[wall] + 1.2, True
        self.G, self.flat, self.Z = G, Z, Z - np.where(self.high, 0, pits)
        self.pits = [(a, b) for a, b, _, h in obs if h < 0]

    def lens(self, x, y, th, lying):
        return dict(super().lens(x, y, th, lying), x0=x + CAM_LENS * math.cos(th), y0=y + CAM_LENS * math.sin(th))

    def picture(self, x, y, th, lying, turned=0.0):
        m, look = self.lens(x, y, th, lying), once['look']
        D, cell = look(self.flat, m)                        # without the craters, and with them if one is near
        E, there = look(self.Z, m) if any(math.hypot(a - x, b - y) < 2.5 for a, b in self.pits) else (D, cell)
        # against the plane that fits the sand ahead: its relief is what the network blurs
        fx, fy = (v.ravel() for v in np.meshgrid(np.arange(.45, 1.6, .06), np.arange(-.5, .51, .1)))
        wx, wy = fx * math.cos(th) - fy * math.sin(th), fx * math.sin(th) + fy * math.cos(th)
        z = self.G[np.clip(((m['y0'] + wy + EDGE) / C).astype(int), 0, len(self.G) - 1), np.clip(((m['x0'] + wx + EDGE) / C).astype(int), 0, self.G.shape[1] - 1)]
        B = np.stack((wx, wy, np.ones(len(wx))), 1)
        p, *_ = np.linalg.lstsq(B, z, rcond=None)
        dx, dy, dz = look.rays(m)
        fall = p[0] * dx + p[1] * dy - dz
        flat = np.where(fall > 1e-3, (m['h'] - p[2]) / np.maximum(fall, 1e-3), 30.)
        sand = (flat > 0) & (flat < 5) & ~(self.high.ravel()[cell] & (D < 30))
        eps = np.where(sand, SAND * (flat / D - 1) + PIT * self.fate.ravel()[there] * (flat / E - flat / D), 0)
        eps, w = (cv2.GaussianBlur(np.float32(v).reshape(look.shape), (0, 0), BLUR / 2).ravel() for v in (eps, sand))
        D = np.where(sand, flat / np.maximum(1 + eps / np.maximum(w, 1e-3), .1), D)
        self.answers[round(self.next - arena_eyes.CAM_DT, 3)] = np.float32(D).reshape(look.shape)
        return JPG


if __name__ == '__main__':                                  # a stone 0.6 m ahead of the lens and a crater behind it: does the lens see them where they are, and how deep?
    rng, sand = np.random.default_rng(1), np.zeros((int(20 * H) + 40, int(20 * W) + 40), np.float32)
    e = Shape(rng, np.array([(2.0, 2.0, 0.1, 0.15), (4.0, 4.0, 0.2, -0.1)]), sand)
    m = e.lens(1.131, 2.0, 0.0, (0.0, 0.0))
    m['roll'] = 0.0
    D, cell = once['look'](e.Z, m)
    x, y, z = (m[k] + D * v for k, v in zip(('x0', 'y0', 'h'), once['look'].rays(m)))
    hit = e.high.ravel()[cell] & (D < 5) & (x < 2.5)
    assert abs(x[hit].min() - 1.92) < .05 and abs(y[hit].mean() - 2) < .02 and .10 < z[hit].max() < .16, (x[hit].min(), y[hit].mean(), z[hit].max())
    low = (D < 5) & ~e.high.ravel()[cell]
    assert np.percentile(np.abs(z[low]), 99) < .01, np.percentile(np.abs(z[low]), 99)
    print('geometry ok')
