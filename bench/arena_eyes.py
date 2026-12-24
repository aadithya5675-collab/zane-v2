"""The arena simulator with pictures instead of a model of the camera: what it sees from where the rover stands is drawn (train/sand_scenes.py: sand and light the
network never saw), goes through the network and the rover's own camera program, and its marks go to the driver. Needs the graphics card.
  EYES=train/out/depth_opt/x_mm.onnx,train/out/craters/x.pt SIZE=8.3,6.6 MANY=3,1 LOW=5 WAVES=0.08,1.0 LZ=0.27 MOUNT=-1.4 \\
      train/.venv/Scripts/python bench/arena_sim.py --route '5.5,0;5.5,-2;0.5,-2' --secs 240 --jobs 3 cam:file=arena,use_camera=true
SIZE: the renderer draws 8.5 x 7.2 m. The craters are 4-20 cm deep, not all 10; the rest stands where arena_sim puts it."""
import math
import os
import sys

import cv2
import numpy as np

import cam_map_replay as R
from arena_sim import CAM_DT, CAM_LATE, CAM_LENS, DT, H, W, Camera, stand

sys.path.insert(0, str(R.ROOT / 'train'))
MEAN, STD = np.array([0.485, 0.456, 0.406], np.float32), np.array([0.229, 0.224, 0.225], np.float32)
EDGE, once = 0.1, {}                                        # m of the drawing before the arena begins; what every run of a process uses again


def program(onnx):
    """The rover's camera program, ready for R.node"""
    kept = dict(sys.modules)                                # the driver has other stand-ins for ROS than the camera program
    ch = R.stand_ins()
    sys.modules.update({k: v for k, v in kept.items() if sys.modules.get(k) is not v})
    R.over.update(model=onnx, bench_dir=str(R.ROOT / 'bench'), tune_file='none', overlay_port=0)
    return ch


def tools():
    import da3_batch as D
    import torch
    from export_da3 import SIZES
    from sand_scenes import SandScenes
    onnx, ckpt = os.environ['EYES'].split(',')
    wide, high, top = SIZES[torch.load(ckpt, map_location='cpu', weights_only=True)['pos'].shape[1]]
    dev = 'cuda' if torch.cuda.is_available() else 'cpu'    # (without a graphics card: a minute for one picture)
    net = D.load(ckpt, device=dev, half=True)

    def answer(_, feed):
        with torch.no_grad(), torch.autocast(dev, torch.bfloat16, enabled=dev == 'cuda'):
            return [net(*(torch.from_numpy(x).to(dev) for x in feed.values())).cpu().numpy()]
    return dict(ch=program(onnx), answer=answer, torch=torch, S=SandScenes('', device=dev, H=high, W=wide, top=top, split='val'))


class Eyes(Camera):
    def __init__(self, rng, obs, sand):
        super().__init__(rng, obs)
        once.update(once or tools())
        self.S, torch = once['S'], once['torch']
        self.look, self.hung = int(rng.integers(1 << 30)), rng.uniform(-5, 1)           # light, colours and exposure stay the same all the way; as it hung in the arena
        with torch.no_grad():
            self._draw(obs, sand)
        R.said.clear()
        self.node = R.node(once['ch'])
        self.node.sess = type(sys)('net')
        self.node.sess.run, self.node.sess.get_inputs = once['answer'], R.loaded[self.node.cfg['model']].get_inputs
        self.map, self.done, self.was = self.node.map, None, 0.0

    def _seed(self, seed):
        S = self.S
        S.rng = np.random.default_rng(seed)
        S.u, S.i = S.rng.uniform, S.rng.integers
        S.gen.manual_seed(seed)

    def _draw(self, obs, sand):
        S, torch = self.S, once['torch']
        self._seed(self.look)
        G, crater = S._ground(), dict(craters=[])
        far = cv2.GaussianBlur(sand, (0, 0), 6)             # its long waves; the small ones, footprints and ruts are the renderer's
        X, Y = (v.cpu().numpy() for v in (S.X, S.Y))
        at = [np.broadcast_to(v, G.shape).astype(np.float32) for v in ((X - EDGE + 1) * 20 - .5, (Y + H / 2 + 1) * 20 - .5)]
        G += S.t(cv2.remap(far, *at, cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE))
        Z, M = G.clone(), torch.zeros_like(G)
        for x, y, r, h in obs:
            x, y = x + EDGE, y - H / 2
            if h < 0:
                S._carve(G, Z, M, crater, x, y, 2 * r)
                continue
            q, a, b = S._window(x, y, 1.1 * r)
            d = (a * a + b * b).sqrt() / r
            shape, code = ((1 - d).clamp_min(0), 6) if r > .5 else ((d < 1).float(), 5) if r <= .05 or h > 1 else ((1 - d * d).clamp_min(0).sqrt(), 2)          # heap, post, stone
            take = (d < 1) & (G[q] + h * shape > Z[q])
            Z[q] = torch.where(take, G[q] + h * shape, Z[q])
            M[q].masked_fill_(take, code)
        wall = (S.X < EDGE) | (S.X > EDGE + W) | (S.Y.abs() > H / 2)
        Z, M = torch.where(wall, G + 1.2, Z), M.masked_fill(wall, 7)
        self.G, self.Z, self.M = G, Z, M
        y, x = np.mgrid[:sand.shape[0], :sand.shape[1]].astype(np.float32)               # and the rover stands on the same sand
        self.sand = cv2.remap(cv2.blur(G.cpu().numpy(), (7, 7)), ((x + .5) / 20 - 1 + EDGE) / S.S, ((y + .5) / 20 - 1 - H / 2 + 3.6) / S.S, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

    def lens(self, x, y, th, lying):
        """Where the camera is; lying: nose up, left side up (rad)"""
        up, left = lying
        return dict(h=stand(self.sand, x, y, th)[0] + 0.24 + CAM_LENS * math.tan(up), pitch=1.0 - math.degrees(up), roll=self.hung - math.degrees(left), fx=982., cx=768., cy=452.,
                    x0=x + EDGE + CAM_LENS * math.cos(th), y0=y - H / 2 + CAM_LENS * math.sin(th), yaw=th)

    def picture(self, x, y, th, lying, turned=0.0):
        """turned: rad while the shutter is open (20 ms)"""
        S = self.S
        with once['torch'].no_grad():
            surface = S._surface(self.G, self.Z, self.M, self.lens(x, y, th, lying))[1]
            self._seed(self.look)
            S.grain = int(self.rng.integers(1 << 30))
            img = S._render(self.Z, surface)[0].cpu().numpy()[:, :, ::-1]
            S.grain = None
        img = np.vstack((np.repeat(img[:1], img.shape[1] * 9 // 16 // 14 * 14 - len(img), 0), img))          # the rows the fine network does not get
        img = cv2.blur(cv2.resize(img, (1536, 864), interpolation=cv2.INTER_CUBIC), (1 + int(abs(turned) * 982), 1))
        return cv2.imencode('.jpg', img, [1, 92])[1].tobytes()

    def step(self, t, obs, x, y, th, odo, lying):
        n = self.node
        n.odom.append((t, *odo))
        if t >= self.next:
            self.next = t + CAM_DT
            self.wait.append((t, self.picture(x, y, th, lying, math.remainder(th - self.was, 2 * math.pi) * 0.02 / DT)))
            for k, (a, b, r, h) in enumerate(obs):          # met: in view nearer than 1.1 m
                fx, fy = math.cos(th) * (a - x) + math.sin(th) * (b - y) - CAM_LENS, -math.sin(th) * (a - x) + math.cos(th) * (b - y)
                self.met[k] = self.met.get(k, 0) + (math.hypot(fx, fy) - r < 1.1 and (np.hypot(self.view[:, 0] - fx, self.view[:, 1] - fy) < r).sum() >= 6)
        self.was = th
        while self.wait and t - self.wait[0][0] > CAM_LATE:
            cap, jpg = self.wait.pop(0)
            R.clock[0], n.frame = t, (jpg, cap)
            self.done = n._step(n.cfg, MEAN, STD, self.done)
        R.clock[0] = t
        n._publish()
        self.status = R.said['camera/status']
        return list(R.said['camera/hazards'])


if __name__ == '__main__':                                   # EYES=... python bench/arena_eyes.py: is what stands somewhere in the arena there in the picture too?
    import arena_sim as A
    rng = np.random.default_rng(7)
    obs = A.arena(rng)[0]
    e, seen = Eyes(rng, obs, A.dunes(rng)), 0
    for a, b, r, h in obs:
        th = math.atan2(H / 2 - b, W / 2 - a) + math.pi     # from the middle of the arena, 1.5 m before it
        x, y = a - 1.5 * math.cos(th), b - 1.5 * math.sin(th)
        m = e.lens(x, y, th, stand(e.sand, x, y, th)[1:])
        with once['torch'].no_grad():
            mask = e.S._surface(e.G, e.Z, e.M, m)[0][2].cpu().numpy()
        p, q, ahead = math.radians(m['pitch']), math.radians(m['roll']), 1.5 - CAM_LENS
        dz = float(A.height(e.sand, np.array([a]), np.array([b]))[0]) + max(min(h, .3) * .8, -.02) - m['h']          # a point on it (the lower half of an upright side counts as sand)
        t = ahead * math.cos(p) - dz * math.sin(p)
        down = -(ahead * math.sin(p) + dz * math.cos(p)) / t
        u, v = 768 - 982 * math.sin(q) * down, 452 + 982 * math.cos(q) * down
        full = mask.shape[1] * 9 // 16 // 14 * 14
        row, col = int(v / 864 * full) - full + len(mask), int(u / 1536 * mask.shape[1])
        if 0 <= row < len(mask) and 0 <= col < mask.shape[1]:
            seen += 1
            assert mask[row, col] == (1 if h < 0 else 2 if r < .5 else 3) or r > .5 and mask[row, col] == 0, (a, b, r, h, mask[row, col])
    print(f'ok: {seen} of {len(obs)} things are where they belong')
    assert seen >= len(obs) / 2
