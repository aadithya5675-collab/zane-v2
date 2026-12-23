"""What the shift between the two pictures of a pair tells about the ground (zane_drive/parallax.py), for training the network that takes it as a hint:
worked out as on the rover, from a start that is as far off as its odometry and last tilt are. The shadows on the pair are the ones the trainer will draw
on the later picture again (ft_craters.shade, seeded by the pair's number).
  python train/hints.py data/craters504/pair1 [data/craters504/graftp ...]       -> hint.npy beside the pictures, 0 where they could not be laid on each other"""
import os
import sys
from multiprocessing import Pool

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, '..', 'packages', 'zane_drive')]
import cv2  # noqa: E402
import ft_craters as ft  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from zane_drive import parallax  # noqa: E402

W, H, TOP = ft.D.ex.SIZES[288]
OFF = np.array([.04, .02, .004, 0, .03, .03, .012, .012])                # odometry over some 20 cm; how far it rocks; the earlier picture's tilt is known better
KEYS = ('rgb', 'rgb_old', 'pose', 'pose_old')


def work(job):
    part, a, b = job
    cv2.setNumThreads(1), torch.set_num_threads(1)
    f, V, out = [np.load(os.path.join(part, k + '.npy'), mmap_mode='r') for k in KEYS], parallax.View(W, H, TOP), []
    for i in range(a, b):
        now, old, q, o = (np.array(v[i]) for v in f)
        two = torch.from_numpy(np.stack((now, old))[None]).float()
        ft.shade(two, torch.from_numpy(np.stack((np.pad(q, (0, 3)), o))[None]), [np.random.default_rng(i)], H)
        if os.path.basename(part)[:5] in ('graft', 'decoy'):        # one photo laid on itself agrees better than two ever do (0.96, real pairs 0.9)
            r = np.random.default_rng((i, 2))
            e = cv2.GaussianBlur(r.normal(0, 1, two.shape[2:4]).astype(np.float32), (0, 0), .7)
            two[0, 1] += torch.from_numpy(e / e.std() * r.uniform(0, 12))[..., None].float()
        guess = np.array([*o[6:9], 0, *np.radians([*q[1:3], *o[1:3]])]) + np.random.default_rng((i, 1)).normal(0, 1, 8) * OFF
        out.append(V.both(*(cv2.cvtColor(v.clamp(0, 255).byte().numpy(), cv2.COLOR_RGB2GRAY) for v in two[0]), guess)[0])
    return a, np.stack(out)


if __name__ == '__main__':
    for part in sys.argv[1:]:
        n = int((np.load(os.path.join(part, 'pose.npy'), mmap_mode='r')[:, 0] > 0).sum())
        f, m = os.path.join(part, 'hint.npy'), 0
        hint = np.lib.format.open_memmap(f + '.new', 'w+', np.int8, (n, ft.D.ex.HINT, (H - TOP) // 2, W // 2))
        if os.path.exists(f):                                       # goes on after the pairs it has done (after a change here: delete hint.npy first)
            old = np.load(f, mmap_mode='r')
            m = min(len(old), n)
            for a in range(0, m, 500):
                hint[a:min(a + 500, m)] = old[a:min(a + 500, m)]
            del old
        with Pool(int(os.environ.get('J', 6))) as pool:
            for a, h in pool.imap_unordered(work, [(part, a, min(a + 50, n)) for a in range(m, n, 50)]):
                hint[a:a + len(h)] = h
        share = float(np.mean([hint[a:a + 500].any((1, 2, 3)).mean() for a in range(0, n, 500)]))
        del hint
        os.replace(f + '.new', f)
        print(part, n, 'pairs, laid on each other', round(share, 2), flush=True)
