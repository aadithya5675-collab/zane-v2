"""Re-run camera hazard detection on a saved run with other thresholds (no model, seconds per run; laptop or Pi).

  python cam_replay.py ~/bags/run_X/camera                              summary with the current defaults
  python cam_replay.py ~/bags/run_X/camera --set rock_h=0.06 crater_h=0.05   before -> after, frame by frame changes
  ... --tune ~/.zane/cam_tune.json                                      thresholds from the rover's tuning file
  ... --sheet out.jpg                                                   contact sheet of the overlays (after)
Put the values that work into ~/.zane/cam_tune.json on the Pi, e.g. {"rock_h": 0.06}; read at the next run start.
"""
import argparse
import collections
import glob
import json
import os
import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'packages', 'zane_drive'))
from zane_drive import cam_detect as C  # noqa: E402


def run(files, cfg):
    out, g = [], None
    for f in files:
        stem = f[:-len('_z.npz')]
        Z = np.load(f)['z'].astype(np.float32) / 1000.0
        img = cv2.imread(stem + '.jpg')
        if img is None:
            continue
        H, W = Z.shape
        g = g or C.Geometry(H, W, cfg)
        small = cv2.resize(img, (W, H))
        meta = json.load(open(stem + '.json'))
        if not meta['fit']['ok'] or 'ground fit' in str(meta['status'].get('reason')):
            pts, kinds, st, dbg = np.zeros((0, 2)), [], {'ok': False, 'reason': 'ground fit rejected'}, {}
        else:
            pts, kinds, st, dbg = C.detect(Z, small, g, cfg)
        out.append((os.path.basename(stem), pts, kinds, st, C.overlay(small, dbg, st)))
    return out


def summary(name, res):
    c = collections.Counter('ok' if r[3]['ok'] else r[3]['reason'].split(' (')[0] for r in res)
    print(f"{name}: {len(res)} frames {dict(c)}; with rocks {sum(r[3].get('rocks', 0) > 0 for r in res)}, "
          f"with craters {sum(r[3].get('craters', 0) > 0 for r in res)}")


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('dir')
    ap.add_argument('--set', nargs='*', default=[])
    ap.add_argument('--tune')
    ap.add_argument('--sheet')
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(os.path.expanduser(a.dir), '*_z.npz')))
    base = dict(C.CFG)
    new = C.load_cfg(os.path.expanduser(a.tune))[0] if a.tune else dict(base)
    for kv in a.set:
        k, v = kv.split('=')
        if k not in base:
            sys.exit(f'unknown threshold {k}; known: {", ".join(base)}')
        v = json.loads(f'[{v}]' if ',' in v else v)
        new[k] = tuple(v) if isinstance(v, list) else v
    before = run(files, base)
    summary('defaults', before)
    after = before
    if new != base:
        after = run(files, new)
        summary('changed ', after)
        for b, n in zip(before, after):
            key = [(r[3]['ok'], r[3].get('rocks'), r[3].get('craters')) for r in (b, n)]
            if key[0] != key[1]:
                print(f'  {b[0]}: ok/rocks/craters {key[0]} -> {key[1]}')
    if a.sheet and after:
        ims = [r[4] for r in after][::max(1, len(after) // 24)][:24]
        ims += [np.zeros_like(ims[0])] * (-len(ims) % 4)
        cv2.imwrite(a.sheet, np.vstack([np.hstack(ims[i:i + 4]) for i in range(0, len(ims), 4)]))
        print('sheet:', a.sheet)
