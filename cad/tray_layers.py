"""Slices the upper tray of the "RasPi Camera V3 Module back" into flat layers (mm) for cam_mount.py: the cover snaps onto exactly this shape.
  python cad/tray_layers.py "RasPi Camera V3 Module back.3MF" cad/tray_layers.json          (needs trimesh)"""
import json, sys
import numpy as np, trimesh
m = trimesh.load(sys.argv[1], force='mesh')
def loop(z):
    e = max(m.section(plane_origin=[0, 0, z], plane_normal=[0, 0, 1]).discrete, key=lambda e: np.ptp(e, axis=0).prod())[:, :2]
    return e
area = lambda e: .5 * abs(np.dot(e[:-1, 0], e[1:, 1]) - np.dot(e[1:, 0], e[:-1, 1]))
def thin(p, tol=.02):                                           # Douglas-Peucker
    if len(p) < 3: return p
    a, d = p[0], p[-1] - p[0]; n = np.hypot(*d)
    r = np.abs(d[0] * (p[:, 1] - a[1]) - d[1] * (p[:, 0] - a[0])) / n if n > 1e-9 else np.hypot(*(p - a).T)
    k = int(r.argmax()); return np.array([p[0], p[-1]]) if r[k] < tol else np.vstack((thin(p[:k + 1]), thin(p[k:])[1:]))
out, zs = [dict(z0=-3.75, z1=1.0, loop=thin(loop(-.5)).tolist())], np.arange(1.05, 10, .1)
start, last = 1.0, loop(zs[0])
for z in [*zs[1:], None]:
    e = None if z is None else loop(z)
    if e is None or abs(area(e) - area(last)) > 1.2:
        end = 10.0 if z is None else round(z - .05, 2)
        out.append(dict(z0=start, z1=end, loop=thin(loop((start + end) / 2)).tolist())); start, last = end, e
json.dump(out, open(sys.argv[2], 'w')); print([(q['z0'], q['z1'], len(q['loop'])) for q in out])
