"""Camera tilt from the lidar's own laser line (2026-12-23). The Pi camera is a NoIR one: at dusk or indoors it sees the 785 nm line the
RPLIDAR draws on things. That line lies in the scan plane, whose height and distances are known, so its rows give the camera's pitch and
roll against the lidar to a fraction of a degree. No drive needed: any run with frames:=true in dim light.

  python bench/cam_laser_calib.py BAG_DIR FRAMES_DIR [sheet.jpg]      -> pitch (+ = nose down), roll (+ = picture turned clockwise)
"""
import glob
import os
import sys
from pathlib import Path

import cv2
import numpy as np

FX, CX, CY = 982.0, 768.0, 452.0
CAM_X, CAM_Z, LID = 0.2225, 0.225, (0.0, 0.0, 0.28, -0.400)       # camera and lidar (x, y, z, yaw) in base_link
LAG = 0.08                                                        # frame stamps are arrival times


def line_pixels(img):
    """(u, v) of the laser line: per column the strongest thin bright ridge, kept where it stands out."""
    g = img.astype(np.float32).max(axis=2)
    ridge = g - np.maximum(np.roll(g, 7, 0), np.roll(g, -7, 0))    # brighter than 7 px above and below
    ridge = cv2.blur(ridge, (9, 1))
    ridge[:150], ridge[-120:] = 0, 0
    v = ridge.argmax(axis=0)
    ok = ridge[v, np.arange(g.shape[1])] > max(14.0, 0.25 * np.percentile(ridge.max(axis=0), 90))
    return np.where(ok)[0], v[ok]


def project(pts, pitch, roll):
    """base_link points -> pixels for a camera nose-down by pitch, picture turned by roll (rad)."""
    x, y, z = pts[:, 0] - CAM_X, pts[:, 1], pts[:, 2] - CAM_Z
    f = x * np.cos(pitch) - z * np.sin(pitch)
    d = -x * np.sin(pitch) - z * np.cos(pitch)                    # down in the picture
    r = -y
    a, b = r / f, d / f
    c, s = np.cos(roll), np.sin(roll)
    return FX * (c * a - s * b) + CX, FX * (s * a + c * b) + CY, f


def fit(u, v, pts):
    """Coarse grid, then finer, on the median row error of the line pixels against the projected scan."""
    best = (1e9, 0.0, 0.0)
    for span, step in ((8.0, 1.0), (1.2, 0.2), (0.25, 0.05)):
        p0, r0 = best[1], best[2]
        for p in np.arange(p0 - span * (3 if span > 5 else 1), p0 + span * (3 if span > 5 else 1) + 1e-9, step):
            for r in np.arange(r0 - span, r0 + span + 1e-9, step):
                pu, pv, f = project(pts, np.radians(p), np.radians(r))
                k = f > 0.15
                o = np.argsort(pu[k])
                if k.sum() < 20:
                    continue
                e = np.abs(np.interp(u, pu[k][o], pv[k][o]) - v)
                m = float(np.mean(np.minimum(e, 12.0)))
                if m < best[0]:
                    best = (m, p, r)
    return best


def main(bag, frames, sheet=None):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    scans = []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as h:
        for c, _, raw in h.messages(connections=[c for c in h.connections if c.topic == '/scan_raw']):
            m = h.deserialize(raw, c.msgtype)
            r = np.asarray(m.ranges, float)
            a = m.angle_min + np.arange(len(r)) * m.angle_increment + LID[3]
            ok = np.isfinite(r) & (r > 0.15) & (r < 9.0)
            p = np.column_stack((LID[0] + r[ok] * np.cos(a[ok]), LID[1] + r[ok] * np.sin(a[ok]), np.full(ok.sum(), LID[2])))
            q = p[(p[:, 0] > CAM_X + 0.2) & (np.abs(p[:, 1]) < 1.1 * p[:, 0])]
            scans.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, q))
    t = np.array([s[0] for s in scans])
    out, tiles = [], []
    for f in sorted(glob.glob(os.path.join(frames, '*.jpg'))):
        tf = int(os.path.basename(f)[:-4]) * 1e-9 - LAG
        i = int(np.abs(t - tf).argmin())
        if abs(t[i] - tf) > 0.1 or len(scans[i][1]) < 40:
            continue
        img = cv2.imread(f)
        u, v = line_pixels(img)
        if len(u) < 250:
            continue
        e, p, r = fit(u, v, scans[i][1])
        if e < 5.0:
            out.append((tf, p, r, e, len(u)))
            if sheet and len(tiles) < 12 and len(out) % 4 == 1:
                pu, pv, fw = project(scans[i][1], np.radians(p), np.radians(r))
                img = np.clip(img.astype(np.float32) * 3, 0, 255).astype(np.uint8)
                for a, b in zip(pu, pv):
                    if 0 <= a < 1536 and 0 <= b < 864:
                        cv2.circle(img, (int(a), int(b)), 5, (0, 255, 0), 1)
                tiles.append(cv2.resize(img, (480, 270)))
    a = np.array(out).reshape(-1, 5)
    if len(a):
        q = lambda k: (np.median(a[:, k]), np.percentile(a[:, k], 16), np.percentile(a[:, k], 84))
        print(f'{os.path.basename(bag)}: {len(a)} frames  pitch {q(1)[0]:+.2f} ({q(1)[1]:+.2f}..{q(1)[2]:+.2f})  '
              f'roll {q(2)[0]:+.2f} ({q(2)[1]:+.2f}..{q(2)[2]:+.2f})  row error {np.median(a[:, 3]):.1f} px')
    else:
        print(f'{os.path.basename(bag)}: no usable laser line')
    if sheet and tiles:
        while len(tiles) % 3:
            tiles.append(np.zeros_like(tiles[0]))
        cv2.imwrite(sheet, np.vstack([np.hstack(tiles[k:k + 3]) for k in range(0, len(tiles), 3)]))
    return a


if __name__ == '__main__':
    main(*sys.argv[1:4])
