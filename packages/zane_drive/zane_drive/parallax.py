"""What two pictures taken a little apart tell about the height of the ground (2026-12-23). No ROS here.

Laid over each other on the ground plane, flat sand matches itself and a hole or a stone shifts. That is geometry, not looks: with the pictures lined up
exactly, bare ground in the rover's own yard photos reads 0.1 cm off and a 4 cm hole reads 3.9 cm 60 cm away. But 0.3 deg of tilt more or less is 2 cm,
and the rover rocks by 1.7: so the line-up comes from the sand's own texture, position and tilt are only where the search begins.
The depth network gets the result as a hint beside the picture (train/export_da3.py); what is a crater is read off its depth picture alone."""
import math

import cv2
import numpy as np

CAM = dict(fx=982.0, cx=768.0, cy=452.0, w=1536, h=864)      # the full picture
UP = np.linspace(-0.12, 0.12, 17)                            # heights tried, m
SURE = np.array([.05, .03, .01, .01, .035, .035, .035, .035])        # how far off the place and tilt it begins with may be: m, m, rad, m, rad

HALF = np.array([[2, 0, .5], [0, 2, .5], [0, 0, 1]])         # pixel of the half-size picture -> of the full one
ALIKE, APART = 0.45, 0.08                                    # less alike when laid on each other, or less than 8 cm apart: nothing to learn from them


def turn(p, r):
    """Viewing rays (right, down, 1) -> ahead, left, up. p nose down, r clockwise, rad."""
    cp, sp, cr, sr = math.cos(p), math.sin(p), math.cos(r), math.sin(r)
    return np.array([[sr * sp, -cr * sp, cp], [-cr, -sr, 0.0], [sr * cp, -cr * cp, -sp]])


def even(im, soft):
    """Smoothed, light and contrast made the same everywhere."""
    f, n = cv2.GaussianBlur(im.astype(np.float32), (0, 0), soft), int(20 * soft + 12) | 1
    f -= cv2.blur(f, (n, n))
    return f / (np.sqrt(cv2.blur(f * f, (2 * n, 2 * n))) + 1)


class View:
    """The rows from top on of a picture w x h (the whole one) that both pictures are given in."""
    def __init__(self, w, h, top=0, cam_h=0.24, cam=CAM, far=4.8, sure=SURE):
        sx, sy = w / cam['w'], h / cam['h']
        self.size, self.cam_h, self.low, self.sure = (w, h - top), cam_h, -cam_h / far, sure           # far: m, what of the ground it looks at
        self.pix = np.array([[cam['fx'] * sx, 0, cam['cx'] * sx - .5], [0, cam['fx'] * sy, cam['cy'] * sy - .5 - top], [0, 0, 1]])
        self.ray = np.linalg.inv(self.pix)
        self.wins = [(max(int(w / n) | 1, 3), max(int(w / 2 / n) | 1, 3)) for n in (48, 19)]             # what hint() compares, in the half-size picture

    def plane(self, k, up=0.0):
        """Rays of points that lie `up` over the ground -> their rays in the earlier picture. k: place of the earlier camera seen from this one (ahead,
        left, turned left, higher) and the tilt of both (nose down, roll)."""
        x, y, yaw, dh, p0, r0, p1, r1 = k
        c, s = math.cos(yaw), math.sin(yaw)
        go = (up - self.cam_h) * np.eye(3) + np.outer((-x, -y, -dh), (0, 0, 1.0))
        return turn(p1, r1).T @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1.0]]) @ go @ turn(p0, r0)

    def laid(self, old, k, up=0.0, small=False):
        """The earlier picture as it would look from here if all of it lay `up` over the ground. small: both at half size."""
        H = self.pix @ self.plane(k, up) @ self.ray
        size = old.shape[::-1]
        return cv2.warpPerspective(old, np.linalg.inv(HALF) @ H @ HALF if small else H, size, flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)

    def ground(self, k, small=False):
        """What shows ground nearer than `far` with this tilt."""
        w, h = (v >> small for v in self.size)
        a, b, c = ((turn(k[4], k[5]) @ self.ray)[2] @ (HALF if small else np.eye(3)))
        return a * np.arange(w) + b * np.arange(h)[:, None] + c < self.low

    def ready(self, im):
        """What line_up needs of a grey picture, for one that is used more than once: light and contrast evened, half size (exact, then as a picture) and full size."""
        half = even(cv2.resize(im, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA), 1.5)
        return half, *(np.clip(v * 40 + 128, 0, 255).astype(np.uint8) for v in (half, even(im, 1.0)))

    def line_up(self, now, old, guess, least=25):
        """now, old: grey uint8 (or ready()), guess: k as odometry and the last tilt have it -> (k, how alike both pictures then are: 1 = the same), or
        (None, 0.0). First at half size with large windows, so that it works in the noise of dusk too, then sharp."""
        k0 = np.asarray(guess, float)
        k, (now, old) = None, (v if isinstance(v, tuple) else self.ready(v) for v in (now, old))
        for small, win, near in ((True, (25, 15), 0.75), (False, (21, 15), 0.7)):
            a, b = (v[1 if small else 2] for v in (now, old))
            start, how = k0 if k is None else k, dict(winSize=win, maxLevel=2 if small else 1, criteria=(3, 12, 0.02))
            pts = cv2.goodFeaturesToTrack(a, 200, 0.01, self.size[0] // (100 if small else 50), mask=self.ground(start, small).astype(np.uint8), blockSize=3 if small else 7)
            if pts is None or len(pts) < least:
                break
            there = self.laid(b, start, small=small)
            q, ok, _ = cv2.calcOpticalFlowPyrLK(a, there, pts, None, **how)
            back, ok2, _ = cv2.calcOpticalFlowPyrLK(there, a, q, None, **how)
            ok = (ok[:, 0] > 0) & (ok2[:, 0] > 0) & (np.hypot(*(back - pts)[:, 0].T) < near)
            if ok.sum() < least:
                break
            k = self._fit(*((v[ok, 0] * 2 + 0.5 if small else v[ok, 0]) for v in (pts, q)), start, k0)
        if k is None:
            return None, 0.0
        a, b = now[0], self.laid(old[0], k, small=True)
        m = self.ground(k, True) & (self.laid(np.ones_like(a), k, small=True) > 0.99)
        return k, float(np.corrcoef(a[m], b[m])[0, 1]) if m.sum() > m.size / 8 else 0.0

    def both(self, now, old, guess):
        """-> (hint of this picture, all 0 if they cannot be laid on each other or are too close, k or None)"""
        k, like = self.line_up(now, old, guess)
        if k is None or not like >= ALIKE or math.hypot(k[0], k[1]) < APART:            # (nan: one of them is all black)
            return np.zeros((7, self.size[1] // 2, self.size[0] // 2), np.int8), None
        return self.hint(now, old, k), k

    def _fit(self, p, q, k, k0):
        """The 8 numbers that lay the points q (of the earlier picture as laid with k) on p; single points that move otherwise do not count."""
        one = np.ones((len(p), 1))
        a, b = np.hstack((p, one)) @ self.ray.T, np.hstack((q, one)) @ (self.pix @ self.plane(k) @ self.ray).T
        b = b[:, :2] / b[:, 2:]                                 # its pixel in the earlier picture itself

        def off(k):
            v = a @ (self.pix @ self.plane(k)).T
            return (v[:, :2] / v[:, 2:] - b).T.ravel()
        for _ in range(12):
            r = off(k)
            J = np.stack([(off(k + d) - r) / 1e-5 for d in np.eye(8) * 1e-5], 1)
            e = np.hypot(*r.reshape(2, -1))
            far = max(1.5 * 1.48 * np.median(e), 0.2)
            w = np.tile(1 / (1 + (e / far) ** 2) ** 2, 2) / far ** 2
            d = np.linalg.solve((J.T * w) @ J + np.diag(1 / self.sure ** 2), -(J.T * w) @ r - (k - k0) / self.sure ** 2)
            k = k + d
            if np.abs(d).max() < 1e-5:
                break
        self.agree = int((e < 1.0).sum()), float((e < 1.0).mean())              # points that move as the ground does: how many, what share
        return k

    def hint(self, now, old, k):
        """-> int8 (7, rows / 2, w / 2), what goes into the network. For small windows (4 x 2 deg: sharp) and for large ones (10 x 5 deg: still sure in the noise
        of dusk): height of the ground as the shift shows it (127 = 15 cm up), how well both pictures agree there (127 = the same), by how much better than
        at the other heights. Last: how far 1 cm moves there (127 = 2 pixels and more). All 0: nothing known."""
        a, b = even(now, 0.8), even(old, 0.8)
        a = cv2.resize(a, None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA)
        stack = [a, a * a]
        for up in UP:
            w = cv2.warpPerspective(b, self.pix @ self.plane(k, up) @ self.ray @ HALF, a.shape[::-1], flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
            stack += w, w * w, a * w
        out = []
        for win in self.wins:
            ma, aa, *m = (cv2.blur(v, win) for v in stack)
            C = np.stack([(aw - ma * mw) / np.sqrt(np.maximum((aa - ma * ma) * (ww - mw * mw), 1e-4)) for mw, ww, aw in zip(*[iter(m)] * 3)])
            i = np.clip(C.argmax(0), 1, len(UP) - 2)[None]
            lo, best, hi = (np.take_along_axis(C, i + d, 0)[0] for d in (-1, 0, 1))
            high = UP[i[0]] + (UP[1] - UP[0]) / 2 * np.clip((lo - hi) / np.minimum(lo - 2 * best + hi, -1e-6), -1, 1)
            out += np.where(best > 0.1, high, 0) / 0.15, best, best - C.mean(0)             # smooth sand is no deep hole
        x, y = np.meshgrid(np.arange(a.shape[1]), np.arange(a.shape[0]))
        at = HALF @ np.stack((x, y, np.ones_like(x))).reshape(3, -1)
        (u0, v0), (u1, v1) = ((q[:2] / q[2]).reshape(2, *a.shape) for q in (self.pix @ self.plane(k, z) @ self.ray @ at for z in (0.0, 0.01)))
        seen = self.ground(k, True) & (u0 > 0) & (u0 < self.size[0] - 1) & (v0 > 0) & (v0 < self.size[1] - 1)
        return (127 * np.where(seen, np.stack((*out, np.hypot(u1 - u0, v1 - v0) / 2)), 0).clip(-1, 1)).astype(np.int8)
