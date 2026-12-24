import math

import cv2
import numpy as np
import pytest
from zane_drive.parallax import View, turn

V = View(504, 280, 168)
rng = np.random.default_rng(0)
SAND = sum(cv2.resize(rng.normal(0, 1, (n, n)).astype(np.float32), (1500, 1500), interpolation=cv2.INTER_CUBIC) * a for n, a in ((60, 1.0), (200, 1.0), (700, 1.2)))   # 6 x 6 m


def picture(place, tilt, hollow=0.0, noise=1.0, V=V):
    """Sand as seen from a camera 24 cm up at place (x, y, turned left), with a disc 40 cm wide 0.8 m ahead of the origin that lies `hollow` lower."""
    x0, y0, yaw = place
    u, v = np.meshgrid(np.arange(V.size[0]), np.arange(V.size[1]))
    X, Y, Z = turn(*tilt) @ V.ray @ np.stack((u, v, np.ones_like(u))).reshape(3, -1)
    X, Y = math.cos(yaw) * X - math.sin(yaw) * Y, math.sin(yaw) * X + math.cos(yaw) * Y
    at = lambda z: (x0 + X * (z - 0.24) / np.minimum(Z, -1e-3), y0 + Y * (z - 0.24) / np.minimum(Z, -1e-3))
    (a, b), (c, d) = at(0.0), at(-hollow)
    low = np.hypot(c - 0.8, d) < 0.2
    a, b = np.where(low, c, a), np.where(low, d, b)
    img = cv2.remap(SAND, ((a + 2) * 250).reshape(u.shape).astype(np.float32), ((b + 3) * 250).reshape(u.shape).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    return np.clip(110 + 18 * img + np.random.default_rng(1).normal(0, noise, img.shape), 0, 255).astype(np.uint8), np.where(low, -hollow, 0).reshape(u.shape)


@pytest.mark.parametrize('noise', (1.0, 12.0))
def test_a_hollow_shows_by_its_shift(noise):
    now, height = picture((0, 0, 0), (0.02, 0.01), 0.05, noise)
    old, _ = picture((-0.22, 0.01, 0.02), (-0.01, 0.0), 0.05, noise)
    h, k = V.both(now, old, (-0.19, 0, 0.02, 0, 0, 0, 0, 0))                # odometry 3 cm off, tilt not known
    assert abs(math.hypot(k[0], k[1]) - 0.22) < 0.02 and np.abs(np.array(k[4:]) - (0.02, 0.01, -0.01, 0.0)).max() < 0.012
    cm = h[3] / 127.0 * 15                                                    # large windows
    height, near = height[::2, ::2], np.arange(56)[:, None] > 12
    in_it = cv2.erode((height < 0).astype(np.uint8), np.ones((7, 15), np.uint8)) > 0
    flat = near & (cv2.dilate((height < 0).astype(np.uint8), np.ones((15, 31), np.uint8)) == 0) & (h[6] > 0)
    assert abs(np.median(cm[in_it]) + 5) < 1.2 and abs(np.median(cm[flat])) < 0.5 and np.percentile(np.abs(cm[flat]), 80) < 1.2


def test_nothing_is_said_without_a_way_between_the_pictures():
    now, _ = picture((0, 0, 0), (0, 0))
    assert not V.both(now, picture((-0.02, 0, 0), (0, 0))[0], np.zeros(8))[0].any()               # it stood still
    assert not V.both(now, rng.integers(0, 255, now.shape).astype(np.uint8), (-0.2, 0, 0, 0, 0, 0, 0, 0))[0].any()        # quite another picture
