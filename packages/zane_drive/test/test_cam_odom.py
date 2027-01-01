"""The way driven, measured in the camera's pictures of the ground (cam_odom.py), on drawn sand."""
import math
from collections import deque
from types import SimpleNamespace as NS

import cv2
import numpy as np
import pytest

from test_parallax import picture
from zane_drive.cam_odom import CamOdom
from zane_drive.gyro_odom import add_yaw
from zane_drive.parallax import View

WHOLE, LENS = View(768, 432), 0.27
rng = np.random.default_rng(3)


def see(x, y, yaw, **how):
    """The picture from base_link at x, y; the rover rocks by about a degree."""
    return picture((x + LENS * math.cos(yaw), y + LENS * math.sin(yaw), yaw), rng.normal(0, 0.015, 2), V=WHOLE, **how)[0]


def test_a_way_with_a_curve_and_a_stop():
    o, x, y, yaw, at, way = CamOdom(lens=(LENS, 0.0)), -1.0, 0.0, 0.1, {}, np.zeros(2)
    for i in range(24):                                         # 5 pictures a second, 0.35 m/s, a curve in the middle, then it stands
        x, y, yaw = (x + 0.07 * math.cos(yaw), y + 0.07 * math.sin(yaw), yaw + 0.04 * (8 <= i < 14)) if i < 18 else (x, y, yaw)
        at[round(i / 5, 3)] = np.array((x, y))
        got = o.update(i / 5, see(x, y, yaw), yaw)
        if got:
            t0, t1, *d = got
            true = at[round(t1, 3)] - at[round(t0, 3)]
            assert np.hypot(*(d - true)) < 0.015, (i, d, true)
            way += np.array(d) * (o.ref[0] == t1)               # the pieces that follow on each other
        assert got or i == 0, (i, o.why)
    assert np.hypot(*(way - (at[round(o.ref[0], 3)] - at[0.0]))) < 0.01


def test_it_says_when_it_does_not_know():
    o = CamOdom(lens=(LENS, 0.0))
    o.update(0.0, see(0, 0, 0), 0.0)
    assert o.update(0.2, rng.integers(0, 255, (432, 768)).astype(np.uint8), 0.0) is None and o.why        # quite another picture
    assert o.update(0.4, see(0, 0, 0), 0.0) is None and o.update(0.6, see(0.07, 0, 0), 0.0) is not None     # and goes on with the next ones
    assert o.update(9.0, see(0.07, 0, 0), 0.0) is None                                                      # too long ago


def test_the_camera_program_tells_the_way(monkeypatch):
    """camera_hazards._measure with JPEGs of the full size at 5 a second and the gyro at 10: every second picture, in the world's directions."""
    pytest.importorskip('rclpy')
    ch = pytest.importorskip('zane_drive.camera_hazards')
    yaw, now, sent, said = 2.0, [100.0], [], []
    pics = [cv2.imencode('.jpg', cv2.resize(see(i * 0.05, 0, 0), (1536, 864)))[1].tobytes() for i in range(13)]
    log = NS(info=lambda m, **k: said.append(m), warn=lambda m, **k: said.append(m))
    me = NS(cfg=dict(cam_h=0.20, way_h=0.24, cam_x=LENS, pitch_deg=9.0, tag_cm=0.0), frame=None, yaw=deque(maxlen=40), tilts=[1], tilt=(0.0, 0.0),
            motion_pub=NS(publish=lambda m: sent.append(tuple(m.data))), get_logger=lambda: log)

    def ok():                                                   # each time round the loop 20 ms pass
        now[0] += 0.02
        i = int((now[0] - 100.0) / 0.2)
        if i < len(pics):
            me.frame = pics[i], 100.0 + 0.2 * i - 0.08
        add_yaw(me.yaw, now[0], yaw)
        return i <= len(pics)
    monkeypatch.setattr(ch.rclpy, 'ok', ok)
    monkeypatch.setattr(ch, 'time', NS(time=lambda: now[0], sleep=lambda s: None, thread_time=lambda: 0.0))
    ch.CameraHazards._measure(me)
    assert 5 <= len(sent) <= 6, (len(sent), said)
    for t0, t1, dx, dy in sent:
        far = 0.25 * (t1 - t0)                                  # 5 cm a picture
        assert math.hypot(dx - far * math.cos(yaw), dy - far * math.sin(yaw)) < 0.01, (t0, t1, dx, dy)
