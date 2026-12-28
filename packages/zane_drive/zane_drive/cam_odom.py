"""The way driven, measured on the ground in the camera's pictures (sensor fusion, arena test 4; operator 2026-12-24). No ROS here.

Why: on open sand the lidar has little to hold on to, and by day it is nearly blind (17 December: 64 % of its beams come back in the room, 4-15 % outside,
minutes later). The camera is the other way round: by day the sand is full of grains, stones and prints. Two pictures of it laid on each other (parallax.py)
give the way between them, as an optical mouse does; the scale comes from the height of the lens over the ground.
Only ground nearer than 2 m counts: no walls, nothing beside the arena. Heading comes from the gyro alone.
"""
import math

import cv2
import numpy as np

from zane_drive.parallax import View

SURE = np.array([.3, .1, .01, .01, .035, .035, .035, .035])     # how far off the guess may be: m ahead, m left, rad turned, m higher, tilts in rad


def half(jpg):
    """The camera's JPEG as a grey picture of half its size (the decoder leaves the rest out: a third of the time)."""
    return cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_REDUCED_GRAYSCALE_2)


class CamOdom:
    """width: of the pictures it works with; top: share of their rows left out (level, the ground nearer than 2 m is in the lower half); tilt: deg nose down."""
    def __init__(self, cam_h=0.24, lens=(0.269, 0.0), tilt=0.0, width=768, top=0.36, far=2.0, step=0.15, turn=0.14, keep_s=1.5, alike=0.6, points=12, share=0.12):
        self.size = int(width), int(width) * 9 // 16
        self.top, self.lens = int(self.size[1] * top), np.array(lens, float)
        self.view = View(*self.size, self.top, cam_h, far=far, sure=SURE)
        self.step, self.turn, self.keep_s, self.alike, self.points, self.share = step, turn, keep_s, alike, points, share
        self.ref = None                                         # time, picture and yaw the way is measured from
        self.speed, self.tilt = 0.0, (math.radians(tilt), 0.0)  # m/s along the heading in the last pictures; nose down, clockwise (rad)
        self.why = 'nothing yet'                                # what was wrong with the last picture

    def update(self, t, grey, yaw):
        """grey: the whole picture, uint8; yaw: unwrapped rad at that moment. -> (t0, t, dx, dy): base_link went (dx, dy) m between these times, in the
        directions the gyro counts from; None: nothing to be learned from this picture."""
        if grey.shape[::-1] != self.size:
            grey = cv2.resize(grey, self.size, interpolation=cv2.INTER_AREA)
        now = self.view.ready(grey[self.top:])
        if self.ref is None or not 0 < t - self.ref[0] < self.keep_s + 0.5 or abs(yaw - self.ref[2]) > 0.5:
            self.ref, self.why = (t, now, yaw), 'new start'
            return None
        t0, old, yaw0 = self.ref
        c, s, c0, s0 = math.cos(yaw), math.sin(yaw), math.cos(yaw0), math.sin(yaw0)
        here, along = np.array([[c, s], [-s, c]]), np.array([c + c0, s + s0]) / 2        # world -> ahead, left now; the way it looked meanwhile
        arm = (here.T - np.array([[c0, -s0], [s0, c0]])) @ self.lens                     # the lens swings round
        for v in (self.speed, 0.0, 0.3):                        # it may just have stopped or set off
            k, like = self.view.line_up(now, old, (*(here @ -(v * (t - t0) * along + arm)), yaw0 - yaw, 0.0, *self.tilt, *self.tilt))
            n, share = self.view.agree if k is not None else (0, 0.0)
            if like >= self.alike and n >= self.points and share >= self.share:
                break
        else:
            self.ref, self.speed, self.why = (t, now, yaw), 0.0, f'{n} points, {share:.0%} of them agree, alike {like:.2f}'
            return None
        way = -(here.T @ k[:2]) - arm
        self.speed, self.tilt, self.why = float(way @ along) / (t - t0), tuple(0.9 * np.array(self.tilt) + 0.1 * k[4:6]), ''
        if np.hypot(*way) > self.step or abs(yaw - yaw0) > self.turn or t - t0 > self.keep_s:
            self.ref = t, now, yaw
        return t0, t, *way
