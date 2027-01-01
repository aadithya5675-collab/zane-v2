"""Numbered tags (ArUco, 4x4 dots) on the team's boards in the start zone, found in the camera's picture (operator 2027-01-01). No ROS here.

Why: by midday the lidar gets 0 to 5 % of its echoes back and sees no board, half the way is guessed, and two dumps "on the same place" were 60 and 75 cm apart
(10:47 and 11:29 on 1 January). The camera reads a tag by day, knows which board it is, and its size says how far away it stands. arena.Tags
corrects the position by it. To print: docs/ARUCO_A4.pdf."""
import math

import cv2
import numpy as np

from zane_drive.arena import NUMBERS

LENS = np.array([[982.0, 0, 768.0], [0, 982.0, 452.0], [0, 0, 1]])           # as in bench/ground_align.py
TOP, BOTTOM = 60, 600                                            # rows a tag up to 45 cm high and 0.8 m away or more can be in


class Finder:
    def __init__(self, side, cam_x, cam_h, tilt_deg):
        a = cv2.aruco
        self.side, self.cam_x, self.cam_h, self.tilt = side, cam_x, cam_h, math.radians(tilt_deg)
        words = a.getPredefinedDictionary(a.DICT_4X4_50)
        p = a.DetectorParameters() if hasattr(a, 'ArucoDetector') else a.DetectorParameters_create()              # OpenCV 4.7 and later; the Pi has 4.6
        p.cornerRefinementMethod, p.cornerRefinementWinSize = a.CORNER_REFINE_SUBPIX, 3
        p.minMarkerPerimeterRate, p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax = 0.03, 13, 13          # from 11 dots wide; one pass over the picture instead of three
        p.errorCorrectionRate = 0.0                              # no guessing: another team's tag, or gravel, is not ours
        self.find = a.ArucoDetector(words, p).detectMarkers if hasattr(a, 'ArucoDetector') else lambda g: a.detectMarkers(g, words, parameters=p)
        h = side / 2
        self.square = np.array([(-h, h, 0), (h, h, 0), (h, -h, 0), (-h, -h, 0)], np.float32)

    def look(self, grey):
        """grey: the whole picture, 1536 x 864. -> [(number, m ahead, m left of base_link)]"""
        corners, numbers, _ = self.find(grey[TOP:BOTTOM])
        out = []
        for q, n in zip(corners, () if numbers is None else numbers.ravel()):
            q = q.reshape(4, 2) + (0.0, TOP)
            if int(n) not in NUMBERS or q.min() < 3 or q[:, 0].max() > grey.shape[1] - 4:
                continue
            ok, turn, at = cv2.solvePnP(self.square, q.astype(np.float32), LENS, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            x, y, z = at.ravel()
            seen = cv2.projectPoints(self.square, turn, at, LENS, None)[0].reshape(4, 2)
            high = self.cam_h - z * math.sin(self.tilt) - y * math.cos(self.tilt)
            if np.abs(seen - q).max() < 1.5 and -0.1 - 0.05 * z < high < 0.7 + 0.05 * z:          # a real square, and where a board can be
                out.append((int(n), self.cam_x + z * math.cos(self.tilt) - y * math.sin(self.tilt), -x))
        return out
