"""The numbered tags on the boards: read from a drawn picture, and what the position makes of them."""
import math

import cv2
import numpy as np
import pytest

from zane_drive import tags
from zane_drive.arena import Tags, places
from zane_drive.goal import from_odom, to_odom, wrap

CAM_X, CAM_H, TILT = 0.2225, 0.225, 10.0
CFG = {'arena_back': 0.95, 'arena_left': 0.9, 'arena_long': 9.0, 'arena_wide': 5.0, 'board_back_1': 2.0, 'board_back_2': 0.0, 'board_left_1': 0.6, 'board_left_2': 0.0,
       'board_back_off': 0.2, 'board_left_off': 0.3}


def picture(number, ahead, left, aside=0.0, side=0.18, high=0.28):
    """The camera's picture of one printed tag: its middle so far ahead and left of base_link, its face turned aside by so much (rad)."""
    a = cv2.aruco
    words = a.getPredefinedDictionary(a.DICT_4X4_50)
    tag = (a.generateImageMarker if hasattr(a, 'generateImageMarker') else a.drawMarker)(words, number, 240)
    sheet = np.full((320, 320), 235, np.uint8)
    sheet[40:280, 40:280] = np.where(tag > 0, 235, 25)
    h, face = side / 2 * 320 / 240, math.atan2(left, ahead) + aside
    corners = [(ahead - CAM_X + s * h * math.sin(face), left - s * h * math.cos(face), high + up * h) for s, up in ((-1, 1), (1, 1), (1, -1), (-1, -1))]          # left of the picture first
    t, px = math.radians(TILT), []
    for x, y, z in corners:
        z -= CAM_H
        deep, down = x * math.cos(t) - z * math.sin(t), -x * math.sin(t) - z * math.cos(t)
        px.append((768 - 982 * y / deep, 452 + 982 * down / deep))
    m = cv2.getPerspectiveTransform(np.float32([(0, 0), (320, 0), (320, 320), (0, 320)]), np.float32(px))
    grey = np.full((864, 1536), 150, np.uint8)
    return cv2.warpPerspective(sheet, m, (1536, 864), grey, cv2.INTER_AREA, cv2.BORDER_TRANSPARENT)


@pytest.mark.parametrize('number, ahead, left, aside', [(21, 1.2, 0.1, 0.0), (11, 2.5, -0.9, 0.5), (22, 3.5, 0.6, -0.4), (12, 4.5, -1.2, 0.2)])
def test_reads_which_board_and_where(number, ahead, left, aside):
    (n, x, y), = tags.Finder(0.18, CAM_X, CAM_H, TILT).look(picture(number, ahead, left, aside))
    assert n == number and math.hypot(x - ahead, y - left) < 0.015 + 0.01 * ahead, (x, y)


def test_other_tags_and_things_up_in_the_air_are_not_ours():
    f = tags.Finder(0.18, CAM_X, CAM_H, TILT)
    assert f.look(picture(7, 2.0, 0.0)) == [] and f.look(picture(21, 3.0, 0.0, high=1.05)) == [] and f.look(np.full((864, 1536), 150, np.uint8)) == []


def test_the_position_comes_back():
    """Two minutes of guessing put it 50 cm and 3 deg off: after some looks at one tag, as noisy as in the pictures of 1 January, it knows the place again, sideways
    as well as one tag can tell it from a turn (13 cm is 3 deg at 2.5 m)."""
    rng, t, start = np.random.default_rng(1), Tags(CFG), (1.0, 2.0, 0.3)
    first = start
    board = dict(zip((11, 21), places(CFG)[:, :2]))
    t.begin(0.0, start)
    for k in range(12):
        true = (0.05, -2.6 + 0.1 * k, math.radians(92.0))             # on the way from the dump to the start
        odo = (*to_odom(first, (true[0] + 0.35, true[1] - 0.35)), first[2] + true[2] + math.radians(3.0))
        dx, dy = board[21] - true[:2]
        seen = [(21, math.cos(true[2]) * dx + math.sin(true[2]) * dy + rng.normal(0, 0.04), -math.sin(true[2]) * dx + math.cos(true[2]) * dy + rng.normal(0, 0.03))]
        start = t.look(120.0 + 0.4 * k, start, odo, seen) or start
        now = from_odom(start, odo[:2])
    assert math.dist(now, true[:2]) < 0.15 and abs(now[1] - true[1]) < 0.05 and abs(math.degrees(wrap(odo[2] - start[2] - true[2]))) < 3.0, (now, true)


def test_one_that_cannot_be_there_changes_nothing():
    t = Tags(CFG)
    t.begin(0.0, (0.0, 0.0, 0.0))
    assert t.look(1.0, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2), [(21, 2.9, 0.0)]) is None             # 0.6 m ahead by its place
    assert t.look(1.4, (0.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2), [(12, 2.9, 0.0)]) is None             # there is no board 12
