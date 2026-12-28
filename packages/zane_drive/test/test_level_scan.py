import math

import numpy as np

from zane_drive.level_scan import is_sand


def test_only_what_lies_on_the_ground():
    down = math.radians(-5)
    ahead, left, back = 0.0, math.pi / 2, math.pi
    r, a = np.array([3.0, 1.5, 3.0, 3.0]), np.array([ahead, ahead, left, back])
    assert is_sand(r, a, down, 0.0, 0.28).tolist() == [True, False, False, False]         # 2 cm up; 15 cm up; level; above
    assert is_sand(r, a, 0.0, down, 0.28).tolist() == [False, False, True, False]
    assert not is_sand(np.full(720, 8.0), np.radians(np.arange(720) / 2), 0.0, 0.0, 0.28).any()          # level: nothing


def test_a_boulder_near_enough_to_matter_stays():
    # rocking by 6 deg either way, 30 cm boulder: hit at the front of the stop zone (0.92 m) it is never taken for sand
    for tilt in np.radians(np.arange(-6, 7)):
        assert not is_sand(np.array([0.92]), np.array([0.0]), tilt, 0.0, 0.28).any()
