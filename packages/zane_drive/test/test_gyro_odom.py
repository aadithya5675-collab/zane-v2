"""Position from gyro heading + lidar shift (gyro_odom.py): right on a made-up course, still when standing, silent when lost."""
import math

import numpy as np

from zane_drive.gyro_odom import GyroOdom, heading_at, on_wall, things

RNG = np.random.default_rng(0)
POSTS = np.array([[2.0, 1.0], [3.5, -1.2], [5.0, 0.8], [1.0, -1.5], [6.0, -0.5], [4.2, 2.0]])


def scan(x, y, th, empty=False, size=0.05, step=1.5):
    """What the lidar sees of three walls and six posts (radius size), 1 cm noise, rover frame."""
    a = np.radians(np.arange(0, 360, step)) + th
    ux, uy = np.cos(a), np.sin(a)
    with np.errstate(divide='ignore', invalid='ignore'):
        r = np.where(uy > 0, (3.0 - y) / uy, np.where(uy < 0, (-3.0 - y) / uy, np.inf))
        r = np.minimum(r, np.where(ux > 0, (8.0 - x) / ux, np.inf))
    for px, py in POSTS - (x, y):
        t = px * ux + py * uy
        d2 = px ** 2 + py ** 2 - t ** 2
        r = np.where((t > 0) & (d2 < size ** 2), np.minimum(r, t - np.sqrt(np.maximum(size ** 2 - d2, 0))), r)
    ok = r < 8.0
    r = r[ok] + RNG.normal(0, 0.01, ok.sum())
    p = np.column_stack((r * ux[ok], r * uy[ok]))
    p = p[RNG.random(len(p)) < 0.6]
    c, s = math.cos(th), math.sin(th)
    return (p @ np.array([[c, -s], [s, c]]))[:0 if empty else None]


def drive(odo, x, y, th, us, v, w, n, empty=False, **look):
    for _ in range(n):
        x, y, th = x + v * 0.077 * math.cos(th), y + v * 0.077 * math.sin(th), th + w * 0.077
        got = odo.update(scan(x, y, th, empty, **look), th, us, 0.077)
    return x, y, th, got


def test_drive_turn_drive():
    odo = GyroOdom(walls=True)
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    x, y, th, _ = drive(odo, 0.0, 0.0, 0.0, 230.0, 0.45, 0.0, 80)                # 2.8 m ahead, slower than on the floor (sand)
    x, y, th, _ = drive(odo, x, y, th, 0.0, 0.0, 0.8, 25)                        # 88 deg on the spot
    x, y, th, got = drive(odo, x, y, th, 230.0, 0.45, 0.0, 40)                   # 1.4 m
    assert math.hypot(got[0] - x, got[1] - y) < 0.08, (got, x, y)


def test_wheels_turning_in_one_place_do_not_count():
    odo = GyroOdom(walls=True)
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    *_, got = drive(odo, 0.0, 0.0, 0.0, 200.0, 0.0, 0.0, 60)
    assert math.hypot(got[0], got[1]) < 0.05, got
    *_, got2 = drive(odo, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 60)                      # standing: frozen
    assert got2 == got


def test_says_when_it_is_lost():
    odo = GyroOdom(walls=True)
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    x, y, th, _ = drive(odo, 0.0, 0.0, 0.0, 230.0, 0.45, 0.0, 20)
    assert odo.matched and odo.lost_s == 0.0
    x, y, th, _ = drive(odo, x, y, th, 230.0, 0.45, 0.0, 45, empty=True)         # nothing comes back any more
    assert not odo.matched and odo.lost_s > odo.max_lost_s
    x, y, th, _ = drive(odo, x, y, th, 230.0, 0.45, 0.0, 3)
    assert odo.matched and odo.lost_s == 0.0                                     # and finds itself again
    x, y, th, _ = drive(odo, x, y, th, 230.0, 0.45, 0.0, 45, empty=True)
    assert odo.lost_s > odo.max_lost_s
    drive(odo, x, y, th, 0.0, 0.0, 0.0, 3, empty=True)                           # standing it is no more lost, whatever it sees (was: silent for good)
    assert odo.lost_s == 0.0


def test_guessed_places_do_not_get_on_the_map():
    odo = GyroOdom(walls=True)
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    x, y, th, _ = drive(odo, 0.0, 0.0, 0.0, 230.0, 0.45, 0.0, 20)
    last = odo.last_key
    drive(odo, x, y, th, 230.0, 0.45, 0.0, 20, empty=True)
    assert odo.lost_s > 1.0 and odo.last_key is last


def test_walls_are_left_out_and_rocks_are_enough():
    p = scan(0.5, 0.3, 0.4, size=0.2, step=0.5)
    c, s = math.cos(0.4), math.sin(0.4)
    w = p @ np.array([[c, s], [-s, c]]) + (0.5, 0.3)
    wall, rock = (np.abs(np.abs(w[:, 1]) - 3.0) < 0.05) | (np.abs(w[:, 0] - 8.0) < 0.05), np.hypot(*(w[:, None] - POSTS).T).min(0) < 0.25
    gone = on_wall(p)
    assert gone[wall].mean() > 0.97 and gone[rock].mean() < 0.1, (gone[wall].mean(), gone[rock].mean())
    odo, look = GyroOdom(), dict(size=0.2, step=0.5)
    odo.update(scan(0, 0, 0, **look), 0.0, 0.0, 0.077)
    x, y, th, _ = drive(odo, 0.0, 0.0, 0.0, 230.0, 0.45, 0.0, 40, **look)
    x, y, th, _ = drive(odo, x, y, th, 0.0, 0.0, 0.8, 25, **look)
    *_, got = drive(odo, x, y, th, 230.0, 0.45, 0.0, 30, **look)
    x, y = x + 30 * 0.45 * 0.077 * math.cos(th), y + 30 * 0.45 * 0.077 * math.sin(th)
    assert odo.lost_s == 0.0 and math.hypot(got[0] - x, got[1] - y) < 0.1, (got, x, y)


def test_two_rocks_are_enough_and_one_point_is_not():
    rocks = np.array([[3.0, 1.2], [4.5, -1.5]])

    def look(x, y, n=6):
        a = np.linspace(-1, 1, n)
        return np.vstack([(p - (x, y)) * (1 - 0.18 / np.hypot(*(p - (x, y)))) + np.outer(a, 0.15 * np.array([-(p - (x, y))[1], (p - (x, y))[0]]) / np.hypot(*(p - (x, y)))) for p in rocks])
    odo = GyroOdom()
    for i in range(60):
        got = odo.update(look(0.035 * i, 0.0) + RNG.normal(0, 0.01, (12, 2)), 0.0, 230.0 if i else 0.0, 0.077)
    assert odo.matched and abs(got[0] - 0.035 * 59) < 0.06 and abs(got[1]) < 0.06, got
    odo.update(np.vstack((look(0.035 * 60, 0.0)[:1], RNG.uniform(-3, 3, (9, 2)))), 0.0, 230.0, 0.077)
    assert not odo.matched and odo.lost_s > 0


def test_gyro_fault():
    odo = GyroOdom(walls=True)
    th = 0.0
    for i in range(60):                                                          # it turns, the gyro says it does not
        th += 0.06
        odo.update(scan(0, 0, th), 0.0, 0.0, 0.077)
    assert odo.fault
    odo = GyroOdom(walls=True)
    for i in range(100):                                                         # a few at a time, over a second apart: no
        th += 0.06
        odo.update(scan(0, 0, th, empty=i % 25 > 11), 0.0, 0.0, 0.077)
        assert not odo.fault
    assert odo.contra


def test_heading_in_the_middle_of_the_scan():
    yaw = [(0.0, 0.0), (0.1, 0.1), (0.2, 0.3)]
    assert abs(heading_at(yaw, 0.15) - 0.2) < 1e-9 and abs(heading_at(yaw, 0.25) - 0.4) < 1e-9 and abs(heading_at(yaw, 9.0) - 0.6) < 1e-9


def test_the_middle_of_a_dome_stays_when_the_scan_cuts_it_higher():
    lidar, at = np.array([0.0, 0.053]), np.array([[2.0, 1.0], [-2.5, 0.06], [1.0, -2.0]])           # one of them where the scan begins and ends
    for size in (0.10, 0.15, 0.25):
        a = np.radians(np.arange(-180, 180, 0.5))
        u, r = np.column_stack((np.cos(a), np.sin(a))), np.full(720, np.inf)
        for c in at - lidar:
            t = u @ c
            d2 = c @ c - t ** 2
            r = np.where((t > 0) & (d2 < size ** 2), np.minimum(r, t - np.sqrt(np.maximum(size ** 2 - d2, 0))), r)
        got = things(r[r < 9, None] * u[r < 9] + lidar, lidar)
        assert len(got) == 3 and np.hypot(*(got[:, None, :2] - at).T).min(0).max() < 0.02, (size, got)


def test_landmarks_steady_the_position_when_the_rims_move():
    """The rover rocks, so the lidar cuts the domes at another height all the time: 5 cm more or less of a radius of 15."""
    err = []
    for marks in (False, True):
        odo, rng, x, y, th, tilt = GyroOdom(marks=marks), np.random.default_rng(3), 0.0, 0.0, 0.0, 0.0
        for i in range(330):
            tilt = 0.9 * tilt + rng.normal(0, 0.02)
            v, w = (0.0, 0.0) if i < 30 else (0.0, 0.6) if 150 <= i < 180 else (0.25, 0.0)
            x, y, th = x + v * 0.077 * math.cos(th), y + v * 0.077 * math.sin(th), th + w * 0.077
            got = odo.update(scan(x, y, th, size=max(0.15 + tilt, 0.03), step=0.5), th, 200.0 if v else 0.0, 0.077)
            err.append(math.hypot(got[0] - x, got[1] - y))
    assert np.mean(err[330:]) < 0.75 * np.mean(err[:330]), (np.mean(err[:330]), np.mean(err[330:]))
