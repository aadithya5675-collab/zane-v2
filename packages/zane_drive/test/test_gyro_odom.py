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


def steps(odo, us, v, n, say, share=1.0, t=0.0, x=0.0):
    """n scans without an echo, 1 m ahead in all; the camera (share: how much of the way it reads) says every fifth scan how far it went, 0.3 s late."""
    past = []
    for i in range(n):
        t, x = t + 0.077, x + v * 0.077
        got = odo.update(np.zeros((0, 2)), 0.0, us, 0.077, t)
        past.append((t, x))
        if say and i >= 9 and i % 5 == 0:
            (t0, x0), (t1, x1) = past[i - 9], past[i - 4]
            assert odo.camera(t0, t1, share * (x1 - x0), 0.0)
    return got, x


def test_the_camera_measures_the_way_where_the_lidar_sees_nothing():
    for v in (0.28, 0.12):                                                       # as fast as this power usually takes it, and in deep sand
        blind, seeing = GyroOdom(), GyroOdom()
        for o in (blind, seeing):
            o.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
        got, x = steps(blind, 180.0, v, 90, False)
        assert blind.lost_s > blind.max_lost_s and (v == 0.28 or abs(got[0] - x) > 0.5)
        got, x = steps(seeing, 180.0, v, 90, True)
        assert abs(got[0] - x) < 0.04 and seeing.lost_s < 1.0, (v, got, x)       # it goes on all the time, and is right


def test_what_the_camera_cannot_have_seen_is_not_believed():
    odo = GyroOdom()
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    got, x = steps(odo, 180.0, 0.28, 40, False)
    t = odo.track[-1][0]
    for wrong in ((t - 0.5, t - 0.1, 0.6, 0.0), (t - 0.5, t - 0.1, -0.1, 0.0), (t - 0.5, t - 0.1, 0.1, 0.1),       # too far for the motors, backwards, sideways
                  (t - 9.0, t - 0.1, 0.1, 0.0), (t + 1.0, t + 1.5, 0.1, 0.0)):                                     # older than the track; not yet
        assert not odo.camera(*wrong)
    assert odo.xy[0] == got[0]
    got, _ = steps(odo, 0.0, 0.0, 40, False, t=t)                                # standing: its noise does not move the position
    t = odo.track[-1][0]
    assert not odo.camera(t - 1.0, t - 0.2, 0.004, 0.003) and tuple(odo.xy) == got[:2]


def test_the_camera_and_the_lidar_share_the_way():
    odo = GyroOdom(walls=True, cam_share=0.5)
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077, 0.0)
    x = 0.0
    for i in range(1, 60):
        x += 0.45 * 0.077
        got = odo.update(scan(x, 0, 0), 0.0, 230.0, 0.077, i * 0.077)
        if i > 12 and i % 5 == 0:                                                # a lens believed too low reads 10 % too little
            assert odo.camera((i - 9) * 0.077, (i - 4) * 0.077, 0.9 * 5 * 0.45 * 0.077, 0.0)
    assert 0.90 < got[0] / x < 0.99 and odo.matched, (got, x)


def test_pictures_compared_with_the_same_earlier_one_count_once():
    odo = GyroOdom(walls=True, cam_share=0.5)
    for i in range(30):
        odo.update(scan(i * 0.02, 0, 0), 0.0, 180.0 * (i > 0), 0.077, i * 0.077)
    t0, own = odo.track[8][0], [np.hypot(*(odo.track[i][1:3] - odo.track[8][1:3])) for i in (12, 17, 22)]
    for i in (12, 17, 22):
        assert odo.camera(t0, odo.track[i][0], (i - 8) * 0.016, 0.0)             # a fifth too little each time
    way = np.hypot(*(odo.track[22][1:3] - odo.track[8][1:3]))
    assert abs(way - (own[2] + 14 * 0.016) / 2) < 0.002, (way, own)              # half and half, not the camera's


def test_a_turn_on_the_spot_is_not_a_drive():
    odo = GyroOdom()
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    got, _ = steps(odo, 180.0, 0.28, 40, True)                                   # the lidar sees nothing, the camera has just measured 0.28 m/s
    t = odo.track[-1][0]
    for i in range(1, 21):
        x, y, _ = odo.update(np.zeros((0, 2)), i * 0.08, 0.0, 0.077, t + i * 0.077)
    round_it = np.array([-0.12 * (math.cos(1.6) - 1), -0.12 * math.sin(1.6)]) * -1
    assert np.hypot(*(np.array([x, y]) - got[:2] - round_it)) < 0.09, (x - got[0], y - got[1], round_it)


def test_the_camera_sees_that_it_is_stuck():
    odo = GyroOdom()
    odo.update(scan(0, 0, 0), 0.0, 0.0, 0.077)
    got, _ = steps(odo, 180.0, 0.28, 6, False)
    assert not odo.seen() and odo.lost_s > 0                                     # no camera yet: a guess
    before, _ = steps(odo, 180.0, 0.0, 30, True, t=odo.track[-1][0], x=odo.xy[0])
    after, _ = steps(odo, 180.0, 0.0, 30, True, t=odo.track[-1][0], x=odo.xy[0])
    assert odo.seen() and abs(after[0] - before[0]) < 0.01                       # measured: full power and it does not move
