"""The TF-Luna looking straight ahead: the rule (hazard_map.Straight) on made-up sand, and the reader."""
import math

import numpy as np
import pytest

from zane_drive import luna, tof
from zane_drive.hazard_map import CRATER, HazardMap, Straight


def drive(pits, marks, act=True, rock=0.0):
    """5 m straight ahead over sand with pits (x, y, radius, depth), the nose going up by rock (rad) and down again; the camera has marked craters at marks (x, y)
    -> the map, the sensor, what is left of the marks, what it says"""
    m, s, odom, noses, rows = HazardMap(), Straight(), [], [], []
    disc = np.stack(np.meshgrid(np.arange(-.15, .16, .05), np.arange(-.15, .16, .05)), -1).reshape(-1, 2)
    m.add(0.0, (0, 0, 0), [(CRATER, disc + q, -0.05) for q in marks for _ in range(3)], np.zeros((0, 2)))
    high, back, reach, rng = tof.BEAMS['luna'][2] / 100 * math.sin(s.DOWN), s.LENS - tof.REAR, np.arange(0.2, 2.5, 0.005), np.random.default_rng(1)
    for k in range(800):                                            # 16 s, 50 readings a second
        t, up = k / 50, rock * math.sin(k / 40) ** 2
        odom.append((t, 0.3 * t, 0.0, 0.0)), noses.append((t, up))
        x = 0.3 * t + tof.REAR + back * math.cos(up) - high * math.sin(up) + reach * math.cos(s.DOWN - up)
        z = back * math.sin(up) + high * math.cos(up) - reach * math.sin(s.DOWN - up)
        sand = np.zeros(len(reach))
        for px, py, r, deep in pits:
            sand[np.hypot(x - px, py) < r] = -deep
        rows.append((t, 100 * float(reach[(z <= sand).argmax()]) + rng.normal(0, 1)))
        if len(rows) == 10:
            s.look(rows, noses[-50:], odom[-50:], m)
            rows = []
    return m, s, *s.keep(m, m.points(CRATER), act)


there = lambda p, q: bool(len(p)) and np.hypot(*(p - q).T).min() < 0.15


@pytest.mark.parametrize('rock', (0.0, 0.07))                       # 4 deg
def test_it_confirms_removes_and_never_finds_alone(rock):
    pits, marks = [(2.2, 0.05, 0.2, 0.12), (4.4, 0.0, 0.2, 0.12)], [(2.2, 0.1), (3.0, 0.0), (3.6, 0.4)]         # one the camera knows, one it missed; a mark on flat sand, one beside the line
    m, s, left, told = drive(pits, marks, rock=rock)
    assert there(left, (2.2, 0.1)) and not there(left, (3.0, 0.0)) and there(left, (3.6, 0.4)), told
    assert [one for *_, one in told] == [True, False] and math.dist(told[0][:2], (2.2, 0.1)) < 0.1 and math.dist(told[1][:2], (3.0, 0.0)) < 0.1, told
    assert s.keep(m, m.points(CRATER))[1] == []                     # said once
    m, s, left, told = drive(pits, marks, act=False, rock=rock)     # only recorded: the map stays the camera's
    assert len(left) == len(m.points(CRATER)) and len(told) == 2


def test_a_wide_crater_and_one_the_camera_has_a_little_off_stay():
    m, s, left, told = drive([(3.0, 0.0, 0.45, 0.2)], [(3.0 + a, b) for a in (-.3, 0.0, .3) for b in (-.3, 0.0, .3)])
    assert len(left) == len(m.points(CRATER)) and [q[2] for q in told] == [True]
    m, s, left, told = drive([(3.0, 0.0, 0.2, 0.1)], [(3.3, 0.0)])
    assert there(left, (3.3, 0.0))


def test_standing_it_learns_nothing():
    s, m = Straight(), HazardMap()
    for k in range(100):
        s.look([(k + i / 50, 45.0) for i in range(10)], [(k, 0.0), (k + 1, 0.0)], [(k, 0.0, 0.0, 0.0), (k + 1, 0.0, 0.0, 0.0)], m)
    assert not s.usual and s.votes is None


def test_lines_and_a_missing_sensor(monkeypatch):
    assert luna.parse('L,12345,-12.4,55,1830\r\n') == (12345, -12.4, 55, 1830) and luna.parse('S,c=1500') is None and luna.parse('L,1,x,5,6') is None and luna.parse('') is None
    assert luna.good(55, 1830) and not luna.good(55, 80) and not luna.good(0, 500) and not luna.good(300, 65535)
    said, got = [], []
    r = luna.Reader(lambda *a: got.append(a), said.append)
    r.check()
    assert not said
    r.heard -= 4.0
    r.check(), r.check()
    assert len(said) == 1 and said[0].startswith('luna: no distances')
    r.feed('L,10,-3.0,55,1830\nL,20,x,5\nS,c=1500\nL,30,1.0,56,1700\n')
    assert [g[1:] for g in got] == [(-3.0, 55, 1830), (1.0, 56, 1700)] and abs(got[1][0] - got[0][0] - 0.02) < 0.01 and len(said) == 2
    r.late = None                                                   # its clock: the fastest reading counts, a restart of the Nano starts anew
    now = [100.0]
    monkeypatch.setattr(luna.time, 'time', lambda: now[0])
    assert abs(r.at(5000) - 100.0) < 1e-6
    now[0] = 100.11
    assert abs(r.at(5010) - 100.01) < 1e-3                          # 0.1 s late
    now[0] = 200.0
    assert abs(r.at(10) - 200.0) < 1e-6
