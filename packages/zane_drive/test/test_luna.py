"""The TF-Luna on its servo: the rule (hazard_map.Swept) on made-up sand, and the reader without a XIAO."""
import math

import numpy as np

from zane_drive import luna
from zane_drive.hazard_map import CRATER, HazardMap, Swept


def drive(pits, marks, act=True, lean=0.0):
    """5 m straight ahead over sand with pits (x, y, radius, depth); the camera has marked craters at marks (x, y) -> the map, the sensor, what it confirms, what is left of the marks"""
    m, s, odom, said = HazardMap(), Swept(), [], []
    disc = np.stack(np.meshgrid(np.arange(-.15, .16, .05), np.arange(-.15, .16, .05)), -1).reshape(-1, 2)
    m.add(0.0, (0, 0, 0), [(CRATER, disc + q, -0.05) for q in marks for _ in range(3)], np.zeros((0, 2)))
    high, down, reach, rng = s.HIGH, s.DOWN + lean, np.arange(0.3, 2.5, 0.005), np.random.default_rng(1)
    for k in range(1600):                                           # 16 s, 100 readings a second, a swing 0.3 s
        t = k / 100
        odom.append((t, 0.3 * t, 0.0, 0.0))
        deg = 30 * math.sin(2 * math.pi * t / 0.6)
        a, out = math.radians(deg), s.LENS + reach * math.cos(down)
        x, y, z = 0.3 * t + s.AXIS + out * math.cos(a), out * math.sin(a), high - reach * math.sin(down)
        sand = np.zeros(len(reach))
        for px, py, r, deep in pits:
            sand[np.hypot(x - px, y - py) < r] = -deep
        rows = s.add(t, deg, float(reach[(z <= sand).argmax()]) + rng.normal(0, 0.01))
        if rows:
            said += s.look(rows, odom[-400:], m)
    return m, s, np.array(said).reshape(-1, 3), s.keep(m, m.points(CRATER), act)


def test_it_confirms_removes_and_never_finds_alone():
    pits, marks = [(2.0, 0.1, 0.2, 0.12), (4.0, 0.0, 0.2, 0.12)], [(2.0, 0.1), (3.0, 0.0)]       # one the camera knows, one it missed; and a mark on flat sand
    for lean in (0.0, 0.05):                                        # level, and nose down by 3 deg
        m, s, deep, (left, gone) = drive(pits, marks, lean=lean)
        there = lambda p, q: len(p) and np.hypot(*(p - q).T).min() < 0.15
        assert len(deep) and np.hypot(*(deep[:, :2] - (2.0, 0.1)).T).max() < 0.3 and 0.06 < deep[:, 2].max() < 0.2, deep      # its far wall; the one at 4 m the camera has not seen: not a word
        assert there(left, (2.0, 0.1)) and not there(left, (3.0, 0.0)) and len(gone) == 1 and math.dist(gone[0], (3.0, 0.0)) < 0.1, gone
        assert s.keep(m, m.points(CRATER))[1] == []                 # said once
    m, s, deep, (left, gone) = drive(pits, marks, act=False)        # only recorded: the map stays the camera's
    assert len(deep) and len(left) == len(m.points(CRATER)) and len(gone) == 1


def test_a_crater_wider_than_the_swing_stays():
    m, s, deep, (left, gone) = drive([(3.0, 0.0, 0.45, 0.2)], [(3.0 + a, b) for a in (-.3, 0.0, .3) for b in (-.3, 0.0, .3)])
    assert not gone and len(left) == len(m.points(CRATER))


def test_a_sensor_that_stands_still_says_nothing():
    s = Swept()
    assert not any(s.add(k / 100, 0.1 * (k % 2), 0.5) for k in range(2000)) and len(s.rows) < 400


def test_lines_and_a_missing_xiao(monkeypatch):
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
    r.late = None                                                   # its clock: the fastest reading counts, a restart of the XIAO starts anew
    now = [100.0]
    monkeypatch.setattr(luna.time, 'time', lambda: now[0])
    assert abs(r.at(5000) - 100.0) < 1e-6
    now[0] = 100.11
    assert abs(r.at(5010) - 100.01) < 1e-3                          # 0.1 s late
    now[0] = 200.0
    assert abs(r.at(10) - 200.0) < 1e-6
