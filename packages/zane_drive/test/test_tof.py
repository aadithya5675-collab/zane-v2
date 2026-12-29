"""The distance sensors for craters (tof.py, hazard_map.hole): the rule of zane v1, and what the sun or a missing sensor does."""
import math
import sys
import types

import numpy as np

from zane_drive import tof
from zane_drive.hazard_map import CRATER, HOLE, HazardMap


def standing(beam, cm=22.0, n=30):
    for _ in range(n):
        assert not beam.add(cm, False, True)
    return beam


def test_a_hole_is_seen_once_and_only_while_driving_forward():
    b = standing(tof.Beam(21.0, 7.0))
    assert b.flat == 22.0                                            # learnt while it stood
    assert not any(b.add(28.5, True, False) for _ in range(30))      # bumps of up to 7 cm
    assert not any(b.add(None, False, False) for _ in range(10))     # turning or backing: the beam sweeps, that says nothing
    [b.add(22.0, True, False) for _ in range(24)]
    assert not any(b.add(cm, True, False) for cm in (None, None, 40.0, 22.0))        # three in a row: a glitch
    [b.add(22.0, True, False) for _ in range(24)]
    assert [b.add(None, True, False) for _ in range(8)] == [False] * 3 + [True] + [False] * 4
    [b.add(22.0, True, False) for _ in range(24)]
    assert any(b.add(31.0, True, False) for _ in range(7))           # so soon after the last one it takes a little longer


def test_in_the_sun_it_says_nothing():
    rng = np.random.default_rng(1)
    for lost in (0.15, 0.4, 0.7, 1.0):                                     # share of the readings of flat sand without an echo
        b = tof.Beam(21.0, 7.0)
        assert not any(b.add(None if rng.random() < lost else 21.5, True, False) for _ in range(4000)), lost
    b = tof.Beam(21.0, 7.0)                                          # a few lost: a hole is still seen, a little later
    [b.add(None if i % 10 == 0 else 21.5, True, False) for i in range(100)]
    assert [b.add(None, True, False) for _ in range(8)].index(True) in (4, 5)


def test_a_first_look_into_a_hole_is_not_taken_for_flat_sand():
    assert standing(tof.Beam(21.0, 7.0), cm=45.0).flat == 21.0


def test_a_hole_on_the_map_has_the_size_the_camera_saw_or_40_cm():
    m, pose = HazardMap(), (1.0, 2.0, math.pi / 2)                   # it looks along +y
    assert not m.hole(5.0, pose, (0.42, 0.065))
    p = m.points(HOLE, 6.0, 60.0)
    assert abs(p[:, 1].min() - 2.37) < 0.06 and abs(np.ptp(p[:, 1]) - 0.4) < 0.06 and abs(p[:, 0].mean() - 0.935) < 0.03, (p.min(0), p.max(0))
    m.add(6.5, pose, [], np.argwhere(np.ones((40, 40))) * 0.05 - (0, 1.0))        # the camera sees bare ground there: the hole stays
    assert len(m.points(HOLE, 7.0, 60.0)) == len(p) and not len(m.points(HOLE, 70.0, 60.0)) and m.things()[0]['by'] == 'tof'
    m = HazardMap()
    seen = np.stack(np.meshgrid(np.arange(.6, .9, .03), np.arange(-.3, .1, .03)), -1).reshape(-1, 2)
    m.add(1.0, pose, [(CRATER, seen, -.1)], np.zeros((0, 2)), near=0.0)           # one picture only: does not count yet
    assert not len(m.points(CRATER)) and m.hole(1.2, pose, (0.42, 0.065))
    assert abs(np.ptp(m.points(HOLE)[:, 1]) - 0.3) < 0.08 and m.picture().size


def test_a_missing_sensor_is_named_and_the_run_goes_on(monkeypatch):
    said, got, fake = [], [], types.SimpleNamespace(luna=lambda buf: (45, 300) if buf else None)
    monkeypatch.setitem(sys.modules, 'tof_check', fake)

    class V:
        def __init__(self, mm): self.mm = mm
        range = property(lambda s: s.mm if s.mm is not None else (_ for _ in ()).throw(RuntimeError('Timeout')))

    fake.open_vl = lambda say: (_ for _ in ()).throw(ImportError('adafruit_vl53l0x'))
    r = tof.Reader(['left', 'right', 'luna'], lambda n, cm: got.append((n, cm)), said.append)
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=lambda *a, **k: (_ for _ in ()).throw(OSError('/dev/ttyAMA2'))))
    r.step()
    assert len(said) == 2 and set(r.now.values()) == {tof.SILENT} and not got
    left, sensors = V(211), {}
    fake.open_vl = lambda say: sensors.update(left=left) or say('VL53L0X right: not found (no ack)') or dict(sensors)
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=lambda *a, **k: types.SimpleNamespace(read=lambda n: b'x')))
    r.tried.clear()
    r.step()
    assert r.now == {'left': 21.1, 'right': tof.SILENT, 'luna': 45.0} and got == [('left', 21.1), ('luna', 45)] and 'right' in said[-1]
    left.mm = 8190
    r.step()
    assert r.now['left'] == tof.NO_ECHO and got[-2] == ('left', None)
    left.mm = None
    [r.step() for _ in range(12)]
    assert r.now['left'] == tof.SILENT and 'left does not answer' in said[-1]
    assert tof.Reader(['luna'], None, None).now == {'left': tof.OFF, 'right': tof.OFF, 'luna': tof.SILENT}
