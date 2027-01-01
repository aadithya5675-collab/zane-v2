"""The distance sensors for craters (tof.py, hazard_map.hole): the rule, and what the sun or a missing sensor does."""
import math
import sys
import threading
import time
import types

import numpy as np
import pytest

from zane_drive import tof
from zane_drive.hazard_map import CRATER, HOLE, HazardMap


def test_flat_sand_is_level_with_the_nose_up():
    for name, (x, _, flat) in tof.BEAMS.items():
        a = math.radians(tof.DOWN[name])
        high, ahead = flat * math.sin(a), 100 * (x - tof.REAR) - flat * math.cos(a)
        for up in (0, 2, 5, 8):                                       # the front wheels on a bump: what the beam reads on flat sand then
            p = math.radians(up)
            cm = (high * math.cos(p) + ahead * math.sin(p)) / math.sin(a - p)
            assert abs(tof.deeper(name, cm, p)) < 0.01 and (up < 5 or cm > flat + 7), (name, up, cm)
        assert tof.deeper(name, flat + 10, 0.0) > 4 and tof.deeper(name, flat - 5, -0.09) < 0


DEEP = lambda d: (d + 45 * math.sin(math.radians(25))) / math.sin(math.radians(25))          # what the TF-Luna reads d cm under the sand


def driven(off=0.0):
    b = tof.Beam('luna', 4.0, 8.0)
    assert not any(b.add(DEEP(off + 0.3 * (i % 3 - 1)), 0.0, True) for i in range(150))
    return b


def test_a_dip_and_a_hole_are_said_once_and_only_while_driving_forward():
    b = driven()
    assert [b.add(DEEP(6), 0.0, True) for _ in range(6)] == [0, 0, 1, 0, 0, 0]
    assert not any(b.add(45.0, 0.0, True) for _ in range(9))
    assert [b.add(DEEP(12), 0.0, True) for _ in range(5)] == [0, 0, 2, 0, 0]
    assert not any(b.add(DEEP(12), 0.0, False) for _ in range(9))                            # turning
    b = driven()
    assert not any(b.add(cm, nose, True) for cm, nose in ((None, 0.0), (DEEP(12), None)) * 9)       # no echo in the sun, an STM32 that does not say how it is tilted
    assert [b.add(cm, 0.0, True) for cm in (DEEP(12), None, DEEP(12), None, DEEP(12))] == [0, 0, 0, 0, 2]
    b.add(45.0, 0.0, True)
    assert not any(b.add(cm, 0.0, True) for cm in [DEEP(12)] * 2 + [None] * 11 + [DEEP(12)] * 2)       # half a second without an echo: another place


def test_a_mount_that_is_a_little_off_is_learnt():
    b = driven(off=2.5)
    assert abs(b.deep) < 0.7 and not any(b.add(DEEP(5.5), 0.0, True) for _ in range(9))


def test_a_small_dip_counts_only_where_the_camera_sees_one_too():
    pytest.importorskip('cv2')
    from zane_drive.camera_hazards import CameraHazards
    for name, cm, dips, act, want in (('luna', DEEP(6), [], True, None), ('luna', DEEP(6), [(1.7, 0.1)], True, 0.0), ('luna', DEEP(12), [], True, 0.0), ('luna', DEEP(12), [], False, None),
                                      ('left', 40.0, [], True, 0.221)):
        put, now = [], time.time()
        n = types.SimpleNamespace(drive=(0.0, 200, 200), noses=[(now, 0.0)], cfg=dict(beam_dip_cm=4.0, beam_act=act), lock=threading.Lock(), dips=[(now, *q) for q in dips],
                                  beams={k: tof.Beam(k, 4.0, 8.0) for k in tof.BEAMS}, map=types.SimpleNamespace(hole=lambda t, pose, spot: put.append(spot)), _pose_at=lambda t: (1.0, 0.0, 0.0),
                                  get_logger=lambda: types.SimpleNamespace(info=lambda s: None))
        n.beams['right'].deep = 0.5                                   # reads sand
        for _ in range(5):
            CameraHazards._on_tof(n, name, cm)
        assert [round(y, 3) for _, y in put] == ([] if want is None else [want]), (name, dips, act, put)
    for deep in (9.0, math.inf):                                      # both look into it, or the other one has no echo: it lies in the middle, no small turn is enough
        n.beams['right'].deep, n.beams['left'], put[:] = deep, tof.Beam('left', 4.0, 8.0), []
        [CameraHazards._on_tof(n, 'left', 40.0) for _ in range(5)]
        assert put == [(0.42, 0.065)]
    n.beams['luna'], n._pose_at, n.odom, put[:] = tof.Beam('luna', 4.0, 8.0), lambda t: None, [(now, 1.0, 0.0, 0.0)], []
    [CameraHazards._on_tof(n, 'luna', DEEP(12)) for _ in range(5)]            # the odometry is late: not lost
    assert len(put) == 1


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
