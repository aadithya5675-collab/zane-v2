"""The programs beside the driving one: the STM32 restarts, the position program is started again, the gyro check errs (numpy only; operator 2026-12-30)."""
import math
import os
import sys
import time
import types

import numpy as np
import pytest

from zane_drive import state, stm_link
from zane_drive.gyro_odom import GyroOdom


@pytest.fixture(autouse=True)
def own_folder(tmp_path, monkeypatch):
    monkeypatch.setattr(state, 'DIR', str(tmp_path / 'zane'))


def body(kind, *f):
    b = ','.join([kind, *map(str, f)])
    return f'#{b}*{stm_link.checksum(b):02X}\r\n'.encode()


def status(ms, yaw_mrad, mode='A', flags=1):
    return body('M', ms, mode, 1, 0, 1500, 1500, 1500, 1500, yaw_mrad, flags)


def bridge(monkeypatch, *args):
    """The real program with a serial port that says what the test puts into it."""
    rclpy = pytest.importorskip('rclpy')
    from zane_drive import battery
    from zane_drive.stm_bridge import StmBridge
    sent = []
    port = types.SimpleNamespace(readline=lambda: b'', write=sent.append, close=lambda: None)
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=lambda *a, **k: port))
    monkeypatch.setattr(battery.Reader, 'start', lambda self: None)
    monkeypatch.setattr(StmBridge, '_read', lambda self: None)          # its thread: the test calls _line itself
    rclpy.init(args=['--ros-args', '--log-level', 'fatal'] + [a for q in args for a in ('-p', q)])
    n = StmBridge()
    out = {}
    for name in ('yaw_pub', 'turn_pub', 'bucket_pub'):
        out[name] = []
        setattr(n, name, types.SimpleNamespace(publish=lambda m, k=name: out[k].append(m.data)))
    return n, out, sent, lambda: (n.destroy_node(), rclpy.shutdown())


def test_the_heading_goes_on_when_the_stm32_restarts(monkeypatch):
    """Its own begins at 0 again: the whole route would turn by what the rover had turned so far. And the dig it was in the middle of is over, not begun anew."""
    n, out, sent, close = bridge(monkeypatch, 'enabled:=true', 'keep_state:=true')
    try:
        for i in range(12):
            n._line(status(50000 + 100 * i, 2500))
        n._on_bucket(types.SimpleNamespace(data='EXCAVATE'))
        n._on_turn(types.SimpleNamespace(data=0.5))
        n._line(status(100, 0, 'O', 0))
        n._line(status(200, 30))
        assert [round(v, 3) for v in out['yaw_pub'][-3:]] == [2.5, 2.5, 2.53]
        assert out['bucket_pub'] == ['EXCAVATE ABORT'] and [list(map(float, m)) for m in out['turn_pub']] == [[0.5, 0.0, 0.0]] and n.bucket is n.turn is None
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch, 'keep_state:=true')          # now this program ends too, and is started again
    try:
        n._line(status(1300, 40))
        assert round(out['yaw_pub'][-1], 3) == 2.54
        for i in range(12):
            n._line(status(1400 + 100 * i, 40))
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch, 'keep_state:=true')          # both at once
    try:
        n._line(status(90, 0))
        assert round(out['yaw_pub'][-1], 3) == 2.54
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch)
    try:
        n._line(status(5000, 40))
        assert round(out['yaw_pub'][-1], 3) == 0.04
    finally:
        close()


def test_a_dig_is_reported_though_the_bridge_was_started_again(monkeypatch):
    """The STM32 ends it 0.3 s after the bridge, and nobody knew: the rover stood for 75 s waiting for the report (live test with the real programs, 31 December)."""
    n, out, sent, close = bridge(monkeypatch, 'enabled:=true', 'keep_state:=true')
    try:
        n._line(status(50000, 0))
        n._on_bucket(types.SimpleNamespace(data='EXCAVATE'))
        n._line(status(50100, 0))
        number = n.bucket['id']
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch, 'enabled:=true', 'keep_state:=true')
    try:
        n._line(status(52000, 0))
        n._send()                                                            # with the same number the STM32 repeats how it ended, and does not begin anew
        assert any(f',{number},E*'.encode() in q for q in sent), sent
        n._line(body('X', number, 'ABORT', 1500, 900))
        assert out['bucket_pub'] == ['EXCAVATE ABORT'] and n.bucket is None
        n._line(status(52100, 0))
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch, 'enabled:=true', 'keep_state:=true')         # once reported it is over
    try:
        assert n.bucket is None
        n._line(status(53000, 0))
        n._on_bucket(types.SimpleNamespace(data='DUMP'))
        n._line(status(53100, 0))
    finally:
        close()
    n, out, sent, close = bridge(monkeypatch, 'enabled:=true', 'keep_state:=true')         # the STM32 restarted too: it would begin anew
    try:
        n._line(status(300, 0))
        n._send()
        assert out['bucket_pub'] == ['DUMP ABORT'] and not any(b'$X' in q for q in sent)
    finally:
        close()


def test_a_broken_line_does_not_end_the_reading(monkeypatch):
    n, out, sent, close = bridge(monkeypatch)
    try:
        for junk in (b'\xff\xfe\x00', b'#M,1,A*00', b'#M,,,,,,,,,,*00', b'$', b'', b'#', status(5, 1)[:-9], b'\x80' * 300):
            n._line(junk)
        n._line(status(5000, 100))
        assert [round(v, 3) for v in out['yaw_pub']] == [0.1]
    finally:
        close()


def rocks(x, y, th, seed=0):
    """Points of eight rocks as seen from (x, y, th), rover frame."""
    rng, out = np.random.default_rng(1), []
    for cx, cy, r in zip(rng.uniform(-3, 5, 8), rng.uniform(-3, 3, 8), rng.uniform(0.1, 0.2, 8)):
        d = np.array((x - cx, y - cy))
        a = math.atan2(d[1], d[0]) + np.linspace(-1.2, 1.2, 15)
        out.append(np.column_stack((cx + r * np.cos(a), cy + r * np.sin(a))) - (x, y))
    c, s = math.cos(th), math.sin(th)
    return np.vstack(out) @ np.array(((c, -s), (s, c)))


def test_the_position_goes_on_when_its_program_is_started_again():
    odo = GyroOdom()
    for i in range(40):
        odo.update(rocks(0.03 * i, 0.0, 0.0), 0.0, 200.0, 0.077, 0.077 * i)
    at = odo.xy.copy()
    assert abs(at[0] - 1.17) < 0.08
    new = GyroOdom()
    new.go_on(at, 0.0, 200.0, 0.3)                                          # it drove on for 0.3 s before the rover stood
    assert 0.08 < new.xy[0] - at[0] < 0.14 and abs(new.xy[1] - at[1]) < 1e-9
    new.go_on(at, math.pi / 2, 200.0, 30.0)                                 # it stands a second after the last position
    assert abs(new.xy[0] - at[0]) < 1e-9 and 0.3 < new.xy[1] - at[1] < 0.5
    known = GyroOdom()                                                      # guessed 15 cm too far: what it had seen for sure puts it right
    known.go_on((1.32, 0.0), 0.0, 0.0, 9.0, odo.marks.tolist())
    for i in range(30):
        x, y, _ = known.update(rocks(1.17 + 0.03 * i, 0.0, 0.0), 0.0, 200.0, 0.077, 0.077 * i)
    assert len(odo.marks) and abs(x - 1.17 - 0.87) < 0.05 and abs(y) < 0.04, (x, y)
    new = GyroOdom()
    new.go_on((1.17, 0.0), 0.0, 0.0, 9.0)
    for i in range(30):
        x, y, _ = new.update(rocks(1.17 + 0.03 * i, 0.0, 0.0), 0.0, 200.0, 0.077, 0.077 * i)
    assert abs(x - 1.17 - 0.87) < 0.08 and abs(y) < 0.04


def test_after_a_false_alarm_of_the_gyro_check_it_goes_on():
    """It was for good: a crowd round the arena that moves, and the rover stood to the end of the run."""
    odo, t = GyroOdom(), 0.0
    odo.contra = odo.fault_checks
    odo.update(rocks(0.0, 0.0, 0.0), 0.0, 0.0, 0.077, t)
    assert odo.fault
    while odo.fault:
        t += 0.077
        odo.update(rocks(0.0, 0.0, 0.0), 0.0, 0.0, 0.077, t)
        assert t < 5.0
    assert t > 2.0


def watched(*modes, every=0.1):
    """What the launcher makes of these modes, (letter or None = nothing heard, for how many s): when and how the run ends."""
    from zane_drive.auto_launcher import Watch
    w, t = Watch(0.0), 0.0
    for m, long in modes:
        for _ in range(round(long / every)):
            t += every
            if m:
                w.mode(t, m)
            if w.over(t):
                return round(t), w.over(t)
    return None


def test_only_the_operator_ends_a_run():
    """By hand the switch comes through MANUAL, however fast (seven recordings, 30 December). AUTO to OFF at once is a lost radio or a restart of the STM32."""
    assert watched(('A', 50), ('M', 4)) == (53, 'hand') and watched(('A', 50), ('M', 0.1), ('O', 4)) == (53, 'hand')
    assert watched(('A', 50), ('M', 2), ('A', 50)) is None                  # as before: back within 3 s
    assert watched(('A', 50), ('O', 40), ('A', 50)) is None                 # the radio is back after 40 s: the route goes on
    assert watched(('A', 50), ('O', 80))[1] == 'hand'                       # nobody is coming back
    assert watched(('A', 50), ('O', 10), ('M', 5)) == (63, 'hand')
    assert watched(('A', 50), (None, 8), ('A', 50)) is None                 # the bridge was started again
    assert watched(('A', 50), (None, 30)) == (65, 'dead') and watched((None, 60)) == (35, 'dead')
    assert watched((None, 12), ('A', 1)) is None


def test_a_program_that_hangs_is_ended():
    from zane_drive.auto_launcher import Watch
    w = Watch(0.0)
    assert w.hangs(100.0) is None                                            # nothing of the lidar was ever heard: it is not there, or it is still starting
    for i in range(100):
        w.scan(100 + 0.1 * i)
        w.asked(100 + 0.1 * i, True)
        w.passed(100 + 0.1 * i)
    assert w.hangs(112.0) is None and w.hangs(117.0).endswith('sllidar_node') and w.hangs(118.0) is None      # once; then it has its time to start
    w = Watch(0.0)
    for i in range(80):                                                      # 16:52 on 30 December: the brake let nothing through, and the rover stood
        w.asked(100 + 0.1 * i, i > 10)
        assert (w.hangs(100 + 0.1 * i) or '').endswith('/collision_monitor') == (i == 62), i
    w = Watch(0.0)
    for i in range(200):                                                     # standing still: nothing is asked for and nothing comes through
        w.asked(100 + 0.1 * i, i % 40 == 0)
        assert w.hangs(100 + 0.1 * i) is None


def test_a_full_card_does_not_keep_it_from_driving(monkeypatch):
    from zane_drive import auto_launcher as al
    monkeypatch.setattr(al.shutil, 'disk_usage', lambda p: types.SimpleNamespace(free=1e6))
    assert not al.card_ok()
    monkeypatch.setattr(al.shutil, 'disk_usage', lambda p: types.SimpleNamespace(free=1e10))
    assert al.card_ok()
    monkeypatch.setattr(al.os, 'access', lambda p, how: False)              # after faults of the card it is there for reading only
    assert not al.card_ok()


def test_after_a_power_cut_it_waits_for_the_switch(monkeypatch):
    """In mid-run, CH6 still at AUTO: from where it stands now the route would end in the glass."""
    from zane_drive import auto_launcher as al
    seen = []

    class Serial:
        def __init__(self, *a, **k):
            self.lines = [status(100 * i, 0, m) for i, m in enumerate('A' * 20 + 'M' + 'A' * 9)]

        def __enter__(self):
            return self

        def __exit__(self, *a):
            pass

        def readline(self):
            clock[0] += 0.1
            seen.append(clock[0])
            return self.lines.pop(0)
    clock = [0.0]
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=Serial))
    monkeypatch.setattr(al, 'time', types.SimpleNamespace(monotonic=lambda: clock[0], sleep=lambda s: None, strftime=lambda f: ''))
    al.wait_for_auto()
    assert len(seen) == 6
    seen.clear()
    al.wait_for_auto(moved=False)
    assert len(seen) in (27, 28)
    seen.clear()
    monkeypatch.setattr(state, 'KEEP_S', 1e9)
    state.save('route', x=1)
    al.wait_for_auto(moved=False)                                            # it is known where it stands: on from there
    assert len(seen) == 6
    seen.clear()
    monkeypatch.setattr(state, 'KEEP_S', -1.0)                               # too long ago: somebody may have carried it
    al.wait_for_auto(moved=False)
    assert len(seen) in (27, 28) and not state.there('route')                      # the switch was moved: what ran before is over


def test_a_run_that_died_leaves_nothing_behind():
    """The launch program itself ended: its programs lived on, and the next run's bridge had to share the UART with the old one (2026-12-31)."""
    import subprocess
    from zane_drive import auto_launcher as al
    p = subprocess.Popen(['sh', '-c', 'sleep 60 & echo $!; exit 1'], stdout=subprocess.PIPE, start_new_session=True)
    left = int(p.stdout.readline())
    p.wait()
    al.stop_run(p)
    time.sleep(0.3)
    with pytest.raises(ProcessLookupError):
        os.kill(left, 0)
