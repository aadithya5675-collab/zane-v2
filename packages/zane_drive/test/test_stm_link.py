from zane_drive import stm_link
from zane_drive.stm_link import US_PER_MPS, bucket, checksum, cmd, gains, parse, reset_gyro, servos, turn, twist_to_cmd


def _line(body):
    return f'#{body}*{checksum(body):02X}\n'


def test_frames():
    assert cmd(7, 'D', 178, 300.4) == f'$C,7,D,178,300*{checksum("C,7,D,178,300"):02X}\n'.encode()
    assert cmd(3, 'B', 178, 0).startswith(b'$C,3,B,178,0*')
    assert servos(8, 1500, 0) == f'$V,8,1500,0*{checksum("V,8,1500,0"):02X}\n'.encode()
    assert gains(9, 2, 75, 45, 25, 120, 1.2).startswith(b'$K,9,2,75,45,25,120,1.2*')


def test_parse_ack_and_status():
    assert parse(_line('A,12,OK')) == ('A', {'seq': 12, 'result': 'OK'})
    assert parse(_line('A,13,NOTAUTO').encode())[1]['result'] == 'NOTAUTO'
    kind, d = parse(_line('M,5000,A,1,0,1322,1340,1500,0,-1571,5'))
    assert kind == 'M' and d['mode'] == 'A' and d['rx'] and not d['failsafe']
    assert (d['right_us'], d['left_us'], d['tilt_us'], d['lift']) == (1322, 1340, 1500, 0)
    assert d['yaw'] == -1.571 and d['calibrated'] and d['saturated'] and not d['i2c_error']
    assert parse(_line('E,90,A')) == ('E', {'ms': 90, 'mode': 'A'})
    assert parse(_line('E,90,X')) is None
    assert parse(_line('R,77,1500,1501,1000,2000,1500,1000')) == ('R', {'ms': 77, 'ch': [1500, 1501, 1000, 2000, 1500, 1000]})
    assert parse(_line('R,77' + ',1500' * 14))[1]['ch'] == [1500] * 14
    assert parse(_line('T,9,-87,12')) == ('T', (-.087, .012)) and parse(_line('T,9,-87')) is None
    assert parse(_line('S,ms=9,mode=A,yaw=-1.5,goal=-')) == ('S', 'ms=9,mode=A,yaw=-1.5,goal=-')


def test_parse_rejects_bad_lines():
    good = _line('A,1,OK')
    assert parse(good.replace('A,1', 'A,2')) is None             # checksum mismatch
    assert parse('garbage') is None
    assert parse(_line('M,1,A,1')) is None                       # wrong field count
    assert parse(_line('A,x,OK')) is None                        # not a number


def test_twist_mapping():
    assert twist_to_cmd(0.0, 0.0, 236, 300, 60) == ('S', 0, 0)
    assert twist_to_cmd(0.0, 0.6, 236, 300, 60) == ('P', 236, 1000)
    assert twist_to_cmd(0.0, -0.6, 236, 300, 60) == ('P', 236, -1000)
    assert twist_to_cmd(-0.2, 0.0, 236, 300, 60) == ('S', 0, 0)        # never backward
    assert twist_to_cmd(0.15, 0.0, 236, 300, 60) == ('D', 178, 0.0)    # straight: STM32 holds heading
    m, e, a = twist_to_cmd(0.105, -0.3, 236, 300, 60)
    assert m == 'D' and e == round(0.105 * US_PER_MPS) and abs(a + 300) < 1e-6
    assert twist_to_cmd(5.0, 0.0, 236, 300, 60)[1] == 300
    assert twist_to_cmd(0.001, 0.0, 236, 300, 60)[1] == 60


def test_scaled_down_pivot_means_brake():
    assert twist_to_cmd(0.0, 0.6, 236, 300, 60, 0.3) == ('P', 236, 1000)
    assert twist_to_cmd(0.0, 0.1, 236, 300, 60, 0.3) == ('S', 0, 0)   # collision monitor slowed the turn: stop


def test_turn_frame_and_done_report():
    assert turn(5, 3, 236, 0.5236) == f'$T,5,3,236,524*{checksum("T,5,3,236,524"):02X}\n'.encode()
    assert turn(6, 4, 236, -1.0).startswith(b'$T,6,4,236,-1000*')
    assert parse(_line('D,3,OK,531')) == ('D', {'id': 3, 'result': 'OK', 'turned': 0.531})
    assert parse(_line('D,4,TIMEOUT,-120'))[1]['result'] == 'TIMEOUT'


def test_reverse_only_when_allowed():
    assert twist_to_cmd(-0.12, 0.0, 236, 300, 60, 0.3, False) == ('S', 0, 0)
    assert twist_to_cmd(-0.12, 0.0, 236, 300, 60, 0.3, True) == ('B', round(0.12 * US_PER_MPS), 0.0)
    m, e, a = twist_to_cmd(-0.12, 0.5, 236, 300, 60, 0.3, True)
    assert m == 'B' and abs(a - 500) < 1e-6                                 # curved reverse: yaw rate kept


def test_bucket_frame_and_done_report():
    assert bucket(7, 12, 'E') == f'$X,7,12,E*{checksum("X,7,12,E"):02X}\n'.encode()
    assert bucket(8, 13, 'D').startswith(b'$X,8,13,D*')
    assert parse(_line('X,12,OK,2100,-2048')) == ('X', {'id': 12, 'result': 'OK', 'tilt_us': 2100, 'lift': -2048})
    assert parse(_line('X,13,ABORT,1931,1756'))[1]['result'] == 'ABORT'
    assert parse(_line('X,13,JUMP,1931,1756'))[1]['result'] == 'JUMP'


def test_reset_and_the_serial_monitor(tmp_path, monkeypatch):
    assert reset_gyro(5) == f'$Z,5*{checksum("Z,5"):02X}\n'.encode()
    monkeypatch.setattr(stm_link, 'SHOWN', str(tmp_path / 'stm.log'))
    launcher, bridge = [], []                                    # two programs, one after the other
    for file in (launcher, bridge, launcher):
        for i in range(3):
            stm_link.show(b'#S,ms=%d*00\n' % i, file)
    assert (tmp_path / 'stm.log').read_bytes().count(b'\n') == 9
    for _ in range(4000):
        stm_link.show(b'x' * 99 + b'\n', bridge)
    stm_link.show(b'last\n', launcher)
    left = (tmp_path / 'stm.log').read_bytes()
    assert len(left) < 301_000 and left.endswith(b'last\n') and b'\0' not in left
    monkeypatch.setattr(stm_link, 'SHOWN', str(tmp_path / 'no' / 'folder'))
    stm_link.show(b'lost\n', [])                                 # never in the way


def test_the_waiting_program_shows_the_lift_encoder_too(monkeypatch):
    """2026-12-30: only the lines parse() knows were shown, so the dashboard could not take a pose."""
    import sys
    import types
    from zane_drive import auto_launcher
    frame = lambda body: b'#%s*%02X\n' % (body, stm_link.checksum(body.decode()))
    lines, shown = [frame(b'L,5,3827,32,15,0,0,0,0,-4365'), frame(b'E,6,A')], []

    class Port:
        def __init__(self, *a, **k): pass
        def __enter__(self): return self
        def __exit__(self, *a): pass
        def readline(self): return lines.pop(0) if len(lines) > 1 else lines[0]
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=Port))
    monkeypatch.setattr(auto_launcher, 'AUTO_CONFIRM_S', 0.0)
    monkeypatch.setattr(stm_link, 'show', shown.append)
    auto_launcher.wait_for_auto()
    assert shown[0].startswith(b'#L,5,3827')
