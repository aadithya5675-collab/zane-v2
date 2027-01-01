"""The data logger on USB (battery.py): its lines, the port it takes, and that a run goes on without it."""
import sys
import time
import types

from zane_drive import battery, stm_link

LINE = b'40000,38,12.000,2.000,24.00,0.2587,21.56,1.500,100A\r\n'               # printed by firmware/nano_logger/test/test_logger.cpp


def test_a_line_of_the_logger():
    d = battery.parse(LINE)
    assert (d['volts'], d['amps'], d['wh'], d['mah'], d['shunt']) == (12.0, 2.0, 0.2587, 21.56, '100A')
    assert battery.frame(d).startswith(b'#V,volts=12.00,amps=2.00,watts=24.0,wh=0.259,mah=21.6,run_s=38,shunt=100A*') and stm_link.parse(battery.frame(d)) is None
    for bad in (b'', b'T=00:00:38 | V=12.000 V', b'uptime_ms,run_s,voltage_V,current_A,power_W,energy_Wh,charge_mAh,vshunt_mV,shunt', LINE[:-8], LINE.replace(b'12.000', b'77.700'),
                LINE.replace(b'12.000', b'1x.000')):
        assert battery.parse(bad) is None, bad


def test_power_for_the_motors_by_voltage():
    f = battery.effort_factor
    assert f(0.0, 10.0) == f(12.0, None) == f(12.0, 0.3) == 1.0                   # off, no logger, no battery behind it
    assert abs(f(12.0, 11.0) - 12 / 11) < 1e-9 and f(12.0, 8.0) == 1.25 and f(11.0, 16.0) == 0.9


def port(name, vid):
    return types.SimpleNamespace(device=name, vid=vid)


def fake(monkeypatch, ports, lines):
    """pyserial with these ports; the logger says `lines`, then its readings."""
    opened = []

    class Serial:
        def __init__(self, name, baud, timeout, exclusive):
            opened.append(name)
            self.port, self.lines = name, list(lines)

        def __enter__(self):
            return self

        def __exit__(self, *a):
            opened.append('closed')

        def readline(self):
            time.sleep(0.002)
            return self.lines.pop(0) if self.lines else LINE
    tools = types.SimpleNamespace(list_ports=types.SimpleNamespace(comports=lambda: ports))
    monkeypatch.setitem(sys.modules, 'serial', types.SimpleNamespace(Serial=Serial, tools=tools))
    monkeypatch.setitem(sys.modules, 'serial.tools', tools)
    return opened


def until(f):
    end = time.monotonic() + 3.0
    while not f() and time.monotonic() < end:
        time.sleep(0.005)
    return f()


def test_it_takes_the_nano_never_the_lidar(monkeypatch):
    opened, got, said = fake(monkeypatch, [port('/dev/ttyAMA0', None), port('/dev/ttyUSB0', 0x10C4), port('/dev/ttyUSB1', 0x1A86)], [b'# INA226 @0x40 -> READY\r\n']), [], []
    r = battery.Reader(got.append, said.append)
    r.start()
    assert until(lambda: len(got) > 5) and got[0]['volts'] == 12.0
    r.end = True                                                                  # the run starts: its own reader needs the port
    r.join(2.0)
    assert opened == ['/dev/ttyUSB1', 'closed'] and said == ['battery: data logger on /dev/ttyUSB1, 12.0 V']


def test_a_port_that_says_nothing_is_left_for_the_next_one(monkeypatch):
    opened, got, said = fake(monkeypatch, [port('/dev/ttyUSB1', 0x0403), port('/dev/ttyUSB2', 0x1A86)], []), [], []
    monkeypatch.setattr(battery, 'QUIET_S', 0.05)
    cls = sys.modules['serial'].Serial
    talks = cls.readline
    cls.readline = lambda self: talks(self) if self.port == '/dev/ttyUSB2' else time.sleep(0.002) or b''
    r = battery.Reader(got.append, said.append)
    r.start()
    assert until(lambda: got)
    r.end = True
    r.join(2.0)
    assert opened[:3] == ['/dev/ttyUSB1', 'closed', '/dev/ttyUSB2'] and said == ['battery: no reading on /dev/ttyUSB1', 'battery: data logger on /dev/ttyUSB2, 12.0 V']


def test_the_distances_go_on_and_a_test_gets_the_port(monkeypatch, tmp_path):
    """One cable: the TF-Luna's lines go on five at a time, the voltage too; without an INA226 the distances still come."""
    opened, got, far, said = fake(monkeypatch, [port('/dev/ttyUSB1', 0x0403)], []), [], [], []
    monkeypatch.setattr(battery.luna, 'HOLD', str(tmp_path / 'hold'))
    cls, n = sys.modules['serial'].Serial, [0]

    def line(self):
        time.sleep(0.001)
        n[0] += 1
        return b'# INA226 NOT FOUND (0x40..0x4F)' if n[0] == 3 else LINE if n[0] % 20 == 0 and n[0] < 400 else b'L,%d,0.0,55,1830\r\n' % n[0]
    cls.readline = line
    monkeypatch.setattr(battery, 'QUIET_S', 0.1)
    r = battery.Reader(got.append, said.append, far.append)
    r.start()
    assert until(lambda: len(said) > 1)
    assert opened == ['/dev/ttyUSB1'] and len(got) == 19 and got[0]['volts'] == 12.0 and all(f.count('\n') == 5 and f.startswith('L,') for f in far) and len(far) > 60
    assert said == ['battery: data logger on /dev/ttyUSB1, 12.0 V', 'battery: only distances on /dev/ttyUSB1, it says: # INA226 NOT FOUND (0x40..0x4F)'], said
    (tmp_path / 'hold').touch()
    assert until(lambda: 'closed' in opened) and len(said) == 2 and opened[:2] == ['/dev/ttyUSB1', 'closed']
    r.end = True


def test_without_a_logger_it_is_said_once(monkeypatch):
    opened, said = fake(monkeypatch, [port('/dev/ttyUSB0', 0x10C4)], []), []
    monkeypatch.setattr(battery.time, 'sleep', lambda s, sleep=time.sleep: sleep(0.001))
    r = battery.Reader(None, said.append)
    r.start()
    time.sleep(0.1)
    r.end = True
    r.join(2.0)
    assert not opened and said == ['battery: no data logger on USB']


def test_the_bridge_gives_more_power_with_an_emptier_battery():
    import threading
    from zane_drive.stm_bridge import StmBridge
    sent, now = [], time.monotonic()
    cfg = dict(cmd_timeout_s=0.5, require_gyro_cal=True, enabled=True, pivot_us=236, max_drive_us=300, min_drive_us=60, pivot_min_w=0.05, allow_reverse=True, battery_ref_v=12.0)
    b = types.SimpleNamespace(cfg=cfg, lock=threading.Lock(), cmd=(0.1, 0.0), cmd_time=now + 9, status=dict(mode='A', failsafe=False, calibrated=True), last_ack=None, servo=0, servo_sent=0, servo_time=now + 9,
                              need_gains=False, bucket=None, turn=None, volts=10.0, volts_t=now + 9, _next=lambda: 1, _write=lambda m: sent.append(m.decode().split('*')[0].split(',')))
    b._factor = lambda: StmBridge._factor(b)

    def power(**change):
        vars(b).update(change)
        StmBridge._send(b)
        return [abs(int(x)) for x in sent[-1][2:] if x.lstrip('-').isdigit()]
    asked = power(volts=12.0)[0]
    assert power(volts=10.0)[0] == round(asked * 1.2)                              # 12 V / 10 V
    assert power(volts_t=now - 9)[0] == asked                                      # the logger has gone quiet: as set
    assert power(volts_t=now + 9, cmd=(0.0, 1.0))[0] == round(236 * 1.2)           # turning on the spot
    assert power(cmd=(0.25, 0.0))[0] == 300                                        # never more than max_drive_us
