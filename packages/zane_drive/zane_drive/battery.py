"""The data logger (firmware/nano_logger: Arduino Nano with an INA226) on a USB port of the Pi: battery voltage, current and energy, five times a second. A thread of the
program that has the STM32's port at the time: auto_launcher while the rover waits, stm_bridge while it drives, else the dashboard's live view (bench/dashboard.py LIVE).
No logger, or one that says nothing: named once in the log, and the run goes on without it."""
import threading
import time

from zane_drive import stm_link

KEYS = 'ms', 'run_s', 'volts', 'amps', 'watts', 'wh', 'mah', 'shunt_mv', 'shunt'      # a line of the logger's CSV mode
QUIET_S = 6.0                                   # a port without a reading for this long is let go: another adapter, or the logger hangs (opening it again restarts it)
CHIPS = 0x1A86, 0x0403, 0x2341, 0x2A03          # USB makers of the Nanos (CH340, FTDI, Arduino): never the lidar's CP2102, opening its port stops its motor


def parse(line):
    """b'40000,38,12.000,2.000,24.00,0.2587,21.56,1.500,100A' -> dict; None: another line of the logger, or a damaged one."""
    f = line.decode('ascii', 'replace').strip().split(',')
    try:
        d = {k: float(v) for k, v in zip(KEYS[:-1], f)}
    except ValueError:
        return None
    return {**d, 'shunt': f[-1]} if len(f) == len(KEYS) and f[-1] in ('R100', 'R010', 'R002', '100A') and 0.0 <= d['volts'] < 40.0 else None


def text(d):
    """For /battery and the dashboard, as /stm/serial: 'volts=12.00,amps=2.00,...'"""
    return ','.join(f'{k}={d[k]:.{n}f}' for k, n in (('volts', 2), ('amps', 2), ('watts', 1), ('wh', 3), ('mah', 1), ('run_s', 0))) + f",shunt={d['shunt']}"


def frame(d):
    """The same as a line like the STM32's, for stm_link.SHOWN."""
    body = 'V,' + text(d)
    return f'#{body}*{stm_link.checksum(body):02X}\n'.encode()


def effort_factor(ref, volts):
    """What a power for the motors is multiplied by, so that they get the same voltage as with a battery at ref V. ref 0: off. At most 25 % more, 10 % less."""
    return min(max(ref / volts, 0.9), 1.25) if ref > 0.0 and volts is not None and volts > 6.0 else 1.0


class Reader(threading.Thread):
    """on(dict) for every reading, say(text) once for each thing that is wrong; end = True lets go of the port."""
    def __init__(self, on, say):
        super().__init__(daemon=True)
        self.on, self.say, self.end, self.said = on, say, False, None

    def _tell(self, t):
        if t != self.said:
            self.said = t
            self.say('battery: ' + t)

    def _listen(self, ser):
        asked, heard, other = -9.0, time.monotonic(), ''
        while not self.end and time.monotonic() - heard < QUIET_S:
            line = ser.readline()
            now, d = time.monotonic(), parse(line)
            if d is not None:
                heard = now
                self._tell(f"data logger on {ser.port}, {d['volts']:.1f} V")
                self.on(d)
            elif line.startswith(b'T=') and now - asked > 1.0:       # its lines for people: 'c' switches to the ones with commas
                asked = now
                ser.write(b'c')
            elif line.strip():
                other = line.decode('ascii', 'replace').strip()
        if not self.end:
            self._tell(f'no reading on {ser.port}' + (f', it says: {other[:60]}' if other else ''))

    def run(self):
        while not self.end:
            try:
                import serial
                from serial.tools import list_ports
                ports = [p.device for p in list_ports.comports() if p.vid in CHIPS]
                if not ports:
                    self._tell('no data logger on USB')
                for port in ports:
                    if not self.end:
                        with serial.Serial(port, 115200, timeout=0.5) as ser:     # opening it restarts the Nano: the first reading comes after 3 s
                            self._listen(ser)
            except Exception as e:              # noqa: BLE001  (unplugged, no library: never the end of the run)
                self._tell(f'{type(e).__name__} {e}')
            for _ in range(10):                 # again after 5 s
                if not self.end:
                    time.sleep(0.5)
