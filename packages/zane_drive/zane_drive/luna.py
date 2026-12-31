"""The TF-Luna on a servo at the front, read over USB (operator 2026-12-31). A XIAO ESP32 (firmware/tf_scan) swings it to and fro and sends every distance with its angle.
A thread of camera_hazards, run.launch.py luna:=true; what is done with it: hazard_map.Swept. Without the XIAO the run goes on with the camera alone.
Test it alone: bench/scan_check.py"""
import threading
import time

USB = 0x303A                                    # the maker of the XIAO's USB port


def parse(line):
    """'L,12345,-12.4,55,1830' -> (ms, degrees left, cm, strength); None: another line"""
    f = line.strip().split(',')
    try:
        return (int(f[1]), float(f[2]), int(f[3]), int(f[4])) if f[0] == 'L' and len(f) == 5 else None
    except ValueError:
        return None


def good(cm, strength):
    """False: no echo, or one too weak or too strong to trust (TF-Luna data sheet)"""
    return cm >= 20 and 100 <= strength < 65535


class Reader(threading.Thread):
    """on(time, degrees left, cm, strength) for every reading; say(text) once for each thing that is wrong"""
    def __init__(self, on, say):
        super().__init__(daemon=True)
        self.on, self.say, self.said, self.late = on, say, None, None

    def tell(self, text):
        if text != self.said:
            self.said = text
            self.say('luna: ' + text)

    def at(self, ms):
        """When it was measured: the XIAO's clock, set by the readings that came through fastest (a busy Pi hands them out up to 0.1 s late)"""
        late = time.time() - ms / 1000
        self.late = late if self.late is None or abs(late - self.late) > 1.0 else min(late, self.late + 1e-5)      # its clock may be 0.1 % slow
        return self.late + ms / 1000

    def listen(self, port):
        heard = time.monotonic()
        while time.monotonic() - heard < 3.0:
            got = parse(port.readline().decode('ascii', 'replace'))
            if got:
                heard = time.monotonic()
                self.tell('the TF-Luna answers')
                self.on(self.at(got[0]), *got[1:])
        self.tell('the XIAO sends no distances: TF-Luna pin 3 on D7, pin 1 on 5V, pin 4 on GND?')

    def run(self):
        while True:
            try:
                import serial
                from serial.tools import list_ports
                port = next((p.device for p in list_ports.comports() if p.vid == USB), None)
                if port:
                    with serial.Serial(port, 115200, timeout=0.5) as s:
                        self.listen(s)
                else:
                    self.tell('no XIAO on USB')
            except Exception as e:              # noqa: BLE001  (unplugged, no library: never the end of the run)
                self.tell(f'{type(e).__name__} {e}')
            time.sleep(3.0)
