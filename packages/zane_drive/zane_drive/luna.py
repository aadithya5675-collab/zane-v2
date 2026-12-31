"""The TF-Luna on a servo at the front (operator 2026-12-31). A XIAO ESP32 (firmware/tf_scan) swings it to and fro and sends every distance with its angle over USB. That port belongs to
battery.py, as the data logger's lines come through it too; stm_bridge hands the distances on (/luna_raw) to camera_hazards, run.launch.py luna:=true; what is done with them:
hazard_map.Swept. Without the XIAO the run goes on with the camera alone. Test it alone: bench/scan_check.py"""
import os
import time

HOLD = '/dev/shm/zane_xiao_test'                # bench/scan_check.py is at the port: battery.py lets go of it
USB = 0x303A                                    # the maker of the XIAO's USB port


def held():
    try:
        return time.time() - os.path.getmtime(HOLD) < 5.0
    except OSError:
        return False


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


class Reader:
    """on(time, degrees left, cm, strength) for every reading; say(text) once for each thing that is wrong"""
    def __init__(self, on, say):
        self.on, self.say, self.said, self.late, self.heard = on, say, None, None, time.monotonic()

    def tell(self, text):
        if text != self.said:
            self.said = text
            self.say('luna: ' + text)

    def at(self, ms):
        """When it was measured: the XIAO's clock, set by the readings that came through fastest (a busy Pi hands them out up to 0.1 s late)"""
        late = time.time() - ms / 1000
        self.late = late if self.late is None or abs(late - self.late) > 1.0 else min(late, self.late + 1e-5)      # its clock may be 0.1 % slow
        return self.late + ms / 1000

    def feed(self, text):
        """The XIAO's lines, some at a time"""
        rows = [got for got in map(parse, text.splitlines()) if got]
        if rows:
            self.at(rows[-1][0])                        # the newest came through fastest
        for got in rows:
            self.heard = time.monotonic()
            self.tell('the TF-Luna answers')
            self.on(self.at(got[0]), *got[1:])

    def check(self):
        if time.monotonic() - self.heard > 3.0:
            self.tell('no distances: is the XIAO on USB? TF-Luna pin 3 on D7, pin 1 on 5V, pin 4 on GND?')
