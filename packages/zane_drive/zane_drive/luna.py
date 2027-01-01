"""The TF-Luna at the front, looking at one line straight ahead (operator 2027-01-01). It is wired to the Nano of the data logger (firmware/nano_logger), which sends every distance over USB. That
port belongs to battery.py; stm_bridge hands the distances on (/luna_raw) to camera_hazards, run.launch.py luna:=true; what is done with them: hazard_map.Straight. Without it the run goes on
with the camera alone. Test it alone: bench/luna_check.py. On a servo with a XIAO, as planned on 31 December: commit 7787684."""
import os
import time

HOLD = '/dev/shm/zane_luna_test'                # bench/luna_check.py is at the port: battery.py lets go of it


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
        """When it was measured: the Nano's clock, set by the readings that came through fastest (a busy Pi hands them out up to 0.1 s late)"""
        late = time.time() - ms / 1000
        self.late = late if self.late is None or abs(late - self.late) > 1.0 else min(late, self.late + 1e-4)      # its clock may be 0.5 % slow
        return self.late + ms / 1000

    def feed(self, text):
        """The Nano's lines, some at a time"""
        rows = [got for got in map(parse, text.splitlines()) if got]
        if rows:
            self.at(rows[-1][0])                        # the newest came through fastest
        for got in rows:
            self.heard = time.monotonic()
            self.tell('the TF-Luna answers')
            self.on(self.at(got[0]), *got[1:])

    def check(self):
        if time.monotonic() - self.heard > 3.0:
            self.tell('no distances: is the Nano on USB? TF-Luna pin 3 on its D0, pin 1 on 5 V, pin 4 on GND?')
