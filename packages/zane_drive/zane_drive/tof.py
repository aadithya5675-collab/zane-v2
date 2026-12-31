"""The two VL53L0X and the TF-Luna at the front, for craters (operator 2026-12-29). A thread of camera_hazards, run.launch.py tof:=true / luna:=true; wiring and
reading: bench/tof_check.py. A sensor or library that is missing is named in the log ('tof: ...') and the run goes on without it.

The rule (operator 2026-12-31): how deep the spot a beam meets lies under the sand the wheels stand on, with the nose-up angle of the gyro board taken off (deeper()).
A crater is a deep hole under one beam, or a small dip under a beam where the camera sees a small dip too (camera_hazards._on_tof). In simulated drives over
uneven sand the angle and the second witness took away most of the false ones (100 -> 1-20 per 100 m, by the kind of sand; never tried on real sand)."""
import math
import statistics
import threading
import time
from collections import deque

RATE, CONFIRM, SURE = 20.0, 3, 100              # readings a second; in a row for a dip or a hole; how many before it is known what the beam usually reads
# where each beam meets flat sand, m ahead and left of base_link, and what it reads there, cm (the printed mount, cad/tof_mount.py, and cad/tof_luna_holder.py)
BEAMS = {'left': (0.42, 0.065, 21.0), 'right': (0.42, -0.065, 21.0), 'luna': (0.65, 0.0, 45.0)}
DOWN = {'left': 45.0, 'right': 45.0, 'luna': 25.0}                  # deg
REAR = -0.41                                    # m, the rear wheels
OFF, NO_ECHO, SILENT = 0.0, -1.0, -2.0          # on /tof in place of the cm


def deeper(name, cm, nose):
    """cm the spot lies under the sand at the wheels. nose: rad, up. With the nose up a beam reaches further on flat sand too, so then it counts from the level of
    the rear wheels; else from the plane of all four."""
    x, _, flat = BEAMS[name]
    a, up = math.radians(DOWN[name]), max(nose, 0.0)
    high, ahead = flat * math.sin(a), 100 * (x - REAR) - flat * math.cos(a)                  # the sensor over the sand, and ahead of the rear wheels
    return cm * math.sin(a - up) - high * math.cos(up) - ahead * math.sin(up)


class Beam:
    def __init__(self, name, dip, hole):
        self.name, self.limits, self.runs, self.deep, self.quiet = name, (dip, hole), [0, 0], math.inf, 0       # deep: cm at the last reading, inf = not known
        self.past = deque(maxlen=int(30 * RATE))         # what it usually finds is flat sand, whatever the mount and the board's zero are off by

    def add(self, cm, nose, forward):
        """A reading in cm (None = no echo) and the nose's angle (None = not known): both None say nothing -> 1 a dip, 2 a deep hole, each once; else 0"""
        if cm is None or nose is None:
            self.deep, self.quiet = math.inf, self.quiet + 1
            return 0
        if self.quiet > RATE / 2:                # without an echo for half a second (sun): what it saw before lies elsewhere
            self.runs = [0, 0]
        self.quiet, d = 0, deeper(self.name, cm, nose)
        self.deep = d - (statistics.median(self.past) if len(self.past) >= SURE else 0.0)
        if forward:                             # turning, the beam sweeps over things beside the way
            self.past.append(d)
        self.runs = [n + 1 if forward and self.deep > limit else 0 for n, limit in zip(self.runs, self.limits)]
        return 2 if self.runs[1] == CONFIRM else int(self.runs[0] == CONFIRM)


class Reader(threading.Thread):
    """now: what each sensor reads, for /tof; on(name, cm or None) for every reading, after() when all were read."""
    def __init__(self, names, on, say, after=lambda: None):
        super().__init__(daemon=True)
        self.names, self.on, self.say, self.after = names, on, say, after
        self.now = {n: SILENT if n in names else OFF for n in BEAMS}
        self.vl, self.port, self.buf, self.bad, self.tried = {}, None, b'', {n: 0 for n in names}, {}

    def _open(self, what, how):
        """how(), again every 5 s at most, until it works."""
        if time.monotonic() - self.tried.get(what, -9.0) < 5.0:
            return None
        first, self.tried[what] = what not in self.tried, time.monotonic()
        try:
            return how()
        except Exception as e:                  # noqa: BLE001  (no library, no port, not wired: the run goes on)
            if first:
                self.say(f'tof: {what} not available: {type(e).__name__} {e}')

    def _read(self, name):
        """cm, None = no echo; raises when it does not answer"""
        import tof_check                        # bench/, as ground_align in camera_hazards
        if name != 'luna':
            mm = self.vl[name].range
            return mm / 10 if 0 < mm < 1200 else None
        self.buf = (self.buf + self.port.read(400))[-40:]
        got = tof_check.luna(self.buf)
        if got is None:
            raise TimeoutError('no frame')
        self.buf = b''
        return got[0] if 100 <= got[1] < 65535 else None

    def step(self):
        import tof_check
        ways = [n for n in self.names if n != 'luna']
        if ways and not any(n in self.vl for n in ways) or any(self.bad[n] >= 20 for n in ways if n in self.vl):       # hung: a reset by XSHUT frees it (v1)
            self.vl = self._open('VL53L0X', lambda: tof_check.open_vl(lambda s: self.say('tof: ' + s))) or {}
            self.bad.update(dict.fromkeys(ways, 0))
        if 'luna' in self.names and self.port is None:
            import serial
            self.port = self._open('TF-Luna', lambda: serial.Serial('/dev/ttyAMA2', 115200, timeout=0))
        for n in self.names:
            if (self.port is None) if n == 'luna' else n not in self.vl:
                self.now[n] = SILENT
                continue
            try:
                cm = self._read(n)
            except Exception as e:              # noqa: BLE001  (a bad read on the bus)
                self.bad[n] += 1
                if self.bad[n] == 10:
                    self.now[n] = SILENT
                    self.say(f'tof: {n} does not answer: {type(e).__name__} {e}')
                continue
            self.bad[n] = 0
            self.now[n] = NO_ECHO if cm is None else float(cm)
            self.on(n, cm)

    def run(self):
        said = False
        while True:
            end = time.monotonic() + 1 / RATE
            try:
                self.step()
                self.after()
            except Exception as e:              # noqa: BLE001  (never the end of the run)
                if not said:
                    self.say(f'tof: {type(e).__name__} {e}')
                said = True
            time.sleep(max(0.005, end - time.monotonic()))
