"""The two VL53L0X and the TF-Luna at the front, for craters (operator 2026-12-29). A thread of camera_hazards, run.launch.py tof:=true / luna:=true; wiring and
reading: bench/tof_check.py. A sensor or library that is missing is named in the log ('tof: ...') and the run goes on without it.

The rule is the one of zane v1 (marker_seek.py, it worked there): while the rover drives forward, a beam that reads `drop` cm more than flat sand, or gets no
echo, CONFIRM times in a row, looks into a hole. Flat sand is what the beam read while the rover stood at the start. New, for the sun, where a VL53L0X loses
echoes of flat sand too: the more it lost in the last 5 s, the more in a row it takes; where that would be too late (LATE) it says nothing and the camera decides."""
import math
import statistics
import threading
import time
from collections import deque

RATE, CONFIRM, LATE, SURE = 20.0, 4, 8, 20      # readings a second; in a row for a hole (0.2 s as in v1) and at most; how many it wants before
# where each beam meets flat sand, m ahead and left of base_link, and what it reads there, cm (the printed mount, cad/tof_mount.py, and cad/tof_luna_holder.py)
BEAMS = {'left': (0.42, 0.065, 21.0), 'right': (0.42, -0.065, 21.0), 'luna': (0.65, 0.0, 45.0)}
OFF, NO_ECHO, SILENT = 0.0, -1.0, -2.0          # on /tof in place of the cm


class Beam:
    def __init__(self, flat, drop):
        self.flat, self.drop, self.learnt, self.run = flat, drop, [], 0
        self.past = deque(maxlen=int(5 * RATE))  # was it flat sand?

    def add(self, cm, forward, still):
        """A reading, None = no echo -> True once when it looks into a hole."""
        if still and cm is not None and len(self.learnt) < SURE:
            self.learnt.append(cm)
            usual = statistics.median(self.learnt)
            if len(self.learnt) == SURE and 0.7 * self.flat < usual < 1.4 * self.flat:         # else it stands before a hole or a stone: as drawn
                self.flat = usual
        deep = cm is None or cm > self.flat + self.drop
        if forward or still:                    # turning, the beam sweeps over things beside the way
            self.past.append(not deep)
        self.run = self.run + 1 if deep and forward else 0
        before = list(self.past)[:-self.run] if CONFIRM <= self.run <= LATE else []
        if len(before) < SURE:
            return False
        lost = min(max(1 - sum(before) / len(before), 0.01), 0.99)
        return self.run == max(CONFIRM, math.ceil(math.log(1e-5) / math.log(lost)))            # by chance once in 100,000 readings


class Reader(threading.Thread):
    """now: what each sensor reads, for /tof; on(name, cm or None) for every reading."""
    def __init__(self, names, on, say):
        super().__init__(daemon=True)
        self.names, self.on, self.say = names, on, say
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
            except Exception as e:              # noqa: BLE001  (never the end of the run)
                if not said:
                    self.say(f'tof: {type(e).__name__} {e}')
                said = True
            time.sleep(max(0.005, end - time.monotonic()))
