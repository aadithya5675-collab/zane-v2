"""The TF-Luna on the servo (firmware/tf_scan), at the laptop or on the Pi. Rover still, the XIAO on USB. On the Pi the waiting rover program lets go of its port meanwhile.
    python bench/scan_check.py          the ground in front of it once a second, left to right: cm above (+) or below (-) the rest, and the hole it sees
    python bench/scan_check.py delay    with a box 40 to 60 cm ahead on flat ground: finds how far the servo is behind and stores it in the XIAO
    python bench/scan_check.py k-111    sends a key to the XIAO first (list: firmware/tf_scan/tf_scan.ino)"""
import math
import statistics as st
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages/zane_drive'))
from zane_drive import luna  # noqa: E402

DOWN = 20.0                                                     # degrees, as mounted
STEP = 5                                                        # degrees a column


def parse(line):
    """'L,12345,-12.4,55,1830' -> (ms, degrees, cm); None: another line, or an echo too weak to trust"""
    got = luna.parse(line)
    return got[:3] if got and luna.good(*got[2:]) else None


def ground(rows, deep=4.0):
    """-> {degrees: cm above the rest}, the hole as text or ''"""
    c, s = math.cos(math.radians(DOWN)), math.sin(math.radians(DOWN))
    flat = st.median(r[2] for r in rows)
    cols = {}
    for _, deg, cm in rows:
        cols.setdefault(round(deg / STEP) * STEP, []).append(cm)
    cols = {a: ((flat - st.median(q)) * s, st.median(q)) for a, q in cols.items() if len(q) > 1}
    hole = [a for a in cols if cols[a][0] < -deep]
    if not hole:
        return {a: q[0] for a, q in cols.items()}, ''
    a = min(hole, key=lambda a: cols[a][0])
    ahead, left = cols[a][1] * c * math.cos(math.radians(a)), cols[a][1] * c * math.sin(math.radians(a))
    return {a: q[0] for a, q in cols.items()}, f'HOLE {-cols[a][0]:.0f} cm deep, {ahead:.0f} cm ahead of the sensor, {abs(left):.0f} cm {"left" if left > 0 else "right"}'


def behind(rows, a, t):
    """The delay in ms at which the way to the left and the way to the right show the same; None: nothing stands out that could tell"""
    if max(r[2] for r in rows) - min(r[2] for r in rows) < 8:
        return None
    def differ(d):
        cols = {}
        for ms, _, cm in rows:
            w = 2 * math.pi * ((ms - d) % t) / t
            cols.setdefault(round(a * math.sin(w) / 3), ([], []))[math.cos(w) > 0].append(cm)
        both = [abs(st.mean(p) - st.mean(q)) for p, q in cols.values() if p and q]
        return st.mean(both) if len(both) > 5 else math.inf
    return min(range(0, min(300, t // 2), 2), key=differ)


def main():
    import serial
    from serial.tools import list_ports
    port = next((p.device for p in list_ports.comports() if p.vid == luna.USB), None)
    if not port:
        sys.exit('No XIAO found on USB. A cable that only charges does not work.')
    hold = Path(luna.HOLD)
    if hold.parent.is_dir():                                    # on the Pi
        hold.touch()
        time.sleep(1.2)
    with serial.Serial(port, 115200, timeout=1) as s:
        for k in [''] + [k for k in sys.argv[1:] if k != 'delay'] + ['d']:                 # d without a number: it only says its settings
            s.write(f'{k}\n'.encode())
        rows, sets, end, n = [], {}, time.time() + (8 if 'delay' in sys.argv else 1), 0
        while True:
            line = s.readline().decode(errors='replace')
            if line.startswith('S,'):
                sets = {k: int(x) for k, x in (q.split('=') for q in line.strip().split(',')[1:])}
                print(line.strip())
            if parse(line):
                rows.append(parse(line))
            if time.time() < end:
                continue
            if hold.parent.is_dir():
                hold.touch()
            if len(rows) < 20:
                print('No distances: check TF-Luna pin 3 on D7, pin 1 on 5V, pin 4 on GND.')
            elif 'delay' in sys.argv:
                d = behind(rows, sets['a'], sets['t']) if sets.get('a') else None
                if d is None:
                    sys.exit('Put a box 40 to 60 cm ahead of the sensor, and let the servo sweep (a30).')
                s.write(f'd{d}\n'.encode())
                sys.exit(f'The servo is {d} ms behind. Stored in the XIAO.')
            else:
                cols, hole = ground(rows)
                if n % 15 == 0:
                    print('deg  ' + ''.join(f'{a:5d}' for a in sorted(cols, reverse=True)))
                print('cm   ' + ''.join(f'{cols[a]:5.0f}' for a in sorted(cols, reverse=True)) + '   ' + hole)
                n += 1
            rows, end = [], time.time() + 1


if __name__ == '__main__':
    main()
