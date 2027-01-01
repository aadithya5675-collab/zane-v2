"""The TF-Luna at the front and the data logger it is wired to (firmware/nano_logger), at the laptop or on the Pi. Rover still, the Nano on USB. On the Pi the waiting rover program lets go of its
port meanwhile.
    python bench/luna_check.py          once a second: readings, cm, strength, where that spot lies against flat ground, and the battery"""
import statistics as st
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages/zane_drive'))
from zane_drive import battery, luna, tof  # noqa: E402


def words(rows):
    """rows: (cm, strength) of one second -> what they say"""
    if not rows:
        return 'No distances: TF-Luna pin 3 on D0 of the Nano, pin 1 on 5 V, pin 4 on GND?'
    ok, strength = [cm for cm, s in rows if luna.good(cm, s)], st.median(s for _, s in rows)
    if len(ok) <= len(rows) / 2:
        return f'{len(rows)} readings, {len(rows) - len(ok)} without a good echo, strength {strength:.0f}'
    cm = st.median(ok)
    return f"{len(rows)} readings, {cm:.0f} cm, strength {strength:.0f}: {round(-tof.deeper('luna', cm, 0.0)):+d} cm against flat ground"


def main():
    import serial
    from serial.tools import list_ports
    port = next((p.device for p in list_ports.comports() if p.vid in battery.CHIPS), None)
    if not port:
        sys.exit('No Nano found on USB. A cable that only charges does not work.')
    hold = Path(luna.HOLD)
    if hold.parent.is_dir():                                    # on the Pi
        hold.touch()
        time.sleep(1.2)
    with serial.Serial(port, 115200, timeout=0.3) as s:
        rows, volts, end = [], '', time.time() + 3              # the Nano may restart when its port is opened
        while True:
            line = s.readline()
            got, power = luna.parse(line.decode(errors='replace')), battery.parse(line)
            if got:
                rows.append(got[2:])
            if power:
                volts = f", battery {power['volts']:.1f} V {power['amps']:.1f} A"
            if time.time() > end:
                if hold.parent.is_dir():
                    hold.touch()
                print(words(rows) + volts)
                rows, end = [], time.time() + 1


if __name__ == '__main__':
    main()
