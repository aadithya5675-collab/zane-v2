"""Where the lift stands, before the transmitter goes on (Pi, zane-run stopped; it only listens, nothing moves): python3 bench/lift_pose.py [seconds]
The encoder's value, 4096 to a turn, counted on past 0 and 4095. A new pulley or magnet: take every pose again in the dashboard."""
import re
import sys
import time
from pathlib import Path

if __name__ == '__main__':
    import serial
    src = (Path(__file__).resolve().parents[1] / 'firmware/stm32_esc/src/sequences.h').read_text(encoding='utf-8')      # what this checkout holds; the board must have been flashed from it
    top, low = (int(re.search(rf'define LIFT_{k} \((-?\d+)\)', src)[1]) for k in ('TOP', 'LOW'))
    s, end, last = serial.Serial('/dev/ttyAMA0', 115200, timeout=0.2), time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 2), None
    while time.time() < end:
        f = s.readline().decode('ascii', 'replace').strip().split('*')[0].split(',')
        if f[0] == '#L' and len(f) >= 10:
            last = f
    if last is None or int(last[2]) < 0:
        sys.exit('no lift reading: is zane-run stopped, is the STM32 on, is the encoder connected?')
    at = int(last[9])
    print(f'encoder {last[2]}, counted {at}; the steps use {low} to {top}; magnet gain {last[4]} (40-90 was good, 128 = too weak)')
    print('inside the travel' if low <= at <= top else 'OUTSIDE the travel: AUTO would drive it to the nearer end. If it does not really stand there, it is a turn off: bring it between the poses and press reset')
