"""Where the lift stands, before the transmitter goes on (Pi, zane-run stopped; it only listens, nothing moves): python3 bench/lift_pose.py [seconds]
The travel fits into one turn (2026-12-28), so the STM32 count is right if the lift stood between -3 and 356 deg at power-on. A new pulley or magnet:
arms in the excavate position, cable just tight, transmitter OFF: the raw reading printed here is the new LIFT_ZERO_RAW in main.cpp."""
import re
import sys
import time
from pathlib import Path

SRC = Path(__file__).resolve().parents[1] / 'firmware' / 'stm32_esc' / 'src'          # what this checkout holds; the board must have been flashed from it
RAW0 = int(re.search(r'define LIFT_ZERO_RAW (\d+)', (SRC / 'main.cpp').read_text(encoding='utf-8'))[1])
TOP = float(re.search(r'define LIFT_TOP (\d+)', (SRC / 'lift.h').read_text(encoding='utf-8'))[1])
ZERO = RAW0 * 360 / 4096
POSES = {'dig': 0.0, 'dump': 172.0, 'idle': TOP}


def place(raw):
    """(lift angle within one turn, the pose it is within 8 deg of or None) from the encoder's 0..4095."""
    deg = (ZERO - raw * 360 / 4096) % 360
    return deg, next((k for k, p in POSES.items() if abs((deg - p + 180) % 360 - 180) <= 8), None)



if __name__ == '__main__':
    import serial
    s, end, last = serial.Serial('/dev/ttyAMA0', 115200, timeout=0.2), time.time() + float(sys.argv[1] if len(sys.argv) > 1 else 2), None
    while time.time() < end:
        f = s.readline().decode('ascii', 'replace').strip().split('*')[0].split(',')
        if f[0] == '#L' and len(f) >= 10:
            last = f
    if last is None or int(last[2]) < 0:
        sys.exit('no lift reading: is zane-run stopped, is the STM32 on, is the encoder connected?')
    deg, pose = place(int(last[2]))
    print(f'encoder raw {last[2]} (0 deg is {RAW0} in main.cpp)')
    print(f'lift {deg:.0f} deg within its turn, the STM32 counts {last[9]}; magnet gain {last[4]} (82-91 was good, 128 = too weak)')
    print(f'the angle fits {pose}: OK only if the lift really stands there AND the STM32 count fits (dig 0, dump 172, idle {TOP:.0f}), else it is a turn off' if pose else f'not in a pose: fine if the STM32 count fits what you see (0 = lowest, {TOP:.0f} = top)')
