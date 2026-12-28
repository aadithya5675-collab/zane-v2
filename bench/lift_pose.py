"""Where the lift stands, before the transmitter goes on (Pi, zane-run stopped; it only listens, nothing moves): python3 bench/lift_pose.py [seconds]
The travel (0..344 deg) fits into one turn (2026-12-28), so the STM32 count is right if the lift stood between -8 and 352 deg at power-on."""
import sys
import time

ZERO = 4059 * 360 / 4096                            # LIFT_ZERO in firmware/stm32_esc/src/main.cpp
POSES = {'dig': 0.0, 'idle / dump': 344.0}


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
    print(f'lift {deg:.0f} deg within its turn, the STM32 counts {last[9]}; magnet gain {last[4]} (82-91 was good, 128 = too weak)')
    print(f'the angle fits {pose}: OK only if the lift really stands there AND the STM32 count fits (dig 0, idle and dump 344), else it is a turn off' if pose else 'not in a pose: fine if the STM32 count fits what you see (0 = lowest, 344 = top)')
