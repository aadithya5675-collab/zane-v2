"""Where the lift stands, before the transmitter goes on (Pi, zane-run stopped; it only listens, nothing moves): python3 bench/lift_pose.py [seconds]
The encoder knows one turn only. The STM32 counts right after a start only when the lift stood close to dig, dump or idle."""
import sys
import time

ZERO = 268.0                                     # LIFT_ZERO in firmware/stm32_esc/src/main.cpp
POSES = {'dig': 2.0, 'dump': 275.0, 'idle': 434.0}


def place(raw):
    """(lift angle within one turn, the pose it is within 8 deg of or None) from the encoder's 0..4095."""
    deg = (ZERO - raw * 360 / 4096) % 360
    return deg, next((k for k, p in POSES.items() if abs((deg - p + 180) % 360 - 180) <= 8), None)


assert place(round(276.6 * 4096 / 360))[1] is None      # 26 December, 351 deg: 11 deg from dig, but nearly a turn above it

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
    print(f'OK: close to {pose}' if pose else 'NOT IN A POSE: do not switch the transmitter on, it may turn one turn too far')
