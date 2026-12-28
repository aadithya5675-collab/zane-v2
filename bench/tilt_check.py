"""How the MPU board sits in the rover (Pi, zane-run stopped; it only listens, nothing moves). Three times, 5 s each:
  python3 bench/tilt_check.py                            on a level floor                          -> tilt_zero_deg
  python3 bench/tilt_check.py <a> <b> nose               3-5 cm under both front wheels            -> tilt_x_axis_deg     (a, b: the numbers of the first call)
  python3 bench/tilt_check.py <a> <b> left <x_axis>      3-5 cm under both left wheels: does it say so? If not, never use level:=true
The two settings go into packages/zane_drive/config/stm.yaml."""
import math
import sys
import time


def board_axis(level, raised):
    """Where the board's x axis points, deg + left of straight ahead: raising the nose raises what points ahead."""
    return math.degrees(math.atan2(-(raised[1] - level[1]), raised[0] - level[0]))


def left_up(level, raised, x_axis):
    """How far the left side is up, deg, with the settings found so far (stm_link.rover_tilt)."""
    c, s = math.cos(math.radians(x_axis)), math.sin(math.radians(x_axis))
    return s * (raised[0] - level[0]) + c * (raised[1] - level[1])


def read(seconds=5.0):
    import serial
    s, end, got = serial.Serial('/dev/ttyAMA0', 115200, timeout=0.2), time.time() + seconds, []
    while time.time() < end:
        f = s.readline().decode('ascii', 'replace').strip().split('*')[0].split(',')
        if f[0] == '#G' and len(f) == 4:
            got.append([math.degrees(int(v) / 1000) for v in f[2:]])
    if not got:
        sys.exit('no tilt: is zane-run stopped, is the STM32 on, has it the firmware of 28 December 2026?')
    return [sum(v) / len(got) for v in zip(*got)]


if __name__ == '__main__':
    now = read()
    if len(sys.argv) < 4:
        print(f'{now[0]:.1f} {now[1]:.1f}\n    tilt_zero_deg: [{now[0]:.1f}, {now[1]:.1f}]')
        sys.exit()
    level = [float(v) for v in sys.argv[1:3]]
    up = math.hypot(now[0] - level[0], now[1] - level[1])
    few = '' if up > 2 else '   TOO LITTLE to tell: put more under the wheels'
    if sys.argv[3] == 'nose':
        a = board_axis(level, now)
        print(f'raised by {up:.1f} deg{few}\n    tilt_x_axis_deg: {90 * round(a / 90)}.0      # measured {a:.0f}')
    else:
        q = left_up(level, now, float(sys.argv[4]))
        print(f'left side up by {q:.1f} of {up:.1f} deg: ' + ('right' if q > 0.8 * up else 'WRONG, do not use level:=true') + few)
