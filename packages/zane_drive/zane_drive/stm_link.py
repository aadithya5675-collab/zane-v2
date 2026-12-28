"""Pi <-> STM32 protocol (firmware/stm32_esc/src/main.cpp header, docs/STM32_PROTOCOL.md). Pure, tested.

ASCII lines: '$' Pi -> STM32, '#' STM32 -> Pi, comma fields, '*', two hex digits = XOR of the chars between the start
char and '*'. The receiver's CH6 sets the mode on the STM32 (~1000 O off, ~1500 M manual, ~2000 A auto); Pi commands only act in A.
"""

import math

# Forward pulse offset per m/s. shortcut: nominal, 178 us = 0.15 m/s (the cruise the operator set); the real speed at
# 178 us is not measured yet. It only converts units between nodes: the effort sent is what the planner chose in us.
US_PER_MPS = 178.0 / 0.15


def checksum(body):
    x = 0
    for ch in body:
        x ^= ord(ch)
    return x


def frame(body):
    return f'${body}*{checksum(body):02X}\n'.encode()


def cmd(seq, mode, effort_us, arg_milli):
    """Drive: S stop | D forward at effort_us with yaw rate arg (mrad/s, + left; 0 = hold heading) | B the same
    backward (test sequence only; the planner never reverses) | P pivot at effort_us, direction = sign(arg)."""
    assert mode in ('S', 'D', 'B', 'P')
    return frame(f'C,{int(seq)},{mode},{int(effort_us)},{int(round(arg_milli))}')


def turn(seq, turn_id, effort_us, angle_rad):
    """Turn on the spot by angle_rad (+ left) at effort_us; the STM32 measures it with its gyro, stops, and reports
    '#D'. Repeat the same turn_id as keep-alive while waiting."""
    return frame(f'T,{int(seq)},{int(turn_id)},{int(effort_us)},{int(round(angle_rad * 1000))}')


def bucket(seq, bucket_id, routine):
    """Bucket routine on the STM32: 'E' excavate | 'D' dump (servo moves + drive, run there); it reports '#X' when
    done. Repeat the same bucket_id as keep-alive while waiting."""
    assert routine in ('E', 'D')
    return frame(f'X,{int(seq)},{int(bucket_id)},{routine}')


def servos(seq, tilt_us, lift_us):
    """Servo pulses in us (500..2500), 0 = release (no pulses)."""
    return frame(f'V,{int(seq)},{int(tilt_us)},{int(lift_us)}')


def gains(seq, kp_head, kff, kp, ki, i_max, w_max):
    return frame(f'K,{int(seq)},' + ','.join(f'{float(v):.4g}' for v in (kp_head, kff, kp, ki, i_max, w_max)))


STATUS_FIELDS = ('ms', 'mode', 'rx', 'failsafe', 'right_us', 'left_us', 'tilt_us', 'lift_us', 'yaw', 'flags')


def parse(line):
    """'#A,seq,result*XX' -> ('A', {'seq', 'result'}) ; '#M,...*XX' -> ('M', status dict) ;
    '#R,ms,ch1..ch6*XX' -> ('R', {'ms', 'ch': [6 x us], 0 = receiver lost}) ;
    '#E,ms,mode*XX' -> ('E', {'ms', 'mode'}) on a mode change ;
    '#D,id,result,turned_mrad*XX' -> ('D', {'id', 'result' OK|TIMEOUT|ABORT, 'turned' rad}) ;
    '#X,id,result,tilt_us,lift_us*XX' -> ('X', {'id', 'result' OK|ABORT, 'tilt_us', 'lift_us'}) ;
    '#G,ms,nose_up_mrad,left_up_mrad*XX' -> ('G', {'ms', 'tilt': (rad, rad)}) ; else None."""
    if isinstance(line, bytes):
        line = line.decode('ascii', 'replace')
    line = line.strip()
    if len(line) < 5 or line[0] != '#' or line[-3] != '*':
        return None
    body = line[1:-3]
    try:
        if int(line[-2:], 16) != checksum(body):
            return None
        f = body.split(',')
        if f[0] == 'A' and len(f) == 3:
            return 'A', {'seq': int(f[1]), 'result': f[2]}
        if f[0] == 'D' and len(f) == 4:
            return 'D', {'id': int(f[1]), 'result': f[2], 'turned': int(f[3]) / 1000.0}
        if f[0] == 'X' and len(f) == 5:
            return 'X', {'id': int(f[1]), 'result': f[2], 'tilt_us': int(f[3]), 'lift_us': int(f[4])}
        if f[0] == 'E' and len(f) == 3 and f[2] in ('O', 'M', 'A'):
            return 'E', {'ms': int(f[1]), 'mode': f[2]}
        if f[0] == 'G' and len(f) == 4:
            return 'G', {'ms': int(f[1]), 'tilt': (int(f[2]) / 1000.0, int(f[3]) / 1000.0)}
        if f[0] == 'R' and len(f) == 8:
            return 'R', {'ms': int(f[1]), 'ch': [int(x) for x in f[2:]]}
        if f[0] == 'M' and len(f) == 11:
            d = dict(zip(STATUS_FIELDS, f[1:]))
            for k in STATUS_FIELDS:
                if k != 'mode':
                    d[k] = int(d[k])
            d['rx'], d['failsafe'] = bool(d['rx']), bool(d['failsafe'])
            d['yaw'] = d['yaw'] / 1000.0
            d['calibrated'] = bool(d['flags'] & 1)
            d['i2c_error'] = bool(d['flags'] & 2)
            d['saturated'] = bool(d['flags'] & 4)
            return 'M', d
    except ValueError:
        return None
    return None


def rover_tilt(board, zero_deg, x_axis_deg):
    """(nose up, left side up) of the rover, rad, from the same of the MPU board: zero_deg = what the board says on a level floor, x_axis_deg = where
    its x axis points, + left of straight ahead (bench/tilt_check.py measures both)."""
    a, b = (v - math.radians(z) for v, z in zip(board, zero_deg))
    c, s = math.cos(math.radians(x_axis_deg)), math.sin(math.radians(x_axis_deg))
    return c * a - s * b, s * a + c * b


def twist_to_cmd(v, w, pivot_us, max_drive_us, min_drive_us, pivot_min_w=1e-3, allow_reverse=False):
    """Planner Twist -> (mode, effort_us, arg_milli). v m/s (via US_PER_MPS), w rad/s (+ left). Never backward.
    The STM32 pivots at a fixed effort, so a pivot scaled down below pivot_min_w (by the collision monitor's approach
    action) means 'brake': stop instead of a full-strength turn. allow_reverse: v < 0 = back off (B) at yaw rate w (0 = hold heading)."""
    if v < 0.0 and allow_reverse:                 # planned reverse when wedged; yaw rate held by the STM32
        return 'B', int(round(min(max(-v * US_PER_MPS, min_drive_us), max_drive_us))), (0.0 if abs(w) < 1e-3 else w * 1000.0)
    if v <= 0.0:
        if abs(w) < pivot_min_w:
            return 'S', 0, 0
        return 'P', int(pivot_us), (1000 if w > 0 else -1000)
    effort = int(round(min(max(v * US_PER_MPS, min_drive_us), max_drive_us)))
    return 'D', effort, (0.0 if abs(w) < 1e-3 else w * 1000.0)     # 0 = the STM32 holds its heading
