"""Pi <-> STM32 protocol (firmware/stm32_esc/src/main.cpp header, docs/STM32_PROTOCOL.md). Pure, tested.

ASCII lines: '$' Pi -> STM32, '#' STM32 -> Pi, comma fields, '*', two hex digits = XOR of the chars between the start
char and '*'. The receiver's CH6 sets the mode on the STM32 (~1000 O off, ~1500 M manual, ~2000 A auto); Pi commands only act in A.
"""

import os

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


def servos(seq, tilt_us, lift):
    """Servo pulses in us (500..2500), 0 = release (no pulses)."""
    return frame(f'V,{int(seq)},{int(tilt_us)},{int(lift)}')


def reset_gyro(seq):
    """The gyro counts from 0 again and measures its bias at the next second standing still (operator 2026-12-29). BUSY while the Pi drives."""
    return frame(f'Z,{int(seq)}')


def gains(seq, kp_head, kff, kp, ki, i_max, w_max):
    return frame(f'K,{int(seq)},' + ','.join(f'{float(v):.4g}' for v in (kp_head, kff, kp, ki, i_max, w_max)))


STATUS_FIELDS = ('ms', 'mode', 'rx', 'failsafe', 'right_us', 'left_us', 'tilt_us', 'lift', 'yaw', 'flags')


def parse(line):
    """'#A,seq,result*XX' -> ('A', {'seq', 'result'}) ; '#M,...*XX' -> ('M', status dict) ;
    '#R,ms,ch1..ch14*XX' -> ('R', {'ms', 'ch': [14 x us], 0 = receiver lost}) ;
    '#E,ms,mode*XX' -> ('E', {'ms', 'mode'}) on a mode change ; '#T,ms,nose,side*XX' -> ('T', (nose up, left side up)) rad, 50 Hz ;
    '#D,id,result,turned_mrad*XX' -> ('D', {'id', 'result' OK|TIMEOUT|ABORT, 'turned' rad}) ;
    '#X,id,result,tilt_us,lift*XX' -> ('X', {'id', 'result' OK|ABORT|JUMP, 'tilt_us', 'lift' encoder value}) ;
    '#S,ms=..,mode=..,...*XX' -> ('S', 'ms=..,mode=..,...'): once a second everything the board measures ; else None."""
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
            return 'X', {'id': int(f[1]), 'result': f[2], 'tilt_us': int(f[3]), 'lift': int(f[4])}
        if f[0] == 'T' and len(f) == 4:
            return 'T', (int(f[2]) / 1000.0, int(f[3]) / 1000.0)
        if f[0] == 'E' and len(f) == 3 and f[2] in ('O', 'M', 'A'):
            return 'E', {'ms': int(f[1]), 'mode': f[2]}
        if f[0] == 'S' and len(f) > 2:
            return 'S', body[2:]
        if f[0] == 'R' and len(f) >= 8:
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


SHOWN = '/dev/shm/zane_stm.log'


def show(line, _file=[]):
    """Every line from the STM32 into SHOWN, in memory only: the dashboard's serial monitor follows it, while the rover waits and while it drives. It starts
    again at 300 kB. Never in the way of the link."""
    if line.startswith(b'#T,'):                                  # 50 a second: nobody could read the others
        return
    try:
        if not _file:
            _file.append(open(SHOWN, 'ab', buffering=0))          # append: the launcher and the run's bridge take turns
        if os.fstat(_file[0].fileno()).st_size > 300_000:
            _file[0].truncate(0)
        _file[0].write(line)
    except OSError:
        pass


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
