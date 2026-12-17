"""Pi <-> STM32 drive worker protocol (firmware/stm32_esc/src/main.cpp, docs/STM32_PROTOCOL.md). Pure, tested.

Frames are ASCII lines: '$' (Pi -> STM32) or '#' (STM32 -> Pi), comma fields, '*', two hex digits = XOR of the
characters between the start char and '*'.
"""

# Forward pulse offset per m/s. shortcut: nominal, 178 us = 0.15 m/s (the cruise the operator set); the real speed at
# 178 us is not measured yet (variable_speed_proposal M1). It only converts units between nodes: the effort sent
# is what the planner chose in us.
US_PER_MPS = 178.0 / 0.15


def checksum(body):
    x = 0
    for ch in body:
        x ^= ord(ch)
    return x


def frame(body):
    return f'${body}*{checksum(body):02X}\n'.encode()


def cmd(seq, mode, effort_us, arg_milli):
    """mode S stop | H heading (arg mrad) | R yaw rate (arg mrad/s, + left) | P pivot (sign of arg = direction)."""
    assert mode in 'SHRP' and len(mode) == 1
    return frame(f'C,{int(seq) & 0xFFFF},{mode},{int(effort_us)},{int(round(arg_milli))}')


def gains(kp_head, kff_rate, kp_rate, ki_rate, i_max, w_max):
    return frame('K,' + ','.join(f'{float(v):.4g}' for v in (kp_head, kff_rate, kp_rate, ki_rate, i_max, w_max)))


def zero_yaw():
    return frame('Z')


IMU_FIELDS = ('ms', 'gx', 'gy', 'gz', 'ax', 'ay', 'az', 'yaw')
STATUS_FIELDS = ('ms', 'seq', 'mode', 'right_us', 'left_us', 'flags')


def parse(line):
    """'#I,...*XX' -> ('I', dict in SI units) ; '#S,...*XX' -> ('S', dict) ; anything else or bad checksum -> None."""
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
        if f[0] == 'I' and len(f) == 9:
            v = [int(x) for x in f[1:]]
            d = dict(zip(IMU_FIELDS, v))
            for k in ('gx', 'gy', 'gz', 'ax', 'ay', 'az', 'yaw'):
                d[k] = d[k] / 1000.0          # mrad/s -> rad/s, mm/s^2 -> m/s^2, mrad -> rad
            return 'I', d
        if f[0] == 'S' and len(f) == 7:
            d = dict(zip(STATUS_FIELDS, f[1:]))
            for k in ('ms', 'seq', 'right_us', 'left_us', 'flags'):
                d[k] = int(d[k])
            d['failsafe'] = bool(d['flags'] & 1)
            d['calibrated'] = bool(d['flags'] & 2)
            d['i2c_error'] = bool(d['flags'] & 4)
            d['saturated'] = bool(d['flags'] & 8)
            return 'S', d
    except ValueError:
        return None
    return None


def twist_to_cmd(v, w, held_heading, pivot_us, max_drive_us, min_drive_us):
    """Planner Twist -> (mode, effort_us, arg_milli). v m/s (converted with US_PER_MPS), w rad/s (+ left).
    Straight (w == 0) holds `held_heading` (rad), the yaw the Pi locked when the rover started going straight."""
    if v <= 0.0:                               # never backward (operator 2026-12-15)
        if abs(w) < 1e-3:
            return 'S', 0, 0
        return 'P', int(pivot_us), (1000 if w > 0 else -1000)
    effort = int(round(min(max(v * US_PER_MPS, min_drive_us), max_drive_us)))
    if abs(w) < 1e-3:
        return 'H', effort, held_heading * 1000.0
    return 'R', effort, w * 1000.0
