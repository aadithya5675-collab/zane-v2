"""Pure functions: Twist -> wheel speeds -> pulse widths. No ROS, no GPIO, so they can be tested."""


def skid_mix(v, w, track_width, pivot_threshold=None):
    """Left/right wheel speeds (m/s) for forward speed v (m/s) and turn rate w (rad/s, + = left).
    If |w| >= pivot_threshold the rover pivots: forward part dropped, both sides equal and opposite
    (operator 2026-12-15: turns with equal opposite wheel speeds turn better on this rover)."""
    half = track_width / 2.0
    if pivot_threshold is not None and abs(w) >= pivot_threshold:
        return -w * half, w * half
    return v - w * half, v + w * half


def speed_to_pulse(speed, max_speed, neutral, min_off, max_off, invert):
    """Wheel speed -> pulse width (us). Zero -> neutral. Otherwise scaled between min_off and max_off
    so small commands still clear the board's deadband. invert=True means forward is below neutral."""
    if max_speed <= 0.0 or abs(speed) < 1e-4:
        return int(neutral)
    frac = min(abs(speed) / max_speed, 1.0)
    off = min_off + frac * (max_off - min_off)
    sign = 1.0 if speed > 0 else -1.0
    if invert:
        sign = -sign
    return int(round(neutral + sign * off))
