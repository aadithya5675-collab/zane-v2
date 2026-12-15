"""Pure decision for the simple forward-and-avoid mode (no ROS, so it can be unit-tested).

Points are lidar returns in the rover frame (x forward, y left, metres), rover's own body already removed.
Three zones in the strip ahead (body width + side_margin):
  stop zone  (bumper .. stop_distance)              -> turn on the spot toward the open side
  steer zone (stop_distance .. stop_distance+steer)  -> keep driving, slower, curving away from what is there
  beyond                                            -> straight ahead
A started turn continues until the strip is clear clear_margin past the stop zone (no stop-start-stop).
Never reverses. If a turn would sweep the body into something, it waits.
"""


def _in_strip(points, x0, x1, half):
    return [(x, y) for x, y in points if x0 < x < x1 and abs(y) < half]


def decide(points, cfg, turning):
    """Return (v, w, turning) for one scan. `turning` is +1 (left), -1 (right) or 0."""
    half = cfg['half_width'] + cfg['side_margin']
    front = cfg['front_x']
    stop_x = front + cfg['stop_distance']
    clear_x = stop_x + (cfg['clear_margin'] if turning else 0.0)   # finish a turn with some room to spare
    if _in_strip(points, front - 0.02, clear_x, half):
        # Turning on the spot sweeps the body: the back (bucket) corners to ~0.57 m, the front corners to ~0.39 m.
        rb2, rf2 = cfg['swing_radius'] ** 2, cfg['front_swing_radius'] ** 2
        if any(x * x + y * y < (rb2 if x < 0 else rf2) for x, y in points):
            return 0.0, 0.0, turning   # something the body would sweep into: wait instead of turning
        if turning == 0:
            near = cfg['side_window']
            left = sum(1 for x, y in points if y > 0 and x * x + y * y < near * near)
            right = sum(1 for x, y in points if y < 0 and x * x + y * y < near * near)
            turning = 1 if left <= right else -1   # fewer close points on that side = more open
        return 0.0, turning * cfg['turn_rate'], turning
    ahead = _in_strip(points, stop_x, stop_x + cfg['steer_distance'], half)
    if ahead:
        mean_y = sum(y for _, y in ahead) / len(ahead)
        away = -1.0 if mean_y > 0 else 1.0   # obstacle on the left half -> curve right, and vice versa
        return cfg['forward_speed'] * cfg['steer_speed_factor'], away * cfg['steer_rate'], 0
    return cfg['forward_speed'], 0.0, 0
