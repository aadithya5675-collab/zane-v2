"""Pure decision for the simple forward-and-avoid mode (no ROS, so it can be unit-tested).

Points are lidar returns in the rover frame (x forward, y left, metres), rover's own body already removed.
"""


def decide(points, cfg, turning):
    """Return (v, w, turning) for one scan.

    - Strip ahead clear -> drive forward, stop turning.
    - Strip blocked -> turn on the spot. Keep the current turn direction if already turning (no dithering);
      otherwise turn toward the side with more open space.
    - If anything is inside the bucket's swing circle, a turn could hit it -> stop (never reverse).
    `turning` is +1 (left), -1 (right) or 0.
    """
    half = cfg['half_width'] + cfg['side_margin']
    front = cfg['front_x']
    stop_x = front + cfg['stop_distance']
    blocked = any(front - 0.02 < x < stop_x and abs(y) < half for x, y in points)
    if not blocked:
        return cfg['forward_speed'], 0.0, 0
    # Turning on the spot sweeps the body: the back (bucket) corners out to ~0.57 m, the front corners to ~0.39 m.
    rb2, rf2 = cfg['swing_radius'] ** 2, cfg['front_swing_radius'] ** 2
    if any(x * x + y * y < (rb2 if x < 0 else rf2) for x, y in points):
        return 0.0, 0.0, turning   # something the body would sweep into: wait instead of turning
    if turning == 0:
        near = cfg['side_window']
        left = sum(1 for x, y in points if y > 0 and x * x + y * y < near * near)
        right = sum(1 for x, y in points if y < 0 and x * x + y * y < near * near)
        turning = 1 if left <= right else -1   # fewer close points on that side = more open
    return 0.0, turning * cfg['turn_rate'], turning
