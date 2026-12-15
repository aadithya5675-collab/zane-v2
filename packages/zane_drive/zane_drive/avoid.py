"""Pure decision for the simple forward-and-avoid mode (numpy, no ROS; unit-tested).

pts: (N, 2) array of lidar returns in the rover frame (x forward, y left, metres), own body removed.
Zones in the strip ahead (body width + side_margin):
  stop zone  (bumper .. stop_distance)             -> turn on the spot toward the nearest gap
  steer zone (stop_distance .. +steer_distance)     -> keep driving slower, curving away
  beyond                                           -> straight
Gap prediction: for each turn direction the rover's real outline is rotated in step_deg steps; a turn angle
counts only if the body sweeps there without touching any point, and the chosen angle is the smallest one
after which the strip ahead is clear (the body fits through). Never reverses.
"""
import numpy as np


def _rotate(pts, phi):
    """Points seen from the rover after it has turned by phi (rad, + = left)."""
    c, s = np.cos(phi), np.sin(phi)
    return np.column_stack((c * pts[:, 0] + s * pts[:, 1], -s * pts[:, 0] + c * pts[:, 1]))


def _body_hit(pts, cfg):
    m = cfg['body_margin']
    return np.any((pts[:, 0] > cfg['back_x'] - m) & (pts[:, 0] < cfg['front_x'] + m)
                  & (np.abs(pts[:, 1]) < cfg['half_width'] + m))


def _strip(pts, cfg, x1):
    half = cfg['half_width'] + cfg['side_margin']
    return (pts[:, 0] > cfg['front_x'] - 0.02) & (pts[:, 0] < x1) & (np.abs(pts[:, 1]) < half)


def find_gap(pts, cfg):
    """Per direction (+1 left, -1 right): (smallest clear angle or None, furthest reachable angle) in rad."""
    clear_x = cfg['front_x'] + cfg['stop_distance'] + cfg['clear_margin']
    step = np.radians(cfg['step_deg'])
    out = {}
    for d in (1, -1):
        gap, reach = None, 0.0
        for k in range(1, int(cfg['max_turn_deg'] / cfg['step_deg']) + 1):
            rp = _rotate(pts, d * k * step)
            if _body_hit(rp, cfg):
                break                      # the body would touch something turning this far
            reach = k * step
            if gap is None and not _strip(rp, cfg, clear_x).any():
                gap = k * step
                break
        out[d] = (gap, reach)
    return out


def decide(pts, cfg, turning):
    """Return (v, w, turning) for one scan. `turning` is +1 (left), -1 (right) or 0."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    stop_x = cfg['front_x'] + cfg['stop_distance'] + (cfg['clear_margin'] if turning else 0.0)
    if _strip(pts, cfg, stop_x).any():
        gaps = find_gap(pts, cfg)
        options = [(g, d) for d, (g, _) in gaps.items() if g is not None]
        if turning and gaps[turning][0] is not None:
            d = turning                                    # keep going the way we were turning
        elif options:
            d = min(options, key=lambda o: (o[0], o[1] != turning))[1]   # nearest gap
        else:
            reach = {d: r for d, (_, r) in gaps.items()}
            d = max(reach, key=reach.get)
            if reach[d] <= 0.0:
                return 0.0, 0.0, 0                         # cannot turn either way without touching: wait
        return 0.0, d * cfg['turn_rate'], d
    x0 = cfg['front_x'] + cfg['stop_distance']
    ahead = _strip(pts, cfg, x0 + cfg['steer_distance']) & (pts[:, 0] >= x0)
    if ahead.any():
        away = -1.0 if pts[ahead, 1].mean() > 0 else 1.0   # obstacle on the left half -> curve right
        return cfg['forward_speed'] * cfg['steer_speed_factor'], away * cfg['steer_rate'], 0
    return cfg['forward_speed'], 0.0, 0
