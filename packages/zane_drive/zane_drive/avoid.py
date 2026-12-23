"""Pure decision for the simple forward-and-avoid mode (numpy, no ROS; unit-tested).

pts: (N, 2) array of lidar returns in the rover frame (x forward, y left, metres), own body removed.
Zones in the strip ahead (body width + side_margin):
  stop zone  (bumper .. stop_distance)             -> turn on the spot toward the nearest gap
  steer zone (stop_distance .. +steer_distance)     -> keep driving slower, curving away
  beyond                                           -> straight
Gap prediction: for each turn direction the rover's real outline is rotated in step_deg steps; a turn angle
counts only if the body sweeps there without touching any point, and the chosen angle is the smallest one
after which the strip ahead is clear (the body fits through). Never reverses.
Steer zone (2026-12-19): the curve is simulated for arc_horizon_s with the real outline first (arc_hits); if the body
would touch something it curves less, goes straight, or falls back to the stop-zone turn.
"""
import numpy as np


def _rotate(pts, phi, cx=0.0):
    """Points seen from the rover after it has turned by phi (rad, + = left) round the point (cx, 0) of its own frame."""
    c, s = np.cos(phi), np.sin(phi)
    x, y = pts[:, 0] - cx, pts[:, 1]
    return np.column_stack((c * x + s * y + cx, -s * x + c * y))


def _body_hit(pts, cfg):
    m = cfg.get('pivot_margin', cfg['body_margin'])   # turn-on-the-spot sweep margin (3 cm since 2026-12-19)
    return np.any((pts[:, 0] > cfg['back_x'] - m) & (pts[:, 0] < cfg['front_x'] + m)
                  & (np.abs(pts[:, 1]) < cfg['half_width'] + m))


def outline(pts, grow=0.0, cell=0.05):
    """The edge of everything within `grow` m of these points, on a grid of `cell`: all that matters to something that comes from outside, with
    a fraction of the points."""
    ij, k = np.round(pts / cell).astype(int), int(round(grow / cell))
    lo = ij.min(0) - k - 1
    full = np.zeros(ij.max(0) - lo + k + 2, bool)
    for a, b in np.argwhere(np.hypot(*np.mgrid[-k:k + 1, -k:k + 1]) < k + 0.3) - k:
        full[ij[:, 0] - lo[0] + a, ij[:, 1] - lo[1] + b] = True
    edge = full.copy()
    edge[1:-1, 1:-1] &= ~(full[2:, 1:-1] & full[:-2, 1:-1] & full[1:-1, 2:] & full[1:-1, :-2])
    return (np.argwhere(edge) + lo) * cell


def _strip(pts, cfg, x1):
    half = cfg['half_width'] + cfg['side_margin']
    return (pts[:, 0] > cfg['front_x'] - 0.02) & (pts[:, 0] < x1) & (np.abs(pts[:, 1]) < half)


def find_gap(pts, cfg, full=False):
    """Per direction (+1 left, -1 right): (smallest clear angle or None, furthest reachable angle) in rad. The sweep ends at the gap
    unless `full`: only then is the second one really how far the body can turn."""
    clear_x = cfg['front_x'] + cfg['stop_distance'] + cfg['clear_margin']
    step = np.radians(cfg['step_deg'])
    out = {}
    for d in (1, -1):
        gap, reach = None, 0.0
        for k in range(1, int(cfg['max_turn_deg'] / cfg['step_deg']) + 1):
            rp = _rotate(pts, d * k * step, cfg.get('pivot_x', 0.0))
            if _body_hit(rp, cfg):
                break                      # the body would touch something turning this far
            reach = k * step
            if gap is None and not _strip(rp, cfg, clear_x).any():
                gap = k * step
                if not full:
                    break
        out[d] = (gap, reach)
    return out


def arc_hits(pts, cfg, v, w, horizon_s=1.0, dt=0.1):
    """True if driving at real speed v (m/s) and yaw rate w (rad/s, + left) for horizon_s would bring the outline
    (+ body_margin) onto any point. Points stay put; the rover moves along the arc (2026-12-19, item E: on a 1.2 m
    curve the outer rear corner swings ~9 cm wider than the side, which the strip check does not see). It is the turning centre
    (pivot_x) that runs along the arc."""
    if len(pts) == 0:
        return False
    cx = cfg.get('pivot_x', 0.0)
    pts = pts - (cx, 0.0)
    t = np.arange(dt, horizon_s + 1e-9, dt)[:, None]               # (K, 1)
    if abs(w) < 1e-6:
        x, y, th = v * t, np.zeros_like(t), np.zeros_like(t)
    else:
        x, y, th = v / w * np.sin(w * t), v / w * (1 - np.cos(w * t)), w * t
    near = pts[np.hypot(pts[:, 0], pts[:, 1]) < abs(v) * horizon_s + 1.0]   # only points the body could reach
    if len(near) == 0:
        return False
    dx, dy = near[None, :, 0] - x, near[None, :, 1] - y               # (K, N)
    c, s = np.cos(th), np.sin(th)
    px, py = c * dx + s * dy, -s * dx + c * dy                        # points in the predicted body frame
    m = cfg['body_margin']
    return bool(np.any((px > cfg['back_x'] - cx - m) & (px < cfg['front_x'] - cx + m) & (np.abs(py) < cfg['half_width'] + m)))


def plan_reverse(pts, cfg):
    """Wedged: pick a short reverse arc (straight, curving left, curving right) that the body can make without
    touching anything and that opens the best way out: from where it would end up, the nearest turn gap, else the
    widest turn window. Returns the yaw rate (rad/s, + left) or None if no reverse is safe (operator 2026-12-19:
    plan the reverse instead of backing off blind)."""
    v = -cfg['reverse_speed'] * cfg.get('real_speed_scale', 1.0)
    t_rev = cfg.get('reverse_s', 0.4)
    rate = cfg.get('reverse_turn_rate', 0.5)
    safe = dict(cfg, body_margin=cfg.get('pivot_margin', cfg['body_margin']))   # same clearance as a turn
    best = None
    for w in (0.0, rate, -rate):
        if arc_hits(pts, safe, v, w, t_rev + 0.2, 0.05):             # a little past the planned time as margin
            continue
        if abs(w) < 1e-6:
            x, y, th = v * t_rev, 0.0, 0.0
        else:
            x, y, th = v / w * np.sin(w * t_rev), v / w * (1 - np.cos(w * t_rev)), w * t_rev
        c, s = np.cos(th), np.sin(th)
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        after = np.column_stack((c * dx + s * dy, -s * dx + c * dy))   # the scan as seen from the new pose
        gaps = find_gap(after, cfg)
        found = [g for g, _ in gaps.values() if g is not None]
        window = sum(r for _, r in gaps.values())
        score = (0, min(found)) if found else (1, -window)              # a gap beats any window; smaller is better
        if best is None or score < best[0]:
            best = (score, w)
    return None if best is None else best[1]


def _turn_to_gap(pts, cfg, turning):
    """Stop-zone behaviour: turn on the spot toward the nearest gap the body fits through (unchanged logic)."""
    gaps = find_gap(pts, cfg)
    options = [(g, d) for d, (g, _) in gaps.items() if g is not None]
    reach = {d: r for d, (_, r) in gaps.items()}
    if cfg.get('reverse_enabled', False) and not options \
            and sum(reach.values()) < np.radians(cfg.get('wedge_deg', 50.0)):
        # wedged (operator 2026-12-19): no gap either way and the whole left+right swing window is under wedge_deg
        # (run 00:01: it ping-ponged inside a 30-40 deg window) -> a planned reverse arc, then plan again
        w = plan_reverse(pts, cfg)
        if w is not None:
            return -cfg['reverse_speed'], w, 0
    if turning and gaps[turning][1] > 0.0:
        # keep turning the way we were as long as the body can sweep that way, even if the other side has a nearer
        # gap: going back is what made it ping-pong between two gaps ~25 deg apart (runs 00:00 / 00:01, 16 flips)
        d = turning
    elif options:
        d = min(options, key=lambda o: (o[0], o[1] != turning))[1]   # nearest gap
    else:
        # no gap either way: keep turning the way we were (looking round on the spot) instead of swinging back and
        # forth, which added up to U-turns in run 23:50; otherwise the side that can turn furthest
        d = turning if turning and reach[turning] > 0.0 else max(reach, key=reach.get)
        if reach[d] <= 0.0:
            return 0.0, 0.0, 0                         # cannot turn either way without touching: wait
    return 0.0, d * cfg['turn_rate'], d


def turn_angle(pts, cfg, d):
    """How far to turn on the spot in direction d (+1 left / -1 right): the smallest angle after which the strip
    ahead is clear, else the furthest the body can sweep. Signed, rad (+ left). For turn-by-angle on the STM32."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    gap, reach = find_gap(pts, cfg)[d]
    if gap is None:
        return d * reach
    # aim into the middle of the clear range, not its edge (run 23:50: edge + coast let the other side back in)
    clear_x = cfg['front_x'] + cfg['stop_distance'] + cfg['clear_margin']
    step, end = np.radians(cfg['step_deg']), gap
    k = int(round(gap / step)) + 1
    while k * step <= np.radians(cfg['max_turn_deg']):
        rp = _rotate(pts, d * k * step, cfg.get('pivot_x', 0.0))
        if _body_hit(rp, cfg) or _strip(rp, cfg, clear_x).any():
            break
        end = k * step
        k += 1
    return d * min((gap + end) / 2, gap + np.radians(cfg.get('gap_aim_max_deg', 20.0)))


def decide(pts, cfg, turning):
    """Return (v, w, turning) for one scan. `turning` is +1 (left), -1 (right) or 0."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    stop_x = cfg['front_x'] + cfg['stop_distance'] + (cfg['clear_margin'] if turning else 0.0)
    if _strip(pts, cfg, stop_x).any():
        return _turn_to_gap(pts, cfg, turning)
    x0 = cfg['front_x'] + cfg['stop_distance']
    ahead = _strip(pts, cfg, x0 + cfg['steer_distance']) & (pts[:, 0] >= x0)
    if ahead.any():
        away = -1.0 if pts[ahead, 1].mean() > 0 else 1.0   # obstacle on the left half -> curve right
        v = cfg['forward_speed'] * cfg['steer_speed_factor']
        v_real = v * cfg.get('real_speed_scale', 1.0)
        # arc check: curve away only if the body clears; else curve less, else go straight, else turn on the spot
        if not cfg.get('arc_check', True):
            return v, away * cfg['steer_rate'], 0          # curve check off (operator 2026-12-19)
        for w in (away * cfg['steer_rate'], away * cfg['steer_rate'] / 2, 0.0):
            if not arc_hits(pts, cfg, v_real, w, cfg.get('arc_horizon_s', 1.0), cfg.get('arc_dt', 0.1)):
                return v, w, 0
        return _turn_to_gap(pts, cfg, turning)
    return cfg['forward_speed'], 0.0, 0
