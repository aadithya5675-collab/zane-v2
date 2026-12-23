"""Goal / route mode for the simple run (operator 2026-12-20): drive leg by leg from waypoint a to waypoint b,
avoiding obstacles with the normal logic (avoid.decide, turns, escape: all unchanged). Pure numpy, unit-tested.
goal:=X is the one-leg route start -> X m ahead; route:= lists waypoints in the start frame (forward_avoid). Poses are (x, y, yaw) from yalio (/odom_yalio); its heading follows the STM32 gyro within ~1 % (bags
2026-12-19).
forward_avoid checks at_goal() on every scan before any avoidance (run 2026-12-20 01:56: it passed 4 cm from the goal
while the avoider curved away from a wall 1.25 m beyond it, and the arrival check then only ran on straight scans, so
it drove on and looped between 'face the start heading' and 'blocked: turn away'). goal_step() steers toward the goal
and is consulted only while decide() says the way ahead is clear."""
import math

import numpy as np

from zane_drive.avoid import _body_hit, _rotate, _strip, arc_hits


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def to_odom(start, p):
    """Waypoint p = (x ahead, y left) of the start pose -> odometry frame."""
    sx, sy, sth = start
    return sx + p[0] * math.cos(sth) - p[1] * math.sin(sth), sy + p[0] * math.sin(sth) + p[1] * math.cos(sth)


def leg_heading(a, b):
    return math.atan2(b[1] - a[1], b[0] - a[0])


def goal_distance(pose, b):
    return math.hypot(b[0] - pose[0], b[1] - pose[1])


def at_goal(pose, a, b, cfg):
    """Within goal_tol of waypoint b, past the line through b square to the leg a -> b, or just passing b within goal_pass_m: after a detour
    it can go past beside b without crossing that line, turn round and pass it again, for minutes (bench/arena_sim.py)."""
    dx, dy = b[0] - pose[0], b[1] - pose[1]
    h, d = leg_heading(a, b), math.hypot(dx, dy)
    if d <= cfg.get('goal_pass_m', 0.0) and dx * math.cos(pose[2]) + dy * math.sin(pose[2]) <= 0.0:
        return True
    return d <= cfg['goal_tol'] or dx * math.cos(h) + dy * math.sin(h) <= 0.0


def heading_clear(pts, cfg, ang, length):
    """True if the rover can turn on the spot by ang (rad, + left) without touching anything and the strip ahead is
    then free for `length` m past the bumper."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    step = math.radians(cfg['step_deg'])
    for k in range(1, int(abs(ang) / step) + 1):
        if _body_hit(_rotate(pts, math.copysign(k * step, ang), cfg.get('pivot_x', 0.0)), cfg):
            return False
    rp = _rotate(pts, ang, cfg.get('pivot_x', 0.0))
    return not _body_hit(rp, cfg) and not _strip(rp, cfg, cfg['front_x'] + length).any()


def clear_with_margin(pts, cfg, ang, look):
    """heading_clear, and also clear goal_margin_deg further in the turn's direction (2026-12-22 ping-pong fix F2: the
    STM32 overshoots turns by +3.4 +- 3.1 deg, which swung an obstacle at the strip edge back into the stop zone)."""
    m = math.radians(cfg.get('goal_margin_deg', 0.0))
    return heading_clear(pts, cfg, ang, look) and (m == 0.0 or heading_clear(pts, cfg, ang + math.copysign(m, ang), look))


def best_heading(pts, cfg, e, look):
    """The turn (rad, + left) closest to the goal bearing e whose pivot is clear and after which the strip ahead is
    free for `look` m; searched outward from e in step_deg steps, at most goal_detour_deg either side of e. None if
    nothing is clear (run 03:44: the leg was blocked by a line of obstacles and only the exact goal bearing was tried,
    so it kept driving 'past' them, away from the goal)."""
    step = math.radians(cfg['step_deg'])
    for k in range(int(cfg['goal_detour_deg'] / cfg['step_deg']) + 1):
        for ang in ((e,) if k == 0 else (e - k * step, e + k * step)):
            ang = wrap(ang)
            if clear_with_margin(pts, cfg, ang, look):
                return ang
    return None


def plan_way(pts, g, cfg, spare=0.06):
    """The turn (rad, + left) that begins the quickest free way to g (rover frame, m) round everything in pts: straight there, or straight on
    to some point and from there straight to g. None if there is no such way. Without it the rover looked 1.2 m ahead, so it turned back
    to the rock it had just avoided (bench/arena_sim.py: 1190 deg of turns on a route that needs 360)."""
    cx, n = cfg.get('pivot_x', 0.0), int(180 / cfg['step_deg'])
    half, front, m = cfg['half_width'] + cfg['side_margin'] + spare, cfg['front_x'] - cx, cfg.get('pivot_margin', cfg['body_margin'])
    p = np.unique(np.round((np.asarray(pts, float).reshape(-1, 2) - (cx, 0.0)) / 0.05), axis=0) * 0.05          # seen from the turning centre
    g = np.asarray(g, float) - (cx, 0.0)
    a = np.radians(cfg['step_deg']) * np.arange(-n, n + 1)
    x, y = np.outer(np.cos(a), p[:, 0]) + np.outer(np.sin(a), p[:, 1]), np.outer(np.cos(a), p[:, 1]) - np.outer(np.sin(a), p[:, 0])
    hit = ((x > cfg['back_x'] - cx - m) & (x < front + m) & (np.abs(y) < cfg['half_width'] + m)).any(1)
    hit[n] = False                                                 # how it stands now
    lo, hi = max(np.flatnonzero(hit[:n]), default=-1) + 1, min(np.flatnonzero(hit[n:]) + n, default=2 * n + 1)          # how far it can swing round
    a, free = a[lo:hi], np.where((np.abs(y) < half) & (x > front - 0.02), x, np.inf).min(1, initial=np.inf)[lo:hi] - front
    stop = lambda t: 0.8 * np.abs(t) + 0.5 * (np.abs(t) > math.radians(cfg['goal_turn_deg']))          # what a turn costs, in metres of driving

    # it stops this far before something behind g (forward_avoid), and nearer than goal_pass_m that counts
    behind = cfg['front_x'] + cfg['stop_distance'] - cfg.get('goal_pass_m', 0.0)

    def blocked(v):                                                # is the straight way from there to g closed?
        u, q = g - v, p - v[:, None, :]
        far = np.maximum(np.hypot(u[:, 0], u[:, 1]), 1e-6)[:, None]
        t, side = (q * u[:, None, :]).sum(-1) / far, np.abs(q[..., 0] * u[:, None, 1] - q[..., 1] * u[:, None, 0]) / far
        return ((side < half) & (t > 0.0) & (t < far + behind)).any(1)

    e = math.atan2(g[1], g[0])
    if a[0] <= e <= a[-1] and not blocked(np.zeros((1, 2)))[0]:
        return e
    d = np.array([0.3, 0.6, 0.9, 1.2, 1.6, 2.0, 2.5, 3.0, 4.0])
    i, j = np.nonzero(d + cfg['stop_distance'] <= free[:, None])
    a, d = a[i], d[j]
    v = np.column_stack((d * np.cos(a), d * np.sin(a)))            # where it would turn towards g
    u = g - v
    cost = d + np.hypot(u[:, 0], u[:, 1]) + stop(a) + stop((np.arctan2(u[:, 1], u[:, 0]) - a + math.pi) % (2 * math.pi) - math.pi)
    for k in np.array_split(np.argsort(cost), max(len(cost) // 40, 1)):          # the cheapest first: mostly one of the first few is free
        k = k[((p[:, 0] - v[k, 0, None]) ** 2 + (p[:, 1] - v[k, 1, None]) ** 2 >= 0.25).all(1)]          # room to turn there; the cheap question first
        ok = ~blocked(v[k])
        if ok.any():
            return float(a[k[np.argmax(ok)]])
    return None


def goal_step(pose, b, pts, cfg, v_real=0.0, correcting=False, way=None):
    """One decision while the way ahead is clear and the rover is not at the goal (check at_goal first). Returns:
      ('turn', ang)   the goal is more than goal_turn_deg off and further than goal_near_m: turn on the spot toward it if
                      that way is clear, else to the clear heading nearest it (best_heading) if that is a real turn
                      that brings it closer to the goal bearing
      ('steer', w)    keep driving with yaw rate w: 0 = straight (the STM32 holds the heading), else a heading
                      correction at +-goal_corr_w (2026-12-20, research item 3: the STM32 does not track small rates,
                      so no gentle steering): on above goal_corr_on_deg, off below goal_corr_off_deg (`correcting` =
                      the last call returned a correction); never within goal_near_m of the goal
    Within goal_near_m it only steers: there a small sideways offset is a large bearing (run 01:56: 0.2 m off at
    0.45 m made a needless +15 deg turn).
    A steer curve is used only if the outline (+ pivot_margin) clears everything over arc_horizon_s at v_real (m/s),
    checked at steer_rate (the STM32 does not track small rates: asked 0.15, it turned 0.29 rad/s in run 03:02 and
    -0.04 in run 02:12); else straight (run 03:02: the curve toward home swung the front corner into an object 13 cm
    beside the strip)."""
    x, y, th = pose
    gx, gy = b
    dist = math.hypot(gx - x, gy - y)
    e = wrap(math.atan2(gy - y, gx - x) - th)
    if way is not None:                              # plan_way: where to begin, instead of straight at it
        misses = dist * (1.0 if abs(e) > math.pi / 2 else abs(math.sin(e))) > 0.8 * cfg.get('goal_pass_m', 0.0)
        if abs(way) > math.radians(cfg['goal_turn_deg']) and (dist > cfg['goal_near_m'] or misses):
            return 'turn', way
        e = way
    elif abs(e) > math.radians(cfg['goal_turn_deg']) and dist > cfg['goal_near_m']:
        look = min(dist, cfg['stop_distance'] + cfg['steer_distance'])
        if clear_with_margin(pts, cfg, e, look):
            return 'turn', e
        ang = best_heading(pts, cfg, e, cfg['stop_distance'] + cfg['steer_distance'])
        gain = math.radians(cfg['goal_turn_deg']) if cfg.get('route_plan') else 0.0       # else +90, -87, +84, ... between two just as near it
        if ang is not None and abs(ang) > math.radians(cfg['goal_turn_deg']) and abs(wrap(e - ang)) < abs(e) - gain:
            return 'turn', ang                       # the clear heading nearest the goal: round the obstacle's end
        return 'steer', 0.0
    on = math.radians(cfg['goal_corr_off_deg'] if correcting else cfg['goal_corr_on_deg'])
    if dist <= cfg['goal_near_m'] or abs(e) <= on:
        return 'steer', 0.0
    w = math.copysign(cfg['goal_corr_w'], e)
    if len(pts) and arc_hits(np.asarray(pts, float).reshape(-1, 2),
                                          dict(cfg, body_margin=cfg.get('pivot_margin', cfg['body_margin'])),
                                          v_real, math.copysign(max(abs(w), cfg.get('steer_rate', 0.3)), w),
                                          cfg.get('arc_horizon_s', 1.5), cfg.get('arc_dt', 0.05)):
        return 'steer', 0.0
    return 'steer', w


def from_odom(start, p):
    """Odometry-frame point -> (x ahead, y left) of the start pose (inverse of to_odom)."""
    sx, sy, sth = start
    dx, dy = p[0] - sx, p[1] - sy
    return dx * math.cos(sth) + dy * math.sin(sth), -dx * math.sin(sth) + dy * math.cos(sth)


def add_crumb(crumbs, p, step=0.3):
    """Breadcrumbs of the driven path for route 'back' (operator 2026-12-20: return the way it came, which it already
    drove with avoidance). A point is added every `step` m; coming back within `step` of an older crumb (escape
    reverse, a loop) cuts the path back to that crumb, so only the clean way out is kept. Changes crumbs in place."""
    if crumbs and math.hypot(p[0] - crumbs[-1][0], p[1] - crumbs[-1][1]) < step:
        return
    for i in range(len(crumbs) - 2, -1, -1):          # not the last one: that is where it just was
        if math.hypot(p[0] - crumbs[i][0], p[1] - crumbs[i][1]) < step:
            del crumbs[i + 1:]
            return
    crumbs.append((float(p[0]), float(p[1])))


def simplify_path(pts, tol=0.10):
    """Douglas-Peucker: keep only the corners of a polyline (no point of the original further than tol from it)."""
    pts = [tuple(p) for p in pts]
    if len(pts) < 3:
        return pts
    a, b = np.array(pts[0]), np.array(pts[-1])
    ab = b - a
    n = np.hypot(*ab)
    mid = np.array(pts[1:-1])
    d = np.abs(ab[0] * (mid[:, 1] - a[1]) - ab[1] * (mid[:, 0] - a[0])) / n if n > 1e-9 else np.hypot(*(mid - a).T)
    k = int(np.argmax(d))
    if d[k] <= tol:
        return [pts[0], pts[-1]]
    return simplify_path(pts[:k + 2], tol)[:-1] + simplify_path(pts[k + 1:], tol)


def corner_kind(a, b, nxt, cfg):
    """How to take the waypoint b between legs a->b and b->nxt (research item 5): ('pass', d) for a corner of at most
    corner_pass_deg (no stop), ('blend', d) for up to corner_blend_deg (curve round it), else ('stop', d): stop and turn
    on the spot. d = signed corner angle (rad, + left)."""
    d = wrap(leg_heading(b, nxt) - leg_heading(a, b))
    if abs(d) <= math.radians(cfg['corner_pass_deg']):
        return 'pass', d
    if abs(d) <= math.radians(cfg['corner_blend_deg']):
        return 'blend', d
    return 'stop', d


def blend_start(d, cfg):
    """Distance before the waypoint to start a curve of radius blend_v / blend_w that turns by d."""
    return cfg['blend_v'] / cfg['blend_w'] * math.tan(abs(d) / 2)


def brake_speed(d_rem, v_now, cfg, v_floor):
    """Speed cap (m/s, real) to stop at a waypoint d_rem ahead (research item 5): v = sqrt(2 a (d - v tau)), at least
    v_floor (the slowest speed that still moves the rover)."""
    return max(v_floor, math.sqrt(2 * cfg['brake_decel'] * max(0.0, d_rem - v_now * cfg['brake_latency'])))
