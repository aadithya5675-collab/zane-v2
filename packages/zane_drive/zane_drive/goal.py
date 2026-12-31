"""Goal / route mode for the simple run (operator 2026-12-20): drive leg by leg from waypoint a to waypoint b,
avoiding obstacles with the normal logic (avoid.decide, turns, escape: all unchanged). Pure numpy, unit-tested.
goal:=X is the one-leg route start -> X m ahead; route:= lists waypoints in the start frame (forward_avoid). Poses are (x, y, yaw) from yalio (/odom_yalio); its heading follows the STM32 gyro within ~1 % (bags
2026-12-19).
forward_avoid checks at_goal() on every scan before any avoidance (run 2026-12-20 01:56: it passed 4 cm from the goal
while the avoider curved away from a wall 1.25 m beyond it, and the arrival check then only ran on straight scans, so
it drove on and looped between 'face the start heading' and 'blocked: turn away'). goal_step() steers toward the goal
and is consulted only while decide() says the way ahead is clear."""
import math

import cv2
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
    it can go past beside b without crossing that line, turn round and pass it again, for minutes (bench/arena_sim.py). route_plan: crossing the
    line counts within goal_pass_m only, its way round something leads over the line far beside b."""
    dx, dy = b[0] - pose[0], b[1] - pose[1]
    h, d = leg_heading(a, b), math.hypot(dx, dy)
    if d <= cfg.get('goal_pass_m', 0.0) and dx * math.cos(pose[2]) + dy * math.sin(pose[2]) <= 0.0:
        return True
    return d <= cfg['goal_tol'] or dx * math.cos(h) + dy * math.sin(h) <= 0.0 and (not cfg.get('route_plan') or d <= cfg['goal_pass_m'])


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


def room_behind(pts, cfg, back):
    """Are `back` m behind the bucket free? pts: rover frame."""
    x, y = np.asarray(pts, float).reshape(-1, 2).T
    return not ((x < cfg['back_x'] + 0.02) & (x > cfg['back_x'] - back) & (np.abs(y) < cfg['half_width'] + cfg['body_margin'])).any()


def bucket_turn(pts, cfg, ang, back, ahead, most=60.0):
    """The turn on the spot nearest to ang (rad, + left), either way round and up to `most` deg off, that touches nothing and leaves `back` m free behind
    the bucket and `ahead` m before the bumper: the bucket routine drives there without looking. None: there is no such turn."""
    pts, step = np.asarray(pts, float).reshape(-1, 2), math.radians(cfg['step_deg'])
    for k in range(int(most / cfg['step_deg']) + 1):
        for off in ((0.0,) if k == 0 else (k * step, -k * step)):
            for a in (ang + off, ang + off - math.copysign(2 * math.pi, ang)):
                if abs(a) < math.pi + 1e-6 and heading_clear(pts, cfg, a, ahead) and room_behind(_rotate(pts, a, cfg.get('pivot_x', 0.0)), cfg, back):
                    return a
    return None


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


def plan_grid(pts, pose, g, cfg, last=None, back=(), ring=None, lane=(), cell=0.1, reach=1.5, far=5.0):
    """How to begin the quickest free way to g, or to as near g as is worth the detour when something stands on it, over a grid of everything known.
    Without it the rover looked 1.2 m ahead and turned back to the rock it had just avoided (bench/arena_sim.py: 1190 deg of turns on a route that
    needs 360). pts: rover frame, pose and g: odometry frame (a grid that turned with the rover would give another answer after every
    turn), last: the heading of the plan before this one, kept unless another saves 0.3 m: two ways just as good must not alternate.
    back: how far it may back out first, m, where the ground behind it is free; each metre counts double.
    ring: the points round the camera's things to keep clear of where there is room, but no wall: between two of them it may be the only way.
    lane: how it went in the first round (rover frame, a point every 0.3 m), known to be free: a metre there costs 0.6, so it keeps to it.
    -> (the turn that begins it or None, whether staying here is as good as any way, how far to back out before that turn)."""
    x, y, th = pose
    c, s, cx, hard, m = math.cos(th), math.sin(th), cfg.get('pivot_x', 0.0), cfg['half_width'] + cfg['side_margin'], cfg.get('pivot_margin', cfg['body_margin'])
    p, g = np.asarray(pts, float).reshape(-1, 2), np.asarray(g, float) - (x, y)
    g = (x, y) + g * min(1.0, 12.0 / max(math.hypot(*g), 1e-6))                                            # further than that: towards it, or the grid takes too long
    lo = np.floor((np.minimum((x, y), g) - 2.5) / cell).astype(int)
    n = np.ceil((np.maximum((x, y), g) + 2.5) / cell).astype(int) - lo
    tight = cfg['half_width'] + (cfg.get('route_narrow_m', 0.0) or cfg['side_margin'])

    def room(p):                                                   # from each cell to the nearest thing, on half the cell, or no gap of 65 cm is one
        occ, ij = np.ones(2 * n, np.uint8), np.floor((p @ np.array([[c, s], [-s, c]]) + (x, y)) / cell * 2).astype(int) - 2 * lo
        ij = ij[((ij >= 0) & (ij < 2 * n)).all(1)]
        occ[ij[:, 0], ij[:, 1]] = 0
        far_off = cv2.distanceTransform(occ, cv2.DIST_L2, 5) * cell / 2 if len(ij) else np.full(2 * n, 9.0, np.float32)
        return far_off.reshape(n[0], 2, n[1], 2).max((1, 3))

    fits = room(p)
    wide = room(np.vstack((p, ring))) if ring is not None and len(ring) else fits
    # metres of driving a cell costs: twice as much close to something, up to five times where it only just fits through. Five times for every gap under
    # 83 cm sent it round two things it had 12 cm of room between on each side (operator 2026-12-28)
    close = np.where(wide >= hard + cell / 4, np.clip((hard + 0.2 - wide) / 0.2, 0.0, 1.0), 1.0 + 3.0 * np.clip((hard - wide) / max(hard - tight, 1e-6), 0.0, 1.0))
    if len(lane):
        close = (1.0 + close) * np.where(room(lane) < 0.25, 0.6, 1.0) - 1.0
    step = np.where(fits >= tight, 1.0 + close, np.inf).astype(np.float32) * cell
    off = np.hypot((np.arange(n[0]) + lo[0] + 0.5)[:, None] * cell - g[0], (np.arange(n[1]) + lo[1] + 0.5) * cell - g[1])
    big = np.full(n + 2, 1e6, np.float32)
    v = big[1:-1, 1:-1]
    v[:] = np.where(np.isfinite(step) & (off < reach), far * off, 1e6)                                       # to end there
    step[~np.isfinite(step)] = 1e6
    for it in range(600):                                          # the cost to g spreads like a wave (eikonal equation): true distances, a way
        p0, p1 = np.minimum(big[:-2, 1:-1], big[2:, 1:-1]), np.minimum(big[1:-1, :-2], big[1:-1, 2:])         # over the grid's eight directions was
        less = np.minimum(p0, p1)                                                                             # always shorter "a bit further on"
        new = np.where(np.abs(p0 - p1) >= step, less + step, 0.5 * (p0 + p1 + np.sqrt(np.maximum(2 * step * step - (p0 - p1) ** 2, 0.0))))
        if it % 8 == 7 and not (new < v - 1e-4).any():
            break
        np.minimum(v, new, out=v)
    # which way it goes on from each cell: twelve cells down the hill, fewer show only the eight directions of the grid
    own = np.arange(v.size).reshape(v.shape)
    down, steep = own.copy(), np.full(v.shape, 1e-6)
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
        fall = (v - big[1 + dx:n[0] + 1 + dx, 1 + dy:n[1] + 1 + dy]) / math.hypot(dx, dy)
        less = fall > steep
        steep, down = np.where(less, fall, steep), np.where(less, own + dx * n[1] + dy, down)
    down = down.ravel()
    four = down[down]
    four = four[four]
    then = four[four[four]]
    here = math.hypot(g[0] - x - cx * c, g[1] - y - cx * s)
    behind = -p[(np.abs(p[:, 1]) < tight) & (p[:, 0] < cfg['back_x'] + 0.02), 0].max(initial=-np.inf) + cfg['back_x'] - m       # free ground behind it
    a, cost, b = min((_first_move(p + (r, 0.0), (x - r * c, y - r * s, th), cfg, last, cell, tight, m, lo, v, step, then, 0.45 * (r > 0.0)) + (r,)
                      for r in (0.0, *(r for r in back if r <= behind))), key=lambda f: f[1] + 2.0 * f[2] + 0.5 * (f[2] > 0.0))
    cost += 2.0 * b + 0.5 * (b > 0.0)
    return a, here < reach and not cost < far * here, b


def _first_move(p, pose, cfg, last, cell, tight, m, lo, v, step, then, least):
    """plan_grid: the best "turn by a, drive d" from pose and what the whole way costs with it. v: the cost from each cell to g, then: the cell it
    goes on to from there. least: smaller turns do not count (backing out and driving on the same way leads to the same place)."""
    (x, y, th), n, cx = pose, v.shape, cfg.get('pivot_x', 0.0)
    c, s, k = math.cos(th), math.sin(th), int(180 / cfg['step_deg'])
    a, q = np.radians(cfg['step_deg']) * np.arange(-k, k + 1), p - (cx, 0.0)
    u, w = np.outer(np.cos(a), q[:, 0]) + np.outer(np.sin(a), q[:, 1]), np.outer(np.cos(a), q[:, 1]) - np.outer(np.sin(a), q[:, 0])
    front = cfg['front_x'] - cx
    hit = ((u > cfg['back_x'] - cx - m) & (u < front + m) & (np.abs(w) < cfg['half_width'] + m)).any(1)
    hit[k] = False                                                 # how it stands now
    i0, i1 = max(np.flatnonzero(hit[:k]), default=-1) + 1, min(np.flatnonzero(hit[k:]) + k, default=2 * k + 1)          # how far it can swing round
    a, free = a[i0:i1], np.where((np.abs(w) < tight) & (u > front - 0.02), u, np.inf).min(1, initial=np.inf)[i0:i1] - front - cfg['stop_distance']
    d = np.arange(1, 41) * cell
    vx, vy = x + cx * c + np.outer(np.cos(a + th), d), y + cx * s + np.outer(np.sin(a + th), d)              # where it would turn next
    i, j = np.floor(vx / cell).astype(int) - lo[0], np.floor(vy / cell).astype(int) - lo[1]
    ok = (i >= 0) & (i < n[0]) & (j >= 0) & (j < n[1]) & (d <= free[:, None])
    i, j = np.clip(i, 0, n[0] - 1), np.clip(j, 0, n[1] - 1)
    drive = np.cumsum(np.minimum(step[i, j], 5 * cell), 1)                                                   # closer than that only where it stands now
    gi, gj = np.divmod(then[i * n[1] + j], n[1])
    stop = lambda t: 0.8 * np.abs(t) + 0.5 * (np.abs(t) > math.radians(cfg['goal_turn_deg']))              # what a turn costs, in metres of driving
    bend = np.where((gi != i) | (gj != j), (np.arctan2(gj - j, gi - i) - a[:, None] - th + math.pi) % (2 * math.pi) - math.pi, 0.0)
    cost = np.where(ok & (v[i, j] < 1e5) & (np.abs(a) >= least)[:, None], stop(a)[:, None] + drive + v[i, j] + stop(bend), np.inf)
    if last is not None:
        cost[np.abs((a + th - last + math.pi) % (2 * math.pi) - math.pi) < math.radians(cfg['step_deg']) * 1.5] -= 0.3
    b = np.unravel_index(np.argmin(cost), cost.shape)
    return (float(a[b[0]]) if np.isfinite(cost[b]) else None), float(cost[b])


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
    if way is not None:                              # plan_grid: where to begin, instead of straight at it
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
