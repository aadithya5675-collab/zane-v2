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
    """Within goal_tol of waypoint b, or past the line through b square to the leg a -> b."""
    dx, dy = b[0] - pose[0], b[1] - pose[1]
    h = leg_heading(a, b)
    return math.hypot(dx, dy) <= cfg['goal_tol'] or dx * math.cos(h) + dy * math.sin(h) <= 0.0


def heading_clear(pts, cfg, ang, length):
    """True if the rover can turn on the spot by ang (rad, + left) without touching anything and the strip ahead is
    then free for `length` m past the bumper."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    step = math.radians(cfg['step_deg'])
    for k in range(1, int(abs(ang) / step) + 1):
        if _body_hit(_rotate(pts, math.copysign(k * step, ang)), cfg):
            return False
    rp = _rotate(pts, ang)
    return not _body_hit(rp, cfg) and not _strip(rp, cfg, cfg['front_x'] + length).any()


def goal_step(pose, b, pts, cfg, v_real=0.0):
    """One decision while the way ahead is clear and the rover is not at the goal (check at_goal first). Returns:
      ('turn', ang)   the goal is more than goal_turn_deg off, it is further than goal_near_m and that way is clear:
                      turn on the spot by ang
      ('steer', w)    keep driving with yaw rate w (0 = straight: the goal way is still blocked, keep passing)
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
    if abs(e) > math.radians(cfg['goal_turn_deg']) and dist > cfg['goal_near_m']:
        look = min(dist, cfg['stop_distance'] + cfg['steer_distance'])
        return ('turn', e) if heading_clear(pts, cfg, e, look) else ('steer', 0.0)
    w = float(np.clip(cfg['goal_gain'] * e, -cfg['goal_max_w'], cfg['goal_max_w']))
    if w != 0.0 and len(pts) and arc_hits(np.asarray(pts, float).reshape(-1, 2),
                                          dict(cfg, body_margin=cfg.get('pivot_margin', cfg['body_margin'])),
                                          v_real, math.copysign(max(abs(w), cfg.get('steer_rate', 0.3)), w),
                                          cfg.get('arc_horizon_s', 1.5), cfg.get('arc_dt', 0.05)):
        return 'steer', 0.0
    return 'steer', w
