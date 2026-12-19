"""Goal mode for the simple run (operator 2026-12-20): drive to the point goal_m ahead of the start pose, along the
start heading, avoiding obstacles with the normal logic (avoid.decide, turns, escape: all unchanged). Pure numpy,
unit-tested. Poses are (x, y, yaw) from yalio (/odom_yalio); its heading follows the STM32 gyro within ~1 % (bags
2026-12-19).
forward_avoid checks at_goal() on every scan before any avoidance (run 2026-12-20 01:56: it passed 4 cm from the goal
while the avoider curved away from a wall 1.25 m beyond it, and the arrival check then only ran on straight scans, so
it drove on and looped between 'face the start heading' and 'blocked: turn away'). goal_step() steers toward the goal
and is consulted only while decide() says the way ahead is clear."""
import math

import numpy as np

from zane_drive.avoid import _body_hit, _rotate, _strip


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _goal(start, cfg):
    sx, sy, sth = start
    return sx + cfg['goal_m'] * math.cos(sth), sy + cfg['goal_m'] * math.sin(sth)


def goal_distance(pose, start, cfg):
    gx, gy = _goal(start, cfg)
    return math.hypot(gx - pose[0], gy - pose[1])


def at_goal(pose, start, cfg):
    """Within goal_tol of the goal point, or past the goal line (the line through it, square to the start heading)."""
    gx, gy = _goal(start, cfg)
    dx, dy = gx - pose[0], gy - pose[1]
    return math.hypot(dx, dy) <= cfg['goal_tol'] or dx * math.cos(start[2]) + dy * math.sin(start[2]) <= 0.0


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


def goal_step(pose, start, pts, cfg):
    """One decision while the way ahead is clear and the rover is not at the goal (check at_goal first). Returns:
      ('turn', ang)   the goal is more than goal_turn_deg off, it is further than goal_near_m and that way is clear:
                      turn on the spot by ang
      ('steer', w)    keep driving with yaw rate w (0 = straight: the goal way is still blocked, keep passing)
    Within goal_near_m it only steers: there a small sideways offset is a large bearing (run 01:56: 0.2 m off at
    0.45 m made a needless +15 deg turn)."""
    x, y, th = pose
    gx, gy = _goal(start, cfg)
    dist = math.hypot(gx - x, gy - y)
    e = wrap(math.atan2(gy - y, gx - x) - th)
    if abs(e) > math.radians(cfg['goal_turn_deg']) and dist > cfg['goal_near_m']:
        look = min(dist, cfg['stop_distance'] + cfg['steer_distance'])
        return ('turn', e) if heading_clear(pts, cfg, e, look) else ('steer', 0.0)
    return 'steer', float(np.clip(cfg['goal_gain'] * e, -cfg['goal_max_w'], cfg['goal_max_w']))
