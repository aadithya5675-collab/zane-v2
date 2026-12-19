"""Goal mode for the simple run (operator 2026-12-20): drive to the point goal_m ahead of the start pose, along the
start heading, avoiding obstacles with the normal logic (avoid.decide, turns, escape: all unchanged). Pure numpy,
unit-tested. forward_avoid consults it only when decide() says the way ahead is clear.
Poses are (x, y, yaw) from yalio (/odom_yalio); its heading follows the STM32 gyro within ~1 % (bags 2026-12-19)."""
import math

import numpy as np

from zane_drive.avoid import _body_hit, _rotate, _strip


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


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
    """One decision while the way ahead is clear. Returns one of:
      ('done', 0)      at the goal (within goal_tol, or past the goal line) and facing the start heading: stop
      ('align', ang)   at the goal: turn on the spot by ang to face the start heading again
      ('turn', ang)    the goal is more than goal_turn_deg off and that way is clear: turn on the spot by ang
      ('steer', w)     keep driving with yaw rate w (0 = straight: the goal way is still blocked, keep passing)"""
    x, y, th = pose
    sx, sy, sth = start
    gx, gy = sx + cfg['goal_m'] * math.cos(sth), sy + cfg['goal_m'] * math.sin(sth)
    dx, dy = gx - x, gy - y
    along = dx * math.cos(sth) + dy * math.sin(sth)      # still to go along the start heading
    if math.hypot(dx, dy) <= cfg['goal_tol'] or along <= 0.0:
        e = wrap(sth - th)
        if abs(e) > math.radians(cfg['goal_align_deg']) and heading_clear(pts, cfg, e, 0.0):
            return 'align', e
        return 'done', 0.0
    e = wrap(math.atan2(dy, dx) - th)
    if abs(e) > math.radians(cfg['goal_turn_deg']):
        look = min(math.hypot(dx, dy), cfg['stop_distance'] + cfg['steer_distance'])
        return ('turn', e) if heading_clear(pts, cfg, e, look) else ('steer', 0.0)
    return 'steer', float(np.clip(cfg['goal_gain'] * e, -cfg['goal_max_w'], cfg['goal_max_w']))
