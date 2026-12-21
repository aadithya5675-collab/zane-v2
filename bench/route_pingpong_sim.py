"""2D kinematic test of goal-mode arbitration fixes (2026-12-22, docs/ANALYSIS_pingpong_2026-12-22.md).

Uses the real planner functions (zane_drive.avoid.decide / turn_angle / find_gap, zane_drive.goal.goal_step /
best_heading / heading_clear / at_goal) and the yaml config, one leg start -> goal (5.5, 0). Turns on the spot are
executed with the measured STM32 overshoot (+3.4 +- 3.1 deg, 133 turns). Not modelled: escape mode (a wedge counts
as 'stuck'), the collision monitor, sensor noise / low objects, yaw-rate tracking errors.
Fix switches: F1 commit after an avoid turn (no goal turns until driven commit_m), F2 margin on goal-turn headings
(also clear margin_deg further), F3 ask comp_deg less on goal turns, F4 oscillation guard.

  python bench/route_pingpong_sim.py [seeds=30]
"""
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'packages', 'zane_drive'))
from zane_drive.avoid import decide, find_gap, turn_angle          # noqa: E402
from zane_drive.goal import at_goal, best_heading, goal_step, heading_clear, wrap  # noqa: E402

CFG = yaml.safe_load(open(os.path.join(HERE, '..', 'packages', 'zane_drive', 'config', 'forward_avoid.yaml')))
CFG = CFG['forward_avoid']['ros__parameters']
OVER_MEAN, OVER_SD = 3.4, 3.1            # deg, measured
DT, V_FWD, V_CURVE, TURN_RATE = 0.075, 0.30, 0.20, math.radians(75)


def pts_line(x0, y0, x1, y1, step=0.03):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return np.column_stack((np.linspace(x0, x1, n), np.linspace(y0, y1, n)))


def pts_box(cx, cy, w, h):
    return np.vstack([pts_line(cx - w / 2, cy - h / 2, cx + w / 2, cy - h / 2), pts_line(cx - w / 2, cy + h / 2, cx + w / 2, cy + h / 2),
                      pts_line(cx - w / 2, cy - h / 2, cx - w / 2, cy + h / 2), pts_line(cx + w / 2, cy - h / 2, cx + w / 2, cy + h / 2)])


def scenarios():
    S = {}
    scene = os.environ.get('SCENE_2355')
    if scene and os.path.exists(scene):
        S['real 23:55 scene'] = np.load(scene)
    S['box on the line'] = pts_box(2.5, 0.05, 0.4, 0.4)
    S['wall across, off-centre'] = pts_line(2.3, -0.45, 2.3, 1.2)
    S['wide wall'] = pts_line(2.3, -1.6, 2.3, 1.6)
    S['U-trap'] = np.vstack([pts_line(3.0, -0.8, 3.0, 0.8), pts_line(2.2, -0.8, 3.0, -0.8), pts_line(2.2, 0.8, 3.0, 0.8)])
    S['narrow gap 0.62 m'] = np.vstack([pts_box(2.5, -0.56, 0.5, 0.5), pts_box(2.5, 0.56, 0.5, 0.5)])
    S['two boxes'] = np.vstack([pts_box(2.0, 0.3, 0.4, 0.4), pts_box(3.3, -0.3, 0.4, 0.4)])
    return S


def margin_heading(pts, cfg, e, look, margin):
    """best_heading, but a candidate also has to be clear `margin` rad further in its turn direction (F2)."""
    step = math.radians(cfg['step_deg'])
    for k in range(int(cfg['goal_detour_deg'] / cfg['step_deg']) + 1):
        for ang in ((e,) if k == 0 else (e - k * step, e + k * step)):
            ang = wrap(ang)
            if heading_clear(pts, cfg, ang, look) and heading_clear(pts, cfg, ang + math.copysign(margin, ang), look):
                return ang
    return None


def run(world, fix, seed, goal=(5.5, 0.0), t_max=150.0):
    rng = np.random.default_rng(seed)
    c = CFG
    x = y = th = 0.0
    t, travelled, turning, correcting = 0.0, 0.0, 0, False
    commit_until, away_since, last_turn_kind, dist_at_last_turn = -1.0, None, None, 0.0
    no_progress_turns, guard_until, wedged_since = 0, -1.0, None
    ev = []                                   # (t, kind, angle)
    a = (0.0, 0.0)

    def do_turn(ang, kind):
        nonlocal th, t, last_turn_kind, dist_at_last_turn, no_progress_turns
        asked = ang
        if kind == 'goal' and fix.get('comp_deg'):
            asked = ang - math.copysign(math.radians(fix['comp_deg']), ang) if abs(ang) > math.radians(8) else ang
        actual = asked + math.copysign(math.radians(rng.normal(OVER_MEAN, OVER_SD)), asked)
        th += actual
        t += abs(actual) / TURN_RATE + 0.3
        no_progress_turns = no_progress_turns + 1 if travelled - dist_at_last_turn < 0.4 else 1
        ev.append((t, kind, math.degrees(actual), travelled - dist_at_last_turn))
        last_turn_kind, dist_at_last_turn = kind, travelled

    while t < t_max:
        rel = world - [x, y]
        cs, sn = math.cos(th), math.sin(th)
        pts = np.column_stack((cs * rel[:, 0] + sn * rel[:, 1], -sn * rel[:, 0] + cs * rel[:, 1]))
        pts = pts[np.hypot(pts[:, 0], pts[:, 1]) < c['max_range']]
        if ((pts[:, 0] > c['back_x']) & (pts[:, 0] < c['front_x']) & (np.abs(pts[:, 1]) < c['half_width'])).any():
            return 'collision', t, ev
        if at_goal((x, y, th), a, goal, c):
            return 'reached', t, ev
        ge = wrap(math.atan2(goal[1] - y, goal[0] - x) - th)
        goal_turns_ok = travelled >= commit_until and t >= guard_until
        if abs(ge) > math.radians(c['goal_away_deg']) and goal_turns_ok:
            away_since = t if away_since is None else away_since
            if t - away_since >= c['goal_away_s']:
                ang = (margin_heading(pts, c, ge, 1.2, math.radians(fix['margin_deg'])) if fix.get('margin_deg')
                       else best_heading(pts, c, ge, 1.2))
                if ang is not None and abs(ang) > math.radians(c['goal_turn_deg']):
                    do_turn(ang, 'away'); away_since = None
                    continue
        else:
            away_since = None
        v, w, nt = decide(pts, c, turning)
        if v < 0:
            v, w = 0.0, 0.0
        if v == 0.0 and w != 0.0:
            if abs(ge) > math.radians(c['goal_turn_deg']):
                gaps = find_gap(pts, c)
                side = 1 if ge > 0 else -1
                if side != nt and gaps[side][0] is not None and (gaps[-side][0] is None or gaps[side][0]
                                                                 <= gaps[-side][0] + math.radians(c['goal_side_extra_deg'])):
                    nt = side
            do_turn(turn_angle(pts, c, nt), 'block')
            turning = nt
            if fix.get('commit_m'):
                commit_until = travelled + fix['commit_m']
            if fix.get('osc_n') and no_progress_turns >= fix['osc_n']:
                guard_until = t + fix['osc_s']
            continue
        if v == 0.0 and w == 0.0:
            wedged_since = t if wedged_since is None else wedged_since
            if t - wedged_since > 3.0:
                return 'stuck', t, ev
            t += DT
            continue
        wedged_since = None
        if v > 0 and w == 0.0 and nt == 0 and goal_turns_ok:
            kind, val = goal_step((x, y, th), goal, pts, c, V_FWD, correcting)
            if kind == 'turn' and fix.get('margin_deg'):
                dist = math.hypot(goal[0] - x, goal[1] - y)
                look = min(dist, c['stop_distance'] + c['steer_distance'])
                if not heading_clear(pts, c, val + math.copysign(math.radians(fix['margin_deg']), val), look):
                    alt = margin_heading(pts, c, ge, c['stop_distance'] + c['steer_distance'], math.radians(fix['margin_deg']))
                    kind, val = (('turn', alt) if alt is not None and abs(alt) > math.radians(c['goal_turn_deg'])
                                 and abs(wrap(ge - alt)) < abs(ge) else ('steer', 0.0))
            if kind == 'turn':
                do_turn(val, 'goal'); correcting = False
                continue
            w = val; correcting = val != 0.0
        turning = nt
        vr = V_FWD if w == 0.0 else V_CURVE
        x += vr * math.cos(th) * DT; y += vr * math.sin(th) * DT; th += w * DT
        travelled += vr * DT
        t += DT
    return 'timeout', t, ev


def pingpong(ev):
    """goal / away turns followed by an avoid turn with < 0.1 m driven in between (the observed loop)."""
    return sum(1 for (_, k0, _, _), (_, k1, _, d1) in zip(ev, ev[1:]) if k0 in ('goal', 'away') and k1 == 'block' and d1 < 0.1)


FIXES = {
    'today (no fix)': {},
    'F1 commit 0.3 m': {'commit_m': 0.3},
    'F2 margin 5 deg': {'margin_deg': 5.0},
    'F3 ask 3 deg less': {'comp_deg': 3.0},
    'F1+F2': {'commit_m': 0.3, 'margin_deg': 5.0},
    'F1+F2+F3': {'commit_m': 0.3, 'margin_deg': 5.0, 'comp_deg': 3.0},
    'F1+F2+F3+F4': {'commit_m': 0.3, 'margin_deg': 5.0, 'comp_deg': 3.0, 'osc_n': 3, 'osc_s': 3.0},
}

if __name__ == '__main__':
    seeds = int(sys.argv[1]) if len(sys.argv) > 1 else 30
    for sname, world in scenarios().items():
        print(f'\n### {sname}')
        print(f'{"variant":22s} {"reached":>8s} {"stuck":>6s} {"timeout":>8s} {"collide":>8s} {"ping-pong/run":>14s} {"turns/run":>10s} {"time s (reached)":>17s}')
        for fname, fix in FIXES.items():
            res = [run(world, fix, s) for s in range(seeds)]
            out = [r[0] for r in res]
            pp = np.mean([pingpong(r[2]) for r in res]); nt = np.mean([len(r[2]) for r in res])
            tr = [r[1] for r in res if r[0] == 'reached']
            print(f'{fname:22s} {out.count("reached"):8d} {out.count("stuck"):6d} {out.count("timeout"):8d} {out.count("collision"):8d}'
                  f' {pp:14.1f} {nt:10.1f} {np.median(tr) if tr else float("nan"):17.1f}')
