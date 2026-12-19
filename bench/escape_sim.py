"""Closed-loop 2-D test of the stop-zone + escape logic (plan docs/PLAN_confined_planner_2026-12-19.md, test 2).
Random boulder pockets around the rover; lidar ray-cast with 20-40 % of rays dropped (sun); turn-by-angle with
+-2.5 deg error; drives / reverses with +-15 % slip; a collision-monitor stand-in that refuses any motion that would
touch. Runs the same decide / turn_angle / find_gap / EscapeController code as forward_avoid (angle mode), and the
same pose integration (gyro yaw + commanded speed, so slip is a real error for the grid).
Pass per pocket: no contact, never > 3 turn-direction flips in 10 s, out of the pocket (1.5 m from start) in 60 s.
  python bench/escape_sim.py [n_pockets] [seed] [--old]     (--old = the planner without escape, for comparison)
"""
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages' / 'zane_drive'))
from zane_drive.avoid import decide, find_gap, turn_angle          # noqa: E402
from zane_drive.escape import BACK_X, FRONT_X, HALF_W, EscapeController, LocalGrid  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CFG = yaml.safe_load(open(ROOT / 'packages/zane_drive/config/forward_avoid.yaml'))['forward_avoid']['ros__parameters']
DT = 1 / 13.4                                   # one scan
TURN_RATE = 1.0                                 # rad/s the STM32 pivots at
REAL = CFG['real_speed_scale']
VERBOSE = False
RESET = '--no-reset' not in sys.argv     # --no-reset = the stuck timer kept across turns (before 2026-12-19 fix)
ONLY = None


def pocket(rng):
    """Boulders (x, y, r) in world: a U of boulders around the start (open on a random side), plus clutter."""
    obs = []
    open_dir = rng.uniform(-math.pi, math.pi)
    radius = rng.uniform(0.75, 0.95)            # pocket radius: tight for an 0.83 m rover with an offset bucket
    for a in np.arange(0, 2 * math.pi, rng.uniform(0.32, 0.45)):
        if abs((a - open_dir + math.pi) % (2 * math.pi) - math.pi) < rng.uniform(0.45, 0.7):
            continue                            # the way out (0.6-1.0 m wide)
        r = rng.uniform(0.08, 0.2)
        d = radius + rng.uniform(-0.1, 0.15)
        obs.append((d * math.cos(a), d * math.sin(a), r))
    for _ in range(rng.integers(4, 10)):        # clutter further out
        a, d = rng.uniform(-math.pi, math.pi), rng.uniform(1.6, 3.0)
        obs.append((d * math.cos(a), d * math.sin(a), rng.uniform(0.08, 0.25)))
    return np.array(obs)


def touches(obs, x, y, th):
    """Real outline (no margin) vs boulders."""
    c, s = math.cos(th), math.sin(th)
    dx, dy = obs[:, 0] - x, obs[:, 1] - y
    bx, by = c * dx + s * dy, -s * dx + c * dy
    qx = np.clip(bx, BACK_X, FRONT_X)
    qy = np.clip(by, -HALF_W, HALF_W)
    return bool(np.any(np.hypot(bx - qx, by - qy) < obs[:, 2]))


def scan(obs, x, y, th, rng, drop):
    """Valid lidar returns in base_link (lidar at 0, 0.04), rays dropped like in sun."""
    lx, ly = x - 0.04 * math.sin(th), y + 0.04 * math.cos(th)
    a = th + np.radians(np.arange(0, 360, 1.0))
    ux, uy = np.cos(a)[:, None], np.sin(a)[:, None]
    ox, oy = obs[None, :, 0] - lx, obs[None, :, 1] - ly
    t = ox * ux + oy * uy
    d2 = (ox ** 2 + oy ** 2) - t ** 2
    hit = (t > 0) & (d2 < obs[None, :, 2] ** 2)
    rng_ = np.where(hit, t - np.sqrt(np.maximum(obs[None, :, 2] ** 2 - d2, 0)), np.inf).min(axis=1)
    rng_ += rng.normal(0, 0.01, rng_.shape)
    keep = np.isfinite(rng_) & (rng_ < CFG['max_range']) & (rng.random(rng_.shape) > drop)
    rb = a[keep] - th
    return np.column_stack((rng_[keep] * np.cos(rb), 0.04 + rng_[keep] * np.sin(rb)))


class Sim:
    def __init__(self, obs, rng, use_escape):
        self.obs, self.rng = obs, rng
        self.true = [0.0, 0.0, rng.uniform(-math.pi, math.pi)]    # x, y, yaw (world)
        self.gyro0 = self.true[2]
        self.est = [0.0, 0.0]                                     # what the rover thinks (grid frame)
        self.grid = LocalGrid()
        self.esc = EscapeController() if use_escape else None
        self.drop = rng.uniform(0.2, 0.4)
        self.turning = 0
        self.t = 0.0
        self.contacts = self.blocked = 0
        self.turn_log = []
        self.held_trips = 0
        self.cmd = None                          # current motion: ('turn', target_yaw) / ('move', v, w, until)

    def yaw(self):
        return self.true[2] - self.gyro0         # gyro: exact rotation from start (its 1-4 deg error is in turns)

    def monitor(self, v, w):
        """nav2 collision monitor stand-in, approach mode: scale the command so contact with the outline (its polygon,
        no pad since 2026-12-19) is at least 0.8 s away along the commanded motion."""
        x, y, th = self.true
        pad = np.column_stack((self.obs[:, :2], self.obs[:, 2]))   # monitor: exact outline since 2026-12-19
        for k in range(1, 17):
            tt = k * 0.05
            if abs(w) > 1e-6:
                r = v / w
                px, py = x + r * (math.sin(th + w * tt) - math.sin(th)), y - r * (math.cos(th + w * tt) - math.cos(th))
            else:
                px, py = x + v * tt * math.cos(th), y + v * tt * math.sin(th)
            if touches(pad, px, py, th + w * tt):
                f = (k - 1) * 0.05 / 0.8
                self.blocked += f < 1.0
                return v * f, w * f
        return v, w

    def step_motion(self, v, w):
        """Advance the true pose by one scan (after the collision monitor), with slip."""
        v, w = self.monitor(v, w)
        x, y, th = self.true
        slip = 1.0 + self.rng.uniform(-0.15, 0.15)
        nth = th + w * DT
        nx, ny = x + v * slip * DT * math.cos(th), y + v * slip * DT * math.sin(th)
        if touches(self.obs, nx, ny, nth):
            self.contacts += 1                   # would touch even after the monitor: counted as a contact
        else:
            self.true = [nx, ny, nth]
        return v                                 # the pulses the STM32 put out: what forward_avoid integrates

    def tick(self):
        pts = scan(self.obs, *self.true, self.rng, self.drop)
        yaw = self.yaw()
        v_cmd, w_cmd = self.control(pts, yaw)
        v_out = self.step_motion(v_cmd, w_cmd)
        self.est[0] += v_out * DT * math.cos(yaw)
        self.est[1] += v_out * DT * math.sin(yaw)
        self.t += DT

    def control(self, pts, yaw):
        """forward_avoid, angle mode (+ escape), with STM32 turns and timed moves executed over the scans."""
        self.grid.update(self.t, (self.est[0], self.est[1], yaw), pts, (0.0, 0.04))
        if self.cmd is not None:
            if self.cmd[0] == 'turn':
                err = (self.cmd[1] - yaw + math.pi) % (2 * math.pi) - math.pi
                if abs(err) > 0.02 and self.t < self.cmd[2]:      # turn_wait_s: no done report -> plan again
                    return 0.0, math.copysign(min(TURN_RATE, abs(err) / DT), err)
            elif math.hypot(self.est[0] - self.cmd[4][0], self.est[1] - self.cmd[4][1]) < 0.95 * self.cmd[5] \
                    and self.t < self.cmd[3]:
                return self.cmd[1], self.cmd[2]
            self.cmd = None
            self.reset_stuck()                    # forward_avoid: turn done / escape move ended
        e = self.esc
        if e is not None and e.active:
            act = e.next_action(self.t, self.grid, (self.est[0], self.est[1], yaw))
            if act[0] == 'exit':
                self.turning = 0
            elif act[0] == 'wait':
                return 0.0, 0.0
            else:
                return self.start(act, yaw)
        v, w, new_turn = decide(pts, dict(CFG, reverse_enabled=e is None and CFG['reverse_enabled']), self.turning)
        if v < 0.0:                                                # old wedge reverse (only without escape)
            self.cmd = ('move', -CFG['reverse_speed'] * REAL, w, self.t + CFG['reverse_s'], tuple(self.est), 9.0)
            return self.cmd[1], self.cmd[2]
        if v == 0.0 and w == 0.0 and e is not None and self.t >= e.cooldown_until:
            e.enter(self.t, yaw, tuple(self.est))                  # wedged: cannot turn either way
            return self.control_escape(yaw)
        if v == 0.0 and w != 0.0:
            if e is not None:
                gaps = find_gap(pts, CFG)
                window = sum(r for _, r in gaps.values())
                if e.check_turn(self.t, tuple(self.est), new_turn, gaps[new_turn][0] is not None, window):
                    e.enter(self.t, yaw, tuple(self.est))
                    return self.control_escape(yaw)
            ang = turn_angle(pts, CFG, new_turn)
            if e is not None:
                e.turned(self.t, ang)
            self.turning = new_turn
            return self.start(('turn', ang), yaw)
        if e is not None:
            if v > 0.0:
                e.drove_on(tuple(self.est))
                if e.held(self.t, tuple(self.est)):
                    self.held_trips += 1
                    e.enter(self.t, yaw, tuple(self.est))
                    return self.control_escape(yaw)
            else:
                e.not_driving()
        self.turning = new_turn
        return v * REAL, w

    def reset_stuck(self):
        if self.esc is not None and RESET:
            self.esc.not_driving()

    def control_escape(self, yaw):
        act = self.esc.next_action(self.t, self.grid, (self.est[0], self.est[1], yaw))
        if act[0] in ('exit', 'wait'):
            return 0.0, 0.0
        return self.start(act, yaw)

    def start(self, act, yaw):
        if VERBOSE:
            print(f'   t={self.t:5.1f} est=({self.est[0]:+.2f},{self.est[1]:+.2f}) true=({self.true[0]:+.2f},'
                  f'{self.true[1]:+.2f}) yaw={math.degrees(yaw):+5.0f} {"ESC" if self.esc and self.esc.active else "   "} '
                  + ' '.join(f'{x:+.2f}' if isinstance(x, float) else str(x) for x in act))
        self.reset_stuck()                        # forward_avoid: turn asked / escape move started
        if act[0] == 'turn':
            self.turn_log.append((self.t, act[1]))
            target = yaw + act[1] * (1 + self.rng.normal(0, 0.03)) + math.radians(self.rng.normal(0, 2.5))
            self.cmd = ('turn', target, self.t + CFG['turn_wait_s'])
            return self.control_turn(yaw)
        real = CFG['escape_speed'] * REAL
        dur = act[1] / real
        sign = 1.0 if act[0] == 'drive' else -1.0
        w = act[2] / dur if act[0] == 'reverse' else 0.0
        self.cmd = ('move', sign * real, w, self.t + 3 * dur + 0.5, tuple(self.est), act[1])
        return self.cmd[1], self.cmd[2]

    def control_turn(self, yaw):
        err = (self.cmd[1] - yaw + math.pi) % (2 * math.pi) - math.pi
        return 0.0, math.copysign(min(TURN_RATE, abs(err) / DT), err)

    def flips_10s(self):
        worst = 0
        for i, (t, _) in enumerate(self.turn_log):
            w = [a for tt, a in self.turn_log[i:] if tt - t < 10.0]
            worst = max(worst, sum(1 for a, b in zip(w, w[1:]) if a * b < 0))
        return worst


def run(n, seed, use_escape):
    passed = 0
    rows = []
    trips = 0
    for k in range(n):
        rng = np.random.default_rng(seed * 1000 + k)            # each pocket reproducible on its own
        obs = pocket(rng)
        global VERBOSE
        VERBOSE = ONLY is not None and k in ONLY
        s = Sim(obs, rng, use_escape)
        # nothing inside the collision monitor's outline (+2 cm) at the start: the real rover never gets that close
        obs = np.array([o for o in obs if not touches(np.array([[o[0], o[1], o[2] + 0.03]]), *s.true)])
        s.obs = obs
        out_t = None
        while s.t < 60.0:
            s.tick()
            if math.hypot(s.true[0], s.true[1]) > 1.5:
                out_t = s.t
                break
        flips = s.flips_10s()
        ok = out_t is not None and s.contacts == 0 and flips <= 3
        passed += ok
        rows.append((k, ok, out_t, s.contacts, s.blocked, flips, len(s.turn_log)))
        print(f'pocket {k:2d}: {"PASS" if ok else "FAIL"}  out {"%.1f s" % out_t if out_t else "no":>7}  contacts '
              f'{s.contacts}  monitor stops {s.blocked:3d}  max flips/10 s {flips}  turns {len(s.turn_log)}')
        trips += s.held_trips
    times = [r[2] for r in rows if r[2]]
    print(f'escape entries from "not moving (pulses)": {trips}')
    print(f'{"escape" if use_escape else "old planner"}: {passed}/{n} passed; median time out '
          f'{np.median(times) if times else float("nan"):.1f} s')
    return passed, n


if __name__ == '__main__':
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    for a in sys.argv[1:]:
        if a.startswith('--show='):
            ONLY = {int(x) for x in a[7:].split(',')}
    run(int(args[0]) if args else 20, int(args[1]) if len(args) > 1 else 1, '--old' not in sys.argv)
