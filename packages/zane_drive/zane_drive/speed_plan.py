"""Variable speed for the simple run (operator 2026-12-17). Pure, tested; used by forward_avoid. Speeds in us of
forward pulse offset (the unit the operator tunes in; 178 us = today's cruise).

Rules (operator):
  free ahead  -> start from the last run's speed (persisted) and ramp up to cap_us;
  obstacle    -> slow down linearly between slow_distance and stop_distance (avoid.decide still stops/turns);
  stuck       -> commanded forward but the lidar shows no motion for stuck_window_s -> push harder in steps;
                 give up after stuck_steps steps without moving: stop for give_up_s, then start again.
Guards:
  no ramp-up and no stuck push while the lidar is sun-blind (forward valid-beam share < min_valid_ratio),
  no push with an obstacle inside push_lockout (never shove into something), boosts are never saved as the
  'last speed'.
"""
import json
import os


class SpeedPlanner:
    def __init__(self, cfg, start_us=None):
        self.c = cfg
        self.speed_us = float(start_us if start_us is not None else cfg['start_us'])
        self.speed_us = min(max(self.speed_us, cfg['min_us']), cfg['cap_us'])
        self.boost_steps = 0
        self.stuck_since = None
        self.give_up_until = None
        self.last_t = None
        self.state = 'cruise'

    def step(self, t, driving, d_ahead, valid_ratio, moved):
        """One planner tick. t s; driving: avoid.decide wants to go forward; d_ahead: free distance past the bumper
        in the strip ahead (m, inf if clear); valid_ratio: forward lidar valid-beam share; moved: True/False/None
        (None = can't tell) from the lidar motion check over the last stuck window. Returns forward offset us."""
        c = self.c
        dt = 0.0 if self.last_t is None else max(0.0, min(t - self.last_t, 0.5))
        self.last_t = t
        blind = valid_ratio < c['min_valid_ratio']
        if self.give_up_until is not None:
            if t < self.give_up_until:
                self.state = 'gave_up'
                return 0.0
            self.give_up_until, self.boost_steps, self.stuck_since = None, 0, None
        if not driving:
            self.stuck_since, self.boost_steps = None, 0
            self.state = 'turning'
            return 0.0
        free = d_ahead >= c['free_distance']
        if free and not blind and self.boost_steps == 0 and moved is not False:   # no ramp while it isn't moving
            self.speed_us = min(self.speed_us + c['ramp_up_us_per_s'] * dt, c['cap_us'])
        # obstacle slow-down: linear from speed_us at slow_distance to min_us at stop_distance
        k = (d_ahead - c['stop_distance']) / max(c['slow_distance'] - c['stop_distance'], 1e-6)
        target = c['min_us'] + (self.speed_us - c['min_us']) * min(max(k, 0.0), 1.0)
        self.state = 'cruise' if free else 'slowing'
        # stuck: pushing forward, nothing in the way, lidar can see, and it says we did not move
        can_push = not blind and d_ahead > c['push_lockout'] and moved is not None
        if can_push and moved is False:
            if self.stuck_since is None:
                self.stuck_since = t
            elif t - self.stuck_since >= c['stuck_window_s']:
                self.stuck_since = t                        # one more window per step
                if self.boost_steps >= c['stuck_steps']:
                    self.give_up_until = t + c['give_up_s']
                    self.state = 'gave_up'
                    return 0.0
                self.boost_steps += 1
        elif moved:
            self.stuck_since, self.boost_steps = None, 0
        if self.boost_steps:
            self.state = f'stuck_push_{self.boost_steps}'
            # push_first (sand arena): on top of the speed allowed here, so it still slows down in front of an obstacle
            target = (target if c.get('push_first') else max(target, self.speed_us)) + self.boost_steps * c['stuck_step_us']
        return min(target, c['stuck_max_us'] if self.boost_steps else c['cap_us'])


def load_speed(path, default):
    try:
        with open(os.path.expanduser(path)) as f:
            return float(json.load(f)['speed_us'])
    except (OSError, ValueError, KeyError, TypeError):
        return default


def save_speed(path, speed_us):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump({'speed_us': round(float(speed_us), 1)}, f)
    os.replace(tmp, path)       # atomic: a power cut never leaves half a file


def moved_by_scan(prev, now, min_change):
    """Lidar motion check without odometry: median |range change| over beams valid in both scans (forward sector,
    same beam order) above min_change m. None if too few beams to judge (sun-blind)."""
    import numpy as np
    prev, now = np.asarray(prev, float), np.asarray(now, float)
    if prev.shape != now.shape:       # blinded by the sun the lidar sends scans of changing length (run 2026-12-29 13:32: it crashed here)
        return None
    ok = np.isfinite(prev) & np.isfinite(now) & (prev > 0.05) & (now > 0.05)
    if ok.sum() < 20:
        return None
    return bool(np.median(np.abs(now[ok] - prev[ok])) > min_change)
