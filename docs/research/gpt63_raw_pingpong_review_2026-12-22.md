## Recommendation

Test **1 + 2 + 3 together**, with independent switches for ablation. Leave 4 disabled initially.

Fix 1 breaks the observed feedback loop. Fix 2 makes the selected heading more robust. Fix 3 corrects the systematic actuator error. Fix 4 is useful insurance only if residual oscillations survive the first three.

I read `docs/ANALYSIS_pingpong_2026-12-22.md` and traced the actual decision paths in `forward_avoid.py`, `goal.py`, `avoid.py`, `escape.py` and `forward_avoid.yaml`. This is a design review. I haven't changed the code or run simulations.

## 1. Distance commitment after avoidance

**Recommended, with two qualifications.** Suppress goal steering as well as goal pivots, and measure displacement using raw Yalio odometry.

Currently, `forward_avoid.py` has three ways to undo an avoidance decision before making meaningful progress.

- The wrong-way guard around line 511.
- `goal_step()` around line 604, including its continuous steering correction.
- The route corner blend around line 486.

The existing `commit_s` only applies to continuous-mode pivot direction. Leave it alone.

### Implementation

Add to both `defaults` and YAML:

```yaml
goal_commit_m: 0.30
```

In `__init__`:

```python
self.goal_commit_xy = None
self.pending_turn_kind = None
```

Add helpers:

```python
def _clear_goal_commit(self):
    self.goal_commit_xy = None
    self.away_since = None
    self.correcting = False
    self.waiting_still = False

def _goal_committed(self):
    if self.goal_commit_xy is None:
        return False

    x, y = self.odom_pose[:2]
    sx, sy = self.goal_commit_xy

    if math.hypot(x - sx, y - sy) >= self.cfg['goal_commit_m']:
        self._clear_goal_commit()
        return False

    return True
```

At the existing `blocked: turn` publication around line 588:

```python
self.pending_turn_kind = 'avoid' if self.route else None
self.turn_pub.publish(Float32(data=float(ang)))
self.turn_pending_since = now
```

In `_on_turn_done()`, before clearing the pending state:

```python
if (self.pending_turn_kind == 'avoid'
        and len(m.data) == 3 and m.data[2]
        and self.stm_mode == 'A'
        and self.odom_pose is not None
        and not self.arrived and not self.goal_done
        and self.cfg['goal_commit_m'] > 0):

    self._clear_goal_commit()
    self.goal_commit_xy = tuple(self.odom_pose[:2])

self.pending_turn_kind = None
```

Anchor **after completion**, so displacement during braking or pivoting doesn't consume the commitment. Every subsequent successful avoidance pivot reanchors it.

Clear `pending_turn_kind` on turn timeout, failed result, escape ownership change and AUTO exit. Explicitly tag other turn publications as `goal`, `away`, `align` or `escape` to prevent misclassification.

Use raw `odom_pose` because `_rpose()` can jump when ICP applies `pose_fix`. The escape controller's pulse-integrated `self.pose` is also unsuitable for this measurement.

### In `_scan()`

Immediately after memory warm-up and snap, before the corner block:

```python
committed = (
    rp is not None
    and self.stm_mode == 'A'
    and c['turn_mode'] == 'angle'
    and self._goal_committed()
)

suppress_goal = committed or now < self.reverse_until
```

Apply the following gates:

```python
# New corner blend initiation only
elif not suppress_goal and ...:
    ...

# Wrong-way guard
ge = (self._goal_err()
      if self.stm_mode == 'A'
      and self.blend is None
      and not suppress_goal else None)

# Existing normal goal_step block
if not suppress_goal and ...:
    kind, val = goal_step(...)
```

The existing wrong-way `else` resets `away_since`. Keep that behavior.

**Do not return early during commitment.** Continue through `decide()`, obstacle steering, blocked turns, speed planning, waypoint braking, stuck detection and escape.

I would initially retain the blocked-turn goal-side preference using `goal_side_extra_deg`. It chooses between avoidance gaps when another pivot is necessary. If simulations show repeated reversals, disable that preference while committed as a separate experiment.

### Failure cases

- **U-trap/dead end:** commitment can drive deeper into the trap. Escape must remain authoritative.
- **Waypoint behind an obstacle:** 30 cm may be insufficient to clear the obstacle's end, producing a slower stop-turn-drive loop.
- **Short leg:** a 30 cm commitment can substantially overshoot the desired approach.
- **Odometry freeze:** commitment may persist indefinitely. Add stale-odometry detection and stop/recover rather than silently resuming goal turns based on elapsed time.
- **Repeated small avoidance pivots:** repeated reanchoring can starve goal navigation. Instrument total committed distance and duration.

I would test 0.15, 0.30 and 0.40 m before adding adaptive commitment.

## 2. Angular margin on goal headings

**Recommended.** There is an important implementation detail in `goal.py`: changing `best_heading()` alone misses the direct `heading_clear()` shortcut in `goal_step()`.

Add:

```yaml
goal_margin_deg: 5.0
```

In `goal.py`:

```python
def goal_heading_clear(pts, cfg, ang, look):
    if not heading_clear(pts, cfg, ang, look):
        return False

    margin = math.radians(cfg.get('goal_margin_deg', 0.0))
    if margin <= 0 or abs(ang) < 1e-6:
        return True

    extra = ang + math.copysign(margin, ang)
    return heading_clear(pts, cfg, extra, look)
```

Replace both checks:

```python
# best_heading()
if goal_heading_clear(pts, cfg, ang, look):
    return ang

# goal_step(), direct bearing
look = min(dist, cfg['stop_distance'] + cfg['steer_distance'])
if goal_heading_clear(pts, cfg, e, look):
    return 'turn', e
```

The wrong-way guard already calls `best_heading()`, so it inherits the margin automatically.

Preserve the existing full 1.2 m detour lookahead and shorter direct-goal lookahead. Keep `avoid.find_gap()`, `turn_angle()`, `side_margin`, and obstacle detection unchanged.

For arrival alignment, retain the existing `heading_clear(all_pts, c, e, 0.0)` and optionally check the additional pivot sweep with zero lookahead. Alignment has no immediate forward-driving requirement.

Do not wrap `extra` across ±π. That could check an entirely different pivot direction.

### Failure cases

- **Narrow gaps:** a valid opening may have less than 5° angular clearance. Both direct and detour candidates can disappear.
- **U-traps:** rejecting the only useful heading can make the rover continue in the wrong direction.
- **Short legs:** excessive angular conservatism may reject an otherwise reachable waypoint.
- **Thin obstacles:** checking two endpoints doesn't prove every intermediate forward strip is clear. If this matters in simulation, sample intermediate headings at approximately 1°.

At 0.8 m range, 5° corresponds to roughly 7 cm of lateral allowance. That's significant relative to the 24 cm half-width.

Also instrument candidate rejection and scan processing time. `heading_clear()` already performs repeated NumPy rotations across the pivot sweep.

## 3. Compensate goal-turn overshoot

**Recommended.** Apply compensation once, immediately before publishing the turn request.

```yaml
goal_comp_deg: 3.0
goal_comp_min_deg: 8.0
```

In `forward_avoid.py`:

```python
def _goal_turn_request(self, target):
    c = self.cfg
    threshold = math.radians(c['goal_comp_min_deg'])
    comp = math.radians(c['goal_comp_deg'])

    if abs(target) <= threshold:
        return target

    return math.copysign(
        max(0.0, abs(target) - comp), target)
```

Replace the three existing publications:

| Location | Target |
|---|---|
| Arrival alignment, ~419 | `e` |
| Wrong-way guard, ~521 | `ang` |
| Normal `goal_step()` pivot, ~619 | `val` |

```python
asked = self._goal_turn_request(target)
self.turn_pub.publish(Float32(data=float(asked)))
self.turn_pending_since = now
```

Log both `target` and `asked`. Retain the existing `_on_turn_done()` measurement.

Leave blocked avoidance, escape turns, continuous steering, blend commands and `turn_extra_deg` unchanged.

**Perform clearance checks and threshold comparisons against the intended target**, before compensation. Otherwise an intended 16° correction becomes a 13° command and might incorrectly fall below `goal_turn_deg`.

### Interaction with fix 2

Assuming the measured overshoot distribution remains approximately normal:

| Configuration | Mean residual error | Probability of overshooting target by >5° |
|---|---:|---:|
| No compensation | +3.4° | ~30% |
| 3° compensation | +0.4° | ~7% |

Those are illustrative estimates from the reported mean and SD, not measured collision probabilities.

One-sided margin still leaves an undershoot risk. A compensated turn can land on the opposite edge of a narrow gap. Test symmetric clearance as a follow-up if that appears frequently.

### Failure cases

- **Changed traction or battery conditions:** compensation can introduce systematic undershoot.
- **Narrow gap:** the rover may stop short of entering the opening.
- **Small alignment turns:** the 8° threshold creates a discontinuity. An 8.1° target requests 5.1°, whereas 8° requests 8°.
- **Final alignment:** `goal_aligned` is currently set before publishing. A poor or failed turn does not automatically get a second correction. Measure final heading error independently of `goal_done`.

No additional persistent state is required.

## 4. Optional oscillation guard

**Defer initially.** The escape controller already tracks reactive turns through `esc.check_turn()`, `esc.turned()` and `esc.drove_on()`. However, it doesn't see the intervening goal pivots, which explains why it can miss this specific oscillation.

I would use a separate route-level detector.

```yaml
goal_osc_enabled: false
goal_osc_turns: 3
goal_osc_progress_m: 0.40
goal_osc_hold_s: 3.0
```

In `__init__`:

```python
self.osc_xy = None
self.osc_turns = []
self.osc_until = 0.0
```

On successfully completed `avoid`, `goal` or `away` pivots:

```python
xy = tuple(self.odom_pose[:2])

if self.osc_xy is None or math.dist(xy, self.osc_xy) >= 0.40:
    self.osc_xy = xy
    self.osc_turns.clear()

self.osc_turns.append((kind, math.copysign(1, turned)))
self.osc_turns = self.osc_turns[-3:]

if (len(self.osc_turns) == 3
        and any(k == 'avoid' for k, s in self.osc_turns)
        and any(k in ('goal', 'away') for k, s in self.osc_turns)
        and len({s for k, s in self.osc_turns}) > 1):

    self.osc_until = self._now() + 3.0
    self.osc_turns.clear()
    self.away_since = None
```

Use the configured parameters in implementation. Also reset the progress anchor and history when displacement reaches 0.4 m during ordinary driving.

```python
suppress_goal = (
    committed
    or now < self.osc_until
    or now < self.reverse_until
)
```

I would require mixed avoidance/goal turns and opposite signs rather than triggering on every three pivots. That preserves legitimate same-direction sweeps out of dead ends.

### Failure cases

- Three legitimate corrections around closely spaced obstacles can activate it.
- At roughly 0.35 m/s real forward speed, three seconds can permit over a metre of travel away from the waypoint.
- A timer can expire entirely while the rover is blocked.
- A 0.3 m commitment followed by another pivot is still below the 0.4 m guard threshold. The two fixes can compound unnecessarily.

If enabled, release the guard early upon 0.4 m actual displacement. Never force forward motion.

## State lifecycle and existing interactions

Centralize the new state cleanup. **Do not put it inside `_reset_stuck()`**. That function runs at turn start and completion, which would destroy commitment and oscillation history.

| Event | Required behavior |
|---|---|
| Initial route start | Clear commitment, oscillation state, pending classification and `away_since`. |
| `_next_leg()` | Clear all new state, including pass-through, blend and expanded `back` legs. |
| First `self.arrived = True` | Clear commitment and oscillation immediately. Invalidate pending avoidance classification. Preserve the physical turn wait. |
| Arrival hold/alignment | Never suppress alignment. Keep `arrived` latched. Exclude alignment from oscillation counting. |
| Successful blocked pivot | Reanchor commitment and record oscillation event. |
| Failed/timed-out pivot | Clear pending classification. Don't create a new commitment from an unconfirmed pivot. |
| Escape entry | Clear new route-control state at all three `esc.enter()` sites. |
| Escape active | No commitment, compensation, oscillation counting or goal intervention. |
| Escape exit | Start fresh, preserving escape controller cooldown and its own history. |
| Normal reverse | Clear commitment and oscillation on reverse initiation. Suppress wrong-way guard and blend throughout reverse. |
| AUTO exit/re-entry | Clear transient state on both transitions. Preserve route origin, leg, arrival latch, breadcrumbs and completed status. |
| Memory warm-up | Keep existing stop and memory updates. Do not arm or advance a timer-based commitment here. |

Replace the current `stm/mode` lambda with an edge-sensitive callback:

```python
def _on_mode(self, m):
    was_auto = self.stm_mode == 'A'
    self.stm_mode = m.data

    if was_auto != (self.stm_mode == 'A'):
        self._reset_goal_transients()
```

Also audit stale `blend`, `move`, `reverse_until` and pending-turn ownership on AUTO transitions. The existing mode callback only assigns `stm_mode`.

### Three particularly important interactions

**Wrong-way guard.** It currently runs before `decide()`, reverse handling and the general pending-turn block. Suppress and reset its timer during commitment. Once released, require a fresh `goal_away_s = 3.0` interval.

**Arrival latch.** Keep arrival before avoidance, as currently implemented. `at_goal()` accepts either proximity or crossing the waypoint's perpendicular finish line, with no cross-track limit. Commitment can therefore produce a false successful arrival far beside an obstructed waypoint. Simulation must measure actual waypoint distance separately.

**Memory.** The YAML defaults have both `memory` and `world_memory` disabled, whereas the documented runs used memory. Reproduce the actual launch overrides. World-memory warm-up currently happens after arrival and escape processing. These fixes should not introduce any additional path around that stop.

## Minimum 2D simulation

Use the real `decide()`, `goal_step()`, `best_heading()`, `at_goal()` and `EscapeController`, with the `_scan()` decision ordering reproduced faithfully. A simulation of `goal_step()` alone will miss the failure.

### Model

- Rectangular footprint from `back_x = -0.54`, `front_x = 0.31`, `half_width = 0.24`.
- Ray-cast lidar at approximately 13.4 Hz, using the configured sensor transform.
- Differential-drive kinematics, finite braking, turn completion delay, `turn_still_s` and actual speed scaling.
- Signed turn magnitude error sampled from the measured distribution, preferably bootstrapped from the 133 measurements.
- Include deterministic overshoot cases of 0°, 3°, 6° and 9°.
- Independent ground-truth collision checking throughout pivots and motion.
- Memory on and off, including startup warm-up.

### Scenarios and acceptance criteria

| Scenario | Required result |
|---|---|
| **Recorded strip-edge geometry**, mirrored left/right, obstacle 0.40–0.56 m beyond bumper and lateral 0.15–0.24 m | Baseline reproduces ping-pong. Fixed version makes ≥0.30 m progress or legitimately enters escape/arrives. No repeated stationary avoid↔goal cycle. |
| **Finite wall with waypoint behind it** | Navigate around either end and reach waypoint. No repeated 30 cm sawtooth indefinitely. |
| **U-trap**, goal beyond closed end | Exit through opening without contact. Escape remains available during commitment. |
| **Dead end**, including insufficient pivot space | Reverse/escape or safely hold if physically trapped. No indefinite alternating pivots or forced forward command. |
| **Narrow gaps**, widths 0.52, 0.58, 0.65 and 0.80 m | No contact. Retain traversal of feasible gaps demonstrated by baseline. Measure margin-induced rejection. |
| **Short legs**, 0.15–1.2 m, obstacle near waypoint | No missed latch, no extra goal pivot after arrival, no false finish-line success far from waypoint. |
| **Open space and corners**, ±90°, 180°, pass/blend/stop, hold and `back` | No spurious commitment or guard activation. Normal route and alignment behavior preserved. |
| **Interruptions**, AUTO toggle, lost turn report, odometry freeze, collision-monitor hold, reverse, memory warm-up | No stale commitment, no reverse counted as progress, no goal intervention during escape, no motion through warm-up. |

### Experiment matrix

| Build | Purpose |
|---|---|
| Baseline | Reproduce recorded failure. |
| 1 | Establish whether commitment alone breaks it. |
| 2 + 3 | Establish whether heading accuracy alone is sufficient. |
| 1 + 2 | Isolate compensation benefit. |
| 1 + 2 + 3 | Preferred candidate. |
| 1 + 2 + 3 + 4 | Only if residual oscillations remain. |

Run at least 50 paired random seeds per obstacle scenario using identical disturbances across builds.

Proposed acceptance gates:

- **Zero footprint collisions** across tested runs.
- Zero instances of three alternating goal/avoid pivots with less than 0.15 m net displacement in the recorded edge case.
- At least 98% completion on reachable, ordinary obstacle scenarios.
- No regression in escape success relative to baseline.
- No false waypoint completions with cross-track error exceeding an agreed tolerance. I would start with 0.20 m for evaluation.
- Open-space median completion time within 10% of baseline.
- Report path length, minimum clearance, pivots per metre, escape count, actual waypoint miss distance and final heading error.

**My first implementation would be 0.30 m commitment, +5° target clearance and −3° goal-command compensation, with guard disabled.** The main regression to watch is exchanging stationary ping-pong for a moving zigzag that crosses the waypoint finish line well away from the intended destination.