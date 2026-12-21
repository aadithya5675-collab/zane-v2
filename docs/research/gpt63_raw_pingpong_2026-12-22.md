## Root cause

The avoider finds a gap, but goal mode immediately takes back control before the rover has driven into it.

1. **`forward_avoid.py:538,566–596`** — `decide()` reports blocked. `turn_angle()` commands the right turn and records `self.turning`. The configured `commit_s: 1.5` **does not apply in angle mode** because lines 597–599 are an `elif`.
2. **`avoid.py:150–169`** — After the turn, the strip is clear. `decide()` returns positive `v`, zero `w`, and `new_turn=0`.
3. **`forward_avoid.py:602–625`** — Those exact conditions enable `goal_step()`. It can issue another pivot and return before publishing any forward motion or reaching line 657, which clears `self.turning`.
4. **`goal.py:86–93,53–64`** — `goal_step()` tries the direct bearing first, then `best_heading()` searches outward in 5° increments, accepting the **first clear heading**. Unlike `avoid.py:138–147`, it does not aim inside the gap.
5. **`goal.py:41–50`, `avoid.py:23–31`** — Clearance is checked at the requested angle, with zero lateral strip margin. The 3 cm pivot margin protects the swept body, not the forward strip.

At your obstacle's axle-relative distance of 0.71–0.87 m, a 3–5° overshoot moves its apparent lateral position by approximately **3.7–7.6 cm**. A point just outside 0.24 m can therefore land well inside the stop strip. The next scan commands another right turn.

The wrong-way guard (`forward_avoid.py:512–530`) is a separate bypass, firing above 90° for 3 s. It uses the same `best_heading()` and needs the same protection. Its log message differs from your reported `goal: turn` messages.

## Three smallest fixes

| Priority | Location | Change and thresholds | How it could fail |
|---|---|---|---|
| **1. Commit after avoidance** | `forward_avoid.py:117,593,512,602` | Record the odometry position when issuing a blocked turn in goal mode. Suppress both goal blocks until **0.15 m of measured displacement**. Keep running `decide()` normally. | Odometry drift can release it early. A short dead end may trigger another avoidance turn before reaching 15 cm. |
| **2. Overshoot-aware heading selection** | `goal.py:62,88` | Require `heading_clear()` at both the candidate angle and **5° farther in its turn direction**. Apply to both direct and fallback bearings. If none qualifies, retain the existing straight fallback at line 93. | A narrow angular opening may reject an otherwise achievable goal turn. The base gap finder remains unchanged. |
| **3. Compensate goal pivots** | `forward_avoid.py:523,619` | Immediately before publishing either goal turn, subtract **4° from its magnitude**, preserving sign. Leave blocked turns at line 587 untouched. | Overshoot may vary with surface, battery or turn magnitude. Under-compensation still clips the edge, while over-compensation can stop short of a gap. |

**If combining fixes 2 and 3**, check the compensated command's expected landing range, nominal target **±1°**, preferably ±2° for tolerance, instead of adding another full 5° margin.

**I'd deploy fix 1 first.** It directly prevents the observed zero-translation loop regardless of overshoot, preserves the existing tight-gap geometry, and keeps obstacle avoidance authoritative. Then add 3 and the adjusted 2.

No changes to `avoid.py`, `half_width`, or global `side_margin` are needed. These are proposed changes based on the code and your measurements, not hardware-tested fixes.