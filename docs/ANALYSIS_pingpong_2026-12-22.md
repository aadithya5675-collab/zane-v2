# Goal / avoid ping-pong — runs 2026-12-21 23:55 (with fixes 1-4) and 2026-12-22 00:06 (without) — analysis + plan

Both runs: route `5.5,0;5.5,-4.5,5;back`, memory on, new lidar calibration (yaw −33.4°). Bags
`bags/run_20261221_235547`, `bags/run_20261222_000628`; logs `bags/auto_run_*.log.gz`. Research: agy (web) and
GPT-6.3 Astra (read our code) independently — raw answers `docs/research/*pingpong_2026-12-22*`.

## What happened
- **With fixes (23:55), 12–30 s, first obstacle:** 11 cycles of `blocked: turn −25…−40°` ↔ `goal: turn +23…+35°`,
  all turns on the spot, no forward motion; operator stopped it.
- **Without fixes (00:06), 76–93 s, way back:** the same loop, 8 cycles (+ the old stall → escape at 33.8 s).
- At each `blocked` the live lidar has 5–19 points in the stop zone: the obstacle 0.4–0.56 m past the bumper at
  y +0.15…+0.24 (just inside the strip edge, half width 0.24, side margin 0).
- **Turn overshoot:** 133 turns over three runs, mean **+3.4°** (sd 3.1°): +3.1° (≤ 30°), +3.7° (30–60°), +4.0° (> 60°).

## Why (verified in the code)
1. The avoider turns away (`forward_avoid.py` angle-mode blocked turn). Its `commit_s` rule is **continuous mode only**
   (`elif` at line ~597, yaml "continuous mode only"); the rover runs `turn_mode: angle`, so nothing commits.
2. Next scan the strip is clear → `decide()` says forward → goal mode runs (`goal_step`) **before any forward motion**.
3. `goal.best_heading` returns the **first** clear heading nearest the goal — the edge of the gap (unlike
   `avoid.turn_angle`, which aims into the gap), checked at zero side margin.
4. The +3–5° overshoot moves the obstacle 4–8 cm sideways at 0.7–0.9 m → inside the strip → blocked → repeat.

## Plan (agy and GPT-6.3 agree; goal mode only, base avoider unchanged)
| # | Fix | Where | Threshold |
|---|---|---|---|
| 1 | **Commit after an avoid turn:** after a blocked turn in goal mode, no goal turns (and no wrong-way guard) until the rover has driven ≥ 0.15–0.4 m (yalio) — it drives into the gap the avoider chose | forward_avoid goal blocks | 0.3 m |
| 2 | **Margin on goal turn targets:** a goal / detour heading counts only if it is also clear 5° further in its turn direction (covers the overshoot scatter) | goal.best_heading / goal_step | +5° |
| 3 | **Overshoot compensation for goal turns:** ask 3° less (sign kept) for goal / align turns > 8° | before publishing goal turns | 3° |
Optional (agy): an oscillation guard — 3 on-the-spot turns without ≥ 0.4 m progress → no goal turns for 3 s. Fix 1
already covers the observed loop; add only if it is not enough.
