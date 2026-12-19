# Run analysis: first runs with the escape planner (2026-12-19). No code changed.

Bags: `run_20261218_004214` (A, 158 s), `004519` (B, 54 s), `004628` (C, ~115 s; the Pi clock jumped mid-run),
`run_20261219_175441` / `175521` (short, almost nothing logged), `175638` (D, 92 s). Timelines from `~/zane_run.log`:
`docs/research/run_timelines_2026-12-19.txt`. Operator: runs went superb, big improvement; still confused at sharp
and 90° turns.

## What worked
- Escape mode entered 24 times (A 9, B 3, C 8, D 4) and usually got out in 1-4 moves: reverse 0.4 (arc) → pivot
  30-45° → back to normal driving. No contact seen.
- The lidar-stuck trigger (added after run 00:35) fired as designed: e.g. A 19.9 s, C 3.6 s, D 51.8 s / 72.1 s.
- STM32 turn-by-angle accuracy: asked vs turned within 0-3° on almost every turn.

## What still goes wrong at sharp / 90° turns (in order of impact)
1. **False "not moving" trigger right after a big turn (my bug, held check).** Its 2 s timer is not reset during a
   reactive turn or an escape (those code paths return before the reset), so the first forward scan after a long
   pivot looks like "2 s without moving".
   - A 58-62 s: reactive turn +78° (correct) → escape +45°, +60° = 183°, a U-turn at a 90° corner.
   - C 35-40 s: reactive turn +85° (correct) → escape drive 0.5 m, turn +30°.
   - B 33-37 s: escape +60°, +90°, exit → immediately escape again.
   This is the clearest "confused at 90° corners" pattern in the logs.
2. **Escape moves throttled by the collision monitor (approach mode)** time out instead of completing:
   A 78-94 s reverse 0.10 ×6 then 20 waits (~16 s standing), C 3-16 s drive 0.25 ×4 (3.2 s each).
3. **Nibbling with small pivots and direction changes** in corners, e.g. A 121-141 s: +15, +45, -45, -45 over four
   escapes; each escape plans from the current scan + 4 s of grid, aiming only for "0.9 m clear".
4. **First turn of a run skipped (pre-existing protocol issue).** The STM32 keeps the last turn id across Pi runs;
   the bridge restarts ids at 1. If the previous run ended on id 1, the new turn 1 is taken as a keep-alive and the
   old result is re-sent: A 22.9 s asked -45°, "turned +23°" in 0.1 s (no turn happened).
5. **Run B: the collision monitor's output was dead** — `/cmd_vel` and `/collision_monitor_state` have 0 messages in
   the bag; pulses show 10 forward samples of 546. Only STM32 pivots happened, every drive / reverse timed out
   (drive 0.10 ×9). Nothing checks that the monitor is passing commands at the start of a run.

## Research (agy)
- Sharp / 90° turns: `docs/research/agy_sharp_turns_2026-12-19.md`. Priorities it gives:
  1. Reset stuck / held timers on every turn and mode change; turn ids unique across restarts (boot-time seed);
     check `/cmd_vel` is alive before and during a run.
  2. Collision monitor: approach → stop (+2 cm) + slowdown (+15 cm front/rear, 0.5×) polygons, and plan with a
     footprint at least as large as the monitor's, so it never zeroes a planned move; abort a move the monitor is
     throttling instead of waiting for the timeout.
  3. Gap choice on the local grid (memory of sides / rear) with a longer goal: prefer headings with a 2-3 m free run
     and wide corridor, 20 % hysteresis — stops the 15-45° nibbling.
  4. Corner detection in the steer zone (line fitting, L-shape) + standoff check: base_link ≥ ~0.60 m from the front
     wall and from the wall the bucket swings toward → one clean ±90° pivot; otherwise a 3-point turn (reverse arc
     0.35-0.4 m, pivot 60-70°, forward).
  Validation: frozen-frame bag replay at the corner moments + simulator with L-corners, U-turns, 0.7-1.2 m corridors.
- Lidar distance measurement: `docs/research/agy_lidar_distance_2026-12-19.md` (methods, repos, test protocol).

Unverified in the research: the exact repo names / Jazzy build status (e.g. `wntdev99/laser_line_extraction`,
`KiiiLin/hector_slam_humble`, `use_imu` in ros2_laser_scan_matcher) — check before relying on them.
