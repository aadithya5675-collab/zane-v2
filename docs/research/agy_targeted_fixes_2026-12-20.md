# Targeted fixes for the route run (agy research, verified) — 2026-12-20

Scope (operator): the base code stays; only targeted fixes / enhancements where needed. Input: the three hesitations
of the AUTO run 04:03 (`docs/ANALYSIS_run_2026-12-20_0403_auto_route.md`). Five agy jobs (shared context
`agy_raw_fix_context.txt`, raw answers `agy_raw_fix_q1..q5_*.md`), checked against the code and bag
`run_20261220_040354`.

## Verified facts behind the fixes

- **A (stall):** `stm_bridge` maps any forward speed > 0 to at least `min_drive_us` = **60 µs**
  (`stm_link.twist_to_cmd`), below the ~80 µs at which the wheels turn. In the run the planner (0.07) and the
  collision monitor (0.05 → 59 µs) slowed it into that band: pulses +41/+79 → creep → stall → escape.
- **C (slow curve):** the STM32 splits the yaw-rate steer around the average effort, so at a 60–85 µs average a
  0.3 rad/s curve puts the inner wheel at 27–60 µs (seen in the bag): an almost-pivot for ~5 s.
- **B (short leg):** the retrace path had a 0.3 m leg from the waypoint-1 turn jog; Douglas-Peucker (10 cm) keeps
  any jog longer than 10 cm.
- **C (wrong pass):** the pass rule looked only at the angle between the legs (≤ 20°); the rover was 49° off the next
  leg. ArduPilot Rover decides pivots on the rover's **actual** heading error (`WP_PIVOT_ANGLE`, exit at ~10°).

## Ranked fixes (smallest, safest first)

| # | Fix | Where | Size | Fixes |
|---|---|---|---|---|
| 1 | **Drive floor:** any non-zero forward command → at least ~95 µs (exact 0 stays a stop). One parameter, `stm_bridge` `min_drive_us` 60 → 95. The monitor can still stop; it can no longer slow it to a crawl (minimum ~0.19 m/s). Like ArduPilot `MOT_THR_MIN`. | stm_bridge param | 1 line | A |
| 2 | **Pass / curve on the worse angle:** use max(corner angle, rover's own heading error to the next leg) for the pass (≤ 20°) / curve / stop-and-pivot decision. | route (goal mode) | ~5 lines | C |
| 3 | **Clean the retrace path:** after Douglas-Peucker drop legs shorter than ~0.6 m (keep the later corner; never drop the final waypoint); cancel a running corner curve when a waypoint is reached. Optional: no breadcrumbs while turning on the spot and for ~0.3 m after. | route 'back' | ~15 lines | B |
| 4 | **No slow curves:** if the speed sent would put the inner wheel under ~85 µs during a 0.3 rad/s curve, drive straight if the strip is clear or pivot instead (and/or cap continuous steer-zone curving at ~2 s, then pivot). | **base avoider** (steer zone) | ~10 lines | C |
| 5 | **Curve band 20–40°** instead of 20–75° (agy q3: curve only up to ~40°, pivot above) — optional tuning, one value. | route param | 1 value | C |

Fix 1 also lifts the inner wheel in curves (the average effort is ≥ 95 µs), which reduces issue C's crawl before
fix 4 is needed; a per-wheel floor would need firmware (write_esc), not proposed.

## Larger enhancements (later, from q5 and earlier research)
- Camera / ToF for low objects and craters (planned hardware); the 2D lidar cannot see under ~25 cm near the rover.
- Feed the STM32 gyro into the EKF (it gets none with `stm:=true`) if the EKF is ever used for navigation.
- Mission as an explicit state machine (excavate → dump → return) once the bucket routines join the route.
- Test matrix on sand before each change: tight-gap pass (4–10 cm), off-heading waypoint entry (> 30°), short-leg
  retrace, wheel block / comms drop.

Not recommended: changing the collision monitor to Slowdown/Limit polygons (q1 option) — fix 1 already removes the
stall without touching the monitor that fixed the 18:14 freeze.
