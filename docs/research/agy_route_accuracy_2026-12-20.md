# Route accuracy: what to improve next (agy research, verified) — 2026-12-20

Question (operator): the arena route run worked (5.8 m, 90° right, 4 m, hold 5 s, retrace back); can heading and
position errors be reduced further? Four agy jobs (raw reports: `agy_raw_route_q1..q4_*.md`), checked against bag
`run_20261220_032234` and the firmware.

## Baseline (run 03:22)

| Measure | Value |
|---|---|
| Path / time | 23.7 m in 100 s, 13 pivots |
| End vs start | 0.25 m (−0.17, +0.18), heading +1° (yalio, after the final align) |
| yalio vs gyro heading | 6.7° apart after the run (which one is right is not known yet) |
| Closest live lidar point | 4 cm; no scan under 3 cm |
| Forward creep at pivots | 3 goal turns from cruise: ~34 cm each; turns after slowing: 4–15 cm |

## Corrections to the agy reports

- **"Pivot-centre / ICR offset of ~35 cm" (agy rank 1 in q3 and q4): wrong premise.** A least-squares fit over the 12
  pivots of run 03:22 puts the turn centre at the lidar (x +0.04, y +0.05 m). The displacement is forward in every
  pivot, whatever the turn direction: the rover coasts forward when a turn on the spot is started straight from
  cruise speed (34 cm after 0.45 m/s cruise, 4–15 cm after the last-metre slowdown).
- **"Add standstill gyro bias re-zeroing on the STM32" (q1 rank 1): already in the firmware**
  (`firmware/stm32_esc/src/main.cpp`, `parked` → `bias += 0.005 * g`). A warm-up before runs and a temperature model
  are not done.
- **EKF config in q1 (yalio pose + gyro vyaw):** our EKF gets no gyro at all with `stm:=true` (nothing publishes
  `/imu/data`); route mode uses yalio's pose directly, so the EKF is not in the loop.

## Options, ranked (gain vs effort; my ranking after the checks)

1. **Stop before goal turns** — when goal mode asks for a turn on the spot while driving fast, brake to standstill
   first (e.g. hold stop until the pulses show < 80 µs for 0.3 s), then turn. Removes the ~34 cm coast per
   cruise-speed turn (3 in run 03:22). Small change in forward_avoid. *Verified cause in the bag.*
2. **Find out which heading is right (6.7° gap)** — one test: 4 × 360° turn-by-angle on the floor against a tape
   mark, record; compare the STM32 gyro and yalio with the real end heading. Then: gyro scale factor in firmware
   (q1 rank 3), or trust/fuse accordingly. Test only, no code first.
3. **Straight-line following without small yaw rates** (q2, q4) — the STM32 holds a heading well but not small rates.
   Replace the gentle `w ≤ 0.15` goal steering with heading corrections: when the cross-track / bearing error exceeds
   ~4–5°, a short correction at a rate the STM32 tracks (≥ 0.35 rad/s) or a small turn-by-angle at low speed, then
   heading hold again. (A proper "set heading" command on the STM32 would be cleaner but needs a firmware change and
   reflash.) Medium effort.
4. **Snap to the start scan on return** (q3 rank 2) — store the lidar scan at the start (interior obstacles only,
   within ~4 m; walls are not allowed for localization), and when back within ~0.8 m of the start, align the live
   scan to it (2D ICP, ≥ 15 matched points, else skip) and correct the final approach. Could take the 25 cm end error
   to a few cm **only if obstacles are visible near the start**. Medium effort; needs the no-walls masking.
5. **Speed** (q4) — braking profile instead of the fixed last-metre min speed, and arc turns for corners ≤ 75°
   instead of stop-pivot-go; target ~70 s for the same route. Later, after accuracy.

Not recommended now: pose-graph loop closure / slam_toolbox on wall-masked scans (q3 rank 4): sparse arena, risk of
pose jumps, high effort for a 24 m route.
