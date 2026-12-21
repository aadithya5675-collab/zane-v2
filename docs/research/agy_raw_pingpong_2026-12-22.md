# Plan: Eliminating Obstacle Ping-Pong Oscillation in Reactive + Goal-Mode Planner

## Goal Description
Eliminate the 8–11 cycle turn-in-place ping-pong oscillation observed when the skid-steer rover (0.85 × 0.48 m) approaches an obstacle in goal mode, without replacing the existing reactive planner.

The root cause is a classic **coupled-loop chattering** failure:
1. Goal mode picks the nearest-clear heading (0 m side margin, 5° steps), which places the obstacle just outside the 0.48 m strip edge.
2. The STM32 gyro's systematic **3–5° turn overshoot** swings the obstacle back inside the strip (`y ≈ +0.15..+0.24 m`, `0.4–0.56 m` ahead, inside the 0.6 m stop zone).
3. The reactive planner sees the stop zone blocked and turns away 25–30°; the way is now clear, so goal mode immediately turns back toward the goal—repeating indefinitely with zero forward motion.

---

## Research Synthesis & Citations

1. **VFH+ (Ulrich & Borenstein, 1998)** — Replaced VFH's single-threshold binary histogram with **two-threshold hysteresis** ($\tau_{low}, \tau_{high}$) so sectors don't flicker between "blocked" and "free", and added a **cost function** $g(c) = \mu_1 \Delta(c, \text{goal}) + \mu_2 \Delta(c, \text{wheel}) + \mu_3 \Delta(c, \text{prev})$ where the previous-direction term $\mu_3$ penalizes switching away from the current heading.
   - [Wikipedia: Vector Field Histogram](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGb_W2N12vY-BiqEjJIVyxPx1f_glEFUOuLTD0jmsQT5Jd8WIrKWP5_BvACQjg-UOHgtSacY-f6px66LEkuGcpi6u8B1lnyfO0gOf_yvzgluYeZmXaehHnfR81ZAk00v8Yk04isRAo0dcb-)
   - [CMU VFH+ / VFH*](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQH8Dkg7bQjEa2H2l6sFZ1VGAZau-aiiUWu9GHzKCXKboRI-jbX_EGIKQq9MMEWnAV8fB2hsBDJdQXFSAj9NQYJIK0ZBIJ-MARdQw5B7N_PVE7MUKJ3auwTJog0cv5uGrMDaa3jvKw==)

2. **ArduPilot BendyRuler** — Prevents left/right or goal/avoidance chattering using **bearing-change resistance**: `OA_BR_RATIO` requires a new path's clearance margin to beat the current path's margin by a ratio before switching, and `OA_BR_CONT_ANGLE` resists large bearing changes.
   - [ArduPilot BendyRuler Docs](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHyBoUQoij_Gmdl7HhHozGNNN3Ix_NqC9FCjO3anvZ23NeYQh_40mdpdQaRnFlzxw0STwD49WF2fO1HAfCcXQdWgFEJsFgoKTXZrZRpgXpxIYYtUpdPsdZJk24FSgcOExK3K_bdghUBQlOLIU8OaX9h-Q==)
   - [ArduPilot OA Parameters](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFkyy8bOj3rIYDrJAaYg2nTVjM6fS24EvrbuNBmdORzpfCuk_d9Mt49ENOHUx7r8Rmx4_boXymwiaxDEBzI4tsQNdnuP7_tewAEf-9KKy3P3IiLa4vanT-b7NPj9QAtkJOgJEpyFiq3UXRP1u9gUbRIpbaDYOy_)

3. **Bug Algorithms (Bug2 / TangentBug)** — Avoid premature return-to-goal oscillations via a **strict leave condition**: TangentBug tracks $d_{\text{followed}}$ (closest distance to goal seen along the boundary) and only leaves boundary-following when $d_{\text{reach}} < d_{\text{followed}}$ (a strictly better path opens).
   - [Caltech: TangentBug](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE3-lCtqp-7Kj_c2JKSovESTrCuEHqA23Ptk1aTQfeIXFqQCe2vMtZ-XhtyfQmlcLySbFdCe0ua94arJ7uK5XHxRbPucBdyTjd7X0KgwduUkGd4X2nrIgCjvp5u1kEVqQPQyVX8lIojy0UNqxqvGrGQN1B4TxptGCmkM74=)
   - [AutomaticAddison: Bug2](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQH9HKIfFgldNMppS0R1imKnapw8W8JMqXXUNdw68Cn8lT5kgAPX-9rlUgt283bbOLnj2mCAgIner5r18oFc2BJmjblORLzE3ag-F_hto3btWgZW-ZHW8AewpHWPQ5ufj9OdybCH_XfmzZNNUHZjR4hkGy7LKiRvnh-laFDjnCQm)

4. **Follow-the-Gap (FTG) Commitment & Hysteresis** — Standard FTG recalculates at sensor rate and chatters between competing gaps. Adding **tactical commitment** (holding the chosen gap for a minimum time/distance) and **hysteresis** (new gap must beat current gap by a margin) eliminates zigzagging.
   - [arXiv: Follow-the-Gap Commitment](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE_NC73_ckcrKLpU9vv9qqEEJ4ec5FCY5k-Su7ePiwJSEccKojG9ng6q8J6nz3loVjmDfRXOeQ0c_vnyWUV_lfswrF-8exxqAZeO8jIh151aYlQ61PJYYsQUA==)

5. **ROS 2 Nav2 (`progress_checker` & `OscillationCritic`)** — Nav2's `SimpleProgressChecker` flags failure if the robot does not displace by `required_movement_radius` (e.g., `0.5 m`) within `movement_time_allowance` (e.g., `10.0 s`). DWB's `OscillationCritic` penalizes reversing recent motion until `oscillation_reset_dist` / `oscillation_reset_angle` is exceeded.
   - [Nav2 Progress Checker](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEAb7QwUh9Hg2DeEn_gcjNuXtYeoW5pCCzV_4otAgLP_U0Th1nnpithXdHVw05IqtjmZf9_78B5pfFekd4GBDJd3g2L6SB1-JVsrPfpl5PK1UH8Fhs9N2U8JgnUY9HhVrx2KWke9KN5O8fQQ-OIlYMSvepHOOGSHJeDST7XobBLD0xD6rH3cGBuM_UWGpp-0S7747RKojWnyLcEGTOHLbwqo-c_9WhRs5dDoclmgSuAtS3IW1uE1jvfN94Ju2TavAuBk47SzhekEojDPgZANFjn1avWSKZ_PqghOg==)
   - [Nav2 DWB OscillationCritic](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGGV573aOsz8BTKYzkm6Ltpk7NdXbcgDvUR2TcOEawYvgnJceuZcnf0SFwkj1Qr38B4668DuTECI6gJlz4DmvfH1l6wvSWPVN-xtSIhcc6WuefWklPCjc8X4lS9Oap5xkPatDQxVxyd_4cFT74TxkGHVgJpx-cQOjqHqJJpNm48K9CQ0nZyGxoR313uYJC61zXO0lX3bZkBZXUANnpMaOOW8-XzeVzBtl6QjkX3s_Qlw95AqNWw-II8PaJZm1gjFj6nReqwtpD7)

6. **Systematic Turn Overshoot Compensation (Skid-Steer + Gyro)** — Skid-steer inertia and sand/terrain slip cause coasting past the setpoint. Standard fixes: **anticipatory stop threshold** (cut drive when $|\theta_{\text{err}}| \le \Delta\theta_{\text{bias}}$, e.g. `4°`), **PD damping** ($K_d \cdot \omega_z$), or **command pre-subtraction** on the high-level planner.
   - [MDPI: Skid-Steer Gyro Control](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGJ30o4FEhNJqxWvNDZs92f6idvRVM87mRUOpMZfnDLwgJxpHlldyCk5ztDgbmOMUze6T2MEalxW9cJXqd1uPcTdTkYgXa-fdb64I2NU8DXiAs_DxyPk9v7IdROO4BW)

---

## Proposed Changes (3 Minimal Changes)

No new planner is needed. These three minimal changes directly break the ping-pong loop:

### 1. Asymmetric Clearance Hysteresis in Goal-Mode Heading Search
- **Where**: Goal mode's "nearest clear heading" search (5° outward steps).
- **Change**: Keep `0 m` side margin for the **reactive forward/steer strip** (preserving tight-gap passability), but when **goal mode** evaluates candidate headings for an on-the-spot turn, require an extra **hysteresis margin** of `+0.10 m` per side (strip width `0.68 m` instead of `0.48 m`) **and** `+5°` angular buffer past the first clear 5° step.
- **Why**: Prevents goal mode from picking a knife-edge heading where a 3–5° overshoot immediately puts the obstacle back into the `0.6 m` stop zone.

### 2. Systematic Turn-Overshoot Compensation
- **Where**: Turn-by-angle command interface (Pi 5 planner → STM32, or STM32 turn controller).
- **Change**: Compensate the known `3–5°` overshoot by subtracting a fixed `4.0°` bias from any turn command with $|\Delta\theta| > 8^\circ$:
  $$\Delta\theta_{\text{cmd}} = \Delta\theta_{\text{desired}} - \operatorname{sign}(\Delta\theta_{\text{desired}}) \cdot 4.0^\circ$$
  (For $|\Delta\theta| \le 8^\circ$, scale linearly: `0.5 * delta`, or implement an anticipatory stop at $|\text{error}| \le 4.0^\circ$ inside the STM32 loop.)
- **Why**: Asking for `+25°` will land at `~25°` instead of `+29°`, eliminating the physical overshoot that triggers the stop zone.

### 3. "Commit Until Progress" Oscillation Guard
- **Where**: Top-level state/arbitration between reactive stop-turn and goal-mode turn.
- **Change**: Track consecutive on-the-spot turns without forward progress:
  - Define **forward progress** as `>= 1.5 s` of continuous forward motion (or `>= 0.4 m` estimated travel).
  - If the rover performs **3 consecutive on-the-spot turns** without achieving forward progress, **latch a commitment**:
    1. Suppress goal-mode on-the-spot turns for **`3.0 s`** (or until `>= 1.5 s` of forward motion completes).
    2. During this window, allow only the reactive planner's forward/curve-away motion (with heading hold).
- **Why**: Even if an edge case still triggers a turn-away, the rover is forced to **drive forward past the obstacle** before goal mode is allowed to turn back toward the goal.

---

## Verification Plan
- **Dry-run / Simulation**: Replay the two failed lidar logs (or a synthetic obstacle at `y = +0.20 m, x = 0.50 m`) and verify that:
  1. Goal mode selects a heading at least `0.10 m` + `5°` clear of the obstacle edge.
  2. Turn commands land within `±1.5°` of target after `4.0°` compensation.
  3. After at most 3 turns, goal-mode turn-backs are suppressed for `3.0 s` while the rover drives forward.
- **Sand Arena Test**: Re-run the two waypoint legs that previously produced 8–11 ping-pong cycles; confirm the rover clears the obstacle in `<= 2` turns and makes forward progress.
