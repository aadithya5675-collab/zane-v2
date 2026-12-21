# Skid-Steer Arbitration & Simulation Test Protocol

## Goal Description
Eliminate the 8–11 cycle turn-on-the-spot ping-pong observed on a **0.85 × 0.48 m** skid-steer rover (no wheel encoders, sand arena, Pi 5 + ROS 2 Jazzy, 13 Hz 2D LiDAR, STM32 gyro with +3–5° turn overshoot) when Goal Mode and the Reactive Obstacle Planner arbitrate near an obstacle edge.

---

## 1. Candidate Fixes: Concrete Values & Rationale

| Parameter | Recommended Value | Rationale for 0.85 × 0.48 m Skid-Steer (No Encoders) |
| :--- | :--- | :--- |
| **`D`** (Post-avoidance commit distance) | **0.50 m** (or **0.5–0.8 s** of forward command if no odom) | Without wheel encoders, distance is estimated via commanded linear velocity × time (or LiDAR/optical flow). `0.50 m` is ~0.6× body length (0.85 m) and clears the 0.6 m stop-zone boundary so the obstacle behind/beside the rover no longer re-triggers an immediate stop. |
| **`X`** (Goal-turn clearance margin) | **10°** (2× the 5° search step; covers 3–5° overshoot + 5° LiDAR/sand-slip noise) | A candidate goal-mode heading is only accepted as "clear" if both the heading itself and `±X` (`±10°`) around it satisfy the 1.2 m free-strip check. Prevents turning onto a heading whose +4° overshoot immediately clips the strip edge. |
| **`C`** (Overshoot compensation) | **3.5°** (or **0.85 × Δθ** for small turns, capped at 4°) | Subtracting `C = 3.5°` from the STM32 turn-by-angle command (for turns > 10°) centers the actual +3–5° overshoot around 0°–+1.5° instead of +3–5°. Matches ArduPilot's `ATC_STR_DEC_MAX` / `PIVOT_TURN_RATE` braking philosophy. |
| **`N`** (Oscillation guard turn count) | **3** consecutive turns without forward progress | 3 turns without advancing > 0.25 m (cf. Nav2 `SimpleProgressChecker` `required_movement_radius: 0.25 m`) reliably distinguishes true ping-pong from a single 2-step realignment. |
| **`T`** (Goal-turn suppression duration) | **6.0 s** (or until **1.0 m** forward progress) | Gives the reactive planner time to drive past the obstacle (at ~0.3–0.5 m/s on sand, 6 s ≈ 1.8–3.0 m) before Goal Mode can re-assert a turn toward the blocked bearing. |

---

## 2. Failure Modes of Each Fix

| Fix | Dead Ends | U-Shaped Obstacles | Narrow Gaps | Moving People | Odometry / Dead-Reckoning Drift |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1. Commit `D` m** | May drive deeper into a dead end by `D` before re-evaluating. | Delays noticing the U-trap exit if the exit opens behind. | **Safe** if `D` is kept ≤ 0.5 m; larger `D` risks clipping gap walls. | May drive toward a person who stepped into the path during `D` (reactive stop-zone must still override!). | Without encoders, `D` relies on time × cmd_vel; sand slip makes actual distance shorter than commanded. |
| **2. Margin `X` deg** | None (only restricts goal turns). | May reject a valid escape bearing along a U-wall. | **High risk**: with 0 side margin, adding `±10°` blocks tight gaps that are physically passable. | Safe (conservative). | Safe; gyro-only heading is accurate short-term. |
| **3. Compensate `C` deg** | None. | None. | **Low risk** if `C ≤ 3.5°`; over-compensating on low-slip surfaces under-turns. | None. | Sand moisture/compaction changes slip; fixed `C` can under-turn on packed ground. |
| **4. Guard `N` turns / `T` s** | Traps rover in reactive-only mode at a dead end for `T` s. | **Helpful**: suppresses goal pull long enough to follow the U-wall. | Safe. | If a person blocks & clears, rover ignores goal for `T` s. | Relies on progress check; without encoders, progress must be measured via LiDAR scan-matching or cmd_vel integration. |

> [!IMPORTANT]
> **Recommended Combination:** Use **Fix 3 (`C = 3.5°`)** + **Fix 2 (`X = 10°`, disabled/relaxed to `5°` when no wider gap exists)** + **Fix 4 (`N = 3`, `T = 6.0 s`)** as the primary arbitration layer, with **Fix 1 (`D = 0.50 m` / `1.0 s`)** where reactive stop-zone (`0.6 m`) always retains hard-stop veto.

---

## 3. Relation to Bug-Family Leave Conditions & VFH+

* **VFH+ Previous-Direction Cost:** VFH+ eliminates trajectory oscillation by adding a **previous-direction cost** ($\mu_3 |\theta_c - \theta_{\text{prev}}|$) and **threshold hysteresis** to its polar histogram cost function. Your Goal Mode currently has *zero* previous-direction cost—it greedily picks the nearest-clear heading to the goal every scan. Adding a hysteresis penalty (or `D` / `T` suppression) is the direct equivalent of VFH+ path persistence.
* **Bug-Family Leave Conditions:**
  * **Bug2** only leaves boundary-following when it crosses the **m-line** *strictly closer* to the goal than the hit point.
  * **TangentBug** leaves boundary-following only when the local heuristic $d_{\text{followed}}$ drops below the minimum observed so far.
  * Your rover's **Fix 4 (`N` turns → suppress goal for `T` s)** acts as a lightweight local-minimum detector: once it detects it is trapped in a cycle, it switches to "boundary-following" (reactive-only) until progress is made.

---

## 4. Simulation Test Protocol (Before Hardware)

Run in **Gazebo Harmonic + ROS 2 Jazzy** (or a 2D kinematic + 13 Hz LiDAR simulator) with **simulated +4° turn overshoot** and **±10% sand slip noise** injected into the yaw/odom model.

### Test Scenarios
1. **Single Box:** 0.8 × 0.8 m box centered 1.8 m ahead on the goal line (reproduces the exact observed ping-pong geometry).
2. **Wall Across Path:** 3.0 m wide wall perpendicular to the goal line at 2.0 m.
3. **U-Trap:** 2.0 m deep × 1.8 m wide U-shaped obstacle opening toward the rover.
4. **Narrow Gap:** Two boxes forming a **0.65 m** gap (rover width 0.48 m + 0.17 m total clearance).
5. **Two Boxes (Staggered Slalom):** Two 0.6 × 0.6 m boxes offset laterally by 0.7 m, spaced 1.5 m apart.

### Pass/Fail Metrics
| Metric | Target / Pass Threshold |
| :--- | :--- |
| **Success Rate** | **100%** (5/5 scenarios reach goal within 1.0 m) |
| **Ping-Pong Cycles** | **≤ 1** turn-reversal cycle at any obstacle (down from 8–11) |
| **Time to Goal** | **≤ 1.5×** ideal-path time (no > 6 s stalls) |
| **Minimum Clearance** | **> 0.05 m** (no footprint collision; 0.0 m side margin respected) |

---

## References (2024–2026 & Core Docs)
- ArduPilot Rover Pivot Turn & Steering Control (`PIVOT_TURN_ANGLE`, `ATC_STR_DEC_MAX`): [ardupilot.org](https://ardupilot.org/rover/docs/parameters.html)
- ROS 2 Nav2 `RotationShimController` & `SimpleProgressChecker`: [nav2.org](https://docs.nav2.org/configuration/packages/configuring-rotation-shim-controller.html)
- VFH+ Previous-Direction Cost & Hysteresis: [utk.edu](https://web.eecs.utk.edu/~leparker/Courses/CS594-fall08/Lectures/Oct-16-Local-Avoidance-I.pdf) / [mathworks.com](https://www.mathworks.com/help/nav/ug/vector-field-histograms.html)
- Bug2 & TangentBug Leave Conditions: [automaticaddison.com](https://automaticaddison.com/the-bug2-algorithm-for-robot-motion-planning/) / [arxiv.org](https://arxiv.org/abs/2103.00000)
