Here is a research-backed synthesis of what reliable 2025–2026 university lunar/planetary excavation teams (e.g., NASA Lunabotics) do for autonomous navigation without walls or markers, followed by the **5 highest-leverage enhancements** for your exact stack.

---

### Part 1: 2025–2026 Competition Practices (No Walls, No Markers)

1. **Localization Without Walls or Markers**
   - **Rule context:** NASA Lunabotics explicitly prohibits using arena walls for mapping, navigation, or collision avoidance, as well as GPS or external markers ([Lunabotics Guidebook / Rules](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFaiwgX8ca6Pw0Vliv-GyvXbdBN3lxPoE81bAjvIHZJ1cNWIoqI8lwEqJNUV-ufM-xmzoUpxzGoqy_TQQ5hw-bXXudto7nVQ2L6PXnXCRi0sn0aiuOyb6wWNmRdeVffjxmtz-zmtJvovXwQglk1qCq5pXX5jKjwLspA8oJsiTk-LEJJxuMGeV3z_vUnIjpux2tov9q6lkOFcuBtlReJvPvV8R7jRNRmqIO37Gu0jN1MOOaKxEITZULPR2_rZu8YZYTo4SaZv2zvQg==), [NASA Lunabotics](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQF20Z63_6gT_fosu2UnG8ABBV7QAJJ6tQ5UuJdWNqSiOEh7RbdwSumgshe4C1FF786554FuZF4KvJj32gWdExU03RFkKaV91B_JEYIOx1JbNFGKp9DAqWhKwouKxTjNoDHyvO54S_-rvflMs0yQqami1WWKxKNoWpWbVgh4c5KuwNqqDCpx72vyNE-GC6IbtBbHy8gfpiDvzUf43eFTAQ==)).
   - **What reliable teams do:** On loose regolith/sand, skid-steer wheel slip regularly exceeds 50–90%, making wheel odometry unreliable ([Skid-Steer Regolith Odometry](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFiy8m2XvCH0T_EIx6phOq_KnZPVFmbQsgRD1fXBkXY6RmxdPpmtBXtAZMBVmRdOnc_lAfxLVTbNEco0rEbIml1gdAia_G9eT4lYQHfsbMQQXDqqZJYwhSbRclaiKl3dRXut4U5642_ZNDj_NlJQi0bWqzh_JRZeX9nfarbUZ_VsrEY0Syht6aXVI30kFY0Itqb3pM=)). Teams bypass wheel odometry and fuse **LiDAR scan-matching / SLAM** (e.g., `laser_scan_matcher`, Cartographer, or 3D LIO) with **IMU yaw-rate** in an EKF (`robot_localization`) so that angular drift is bounded by the gyro while linear displacement comes from terrain/boulder features ([UNH Lunabotics ROS 2 Stack](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHqnRSsw5uNLqbaUlG1lFhTEdEJ0UMvZ_QLPf3oG6_FXd8KUnkR_cIj3b_tc4fsXQGXdFfEn8EfeSusYTE4gmT5t3hbnEcFsRy3h4cVpk2urt3Cp99RrBSr5G7EoHlXrpg3), [Loose-Terrain EKF Fusion](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFe9LAj2UM_04BwkA37V8BHRhAv26lwRWlCgtNIfwDYmLtJ5uhGCxs6hsuwDq9eJAXpWmM9W4qwdxz9YkOrl-5GFFmU5tARlbBIF8g69zwWi_1WI6TPgadFl0qHKE5l7wlwD1N9mOM2vKf633MVhyzTQ7hsXgjN)).

2. **Obstacle & Crater Handling (2D LiDAR + Cameras)**
   - **The 2D LiDAR blind spot:** A horizontal 2D LiDAR at ~27 cm height sees boulders (30–40 cm) well, but completely misses **craters** (40–50 cm depressions) and low rocks near the chassis ([Lunabotics Obstacles & Craters](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQElRh4vOsW1zO8FPJd0AphIFGFxiecnFvRJ-OSX87Hewojc8VV7sGvEwsISKEp9zCcJFx4WJ9K4-ZvCPJ38Dza-2aoUOjFEU_ghyexrJS3zxvtvOLLJFZOL7WXB5kALl6sxtzgaDLhfFMGIedZ0j4Mc6flokfPF1VqN1UYFna_Cz8WCFwpgaandkZPhd8avzeOrUtqjfmr3uwp8EuXFZ9JlufT3GBfZKKCZSR4ByHfTIAaUjd79-EW1tmc1o62aXXgkQKgaqV1f8Q==)).
   - **What reliable teams do:** Teams pair 2D LiDAR with either a **tilted/downward-angled depth camera** or **monocular/stereo vision** to detect negative-z elevation changes (crater drop-offs) and low rocks, projecting both into a unified local costmap/elevation map ([UNH Lunabotics](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHqnRSsw5uNLqbaUlG1lFhTEdEJ0UMvZ_QLPf3oG6_FXd8KUnkR_cIj3b_tc4fsXQGXdFfEn8EfeSusYTE4gmT5t3hbnEcFsRy3h4cVpk2urt3Cp99RrBSr5G7EoHlXrpg3)).

3. **Route Structure (`Excavation -> Dump -> Return`)**
   - **What reliable teams do:** Mission phases are modeled as an explicit **Behavior Tree or State Machine** (`NAV_TO_EXCAVATION -> EXCAVATION -> NAV_TO_DUMP -> DUMP -> RETURN`) rather than a single monolithic path ([Lunabotics State Machine](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGWJ0NbbuEmg2C3jejTBBMPRe5ClBdyhRcSPBKihhJYulQfrjuALrsHQq8ptq7tFJW0gMNSxe8hLWpkLPV9aPMCBBHbAhZmDlcf5iUtoBgu3iMKgfmzhLV30mLkjIGr_6BUhos-YkB0akVJ1b5G300GF5YUUt9mVxDVa5oDgdQ7xmXLud6GhUqLKB61mN5-bd43aVPYGvBvAXECnxsLWQ==), [Autonomous Excavation Loop](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFkxxbubVoAELPINajH2O-CwteiRFmKd9VmBG3247cpb4nvnaw03EGaUVZrYX2W4VhmE-DnzWON9MtmOwPQMKdzvxaXEuEVT31T1f4YzUo71MfzCnUt1JEuS1crA5RwHWhfvUXXABbojmQ=)). Return legs use **known-clear corridors** (or pruned/smoothed breadcrumbs) with conservative acceleration limits so the loaded rover doesn't dig in or tip.

4. **Fail-Safes**
   - **What reliable teams do:**
     - **Comms/Heartbeat Watchdog:** Soft-stop within 500 ms–1 s of link loss.
     - **Stall / Slip / Current-Limit Recovery:** Detect motor stall or zero-progress and execute a bounded back-off + lift/clear routine ([Lunabotics Fail-Safes](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE5IHhc5KwV8vDI9t1XTFiRJbUDDaTIMF0v3816u-GEASEwn2p_obe0t9wh9Rby2E5j02-1ADCcYYMCqQfotYBfVp7qSRXygEVp6MZF0Jahjg534QY_cXK0FfJ5GlAJbRB-NWm2Vug5y2MLemm9VaqBk8nuhqy5U4lMSlTr233-SEGW1QpZ8n_rfz7g3r3pM8uJYYCZ7j0lwO-otOOdgKBLgYSe3VsOm6X6N98js-fHYw-E2pWmzxKkIRQ3YpgnExvy8BJyOBFmAQ==)).
     - **Boundary/Proximity Override:** Hard interrupt if an unmapped obstacle or wall is approached.

5. **Test Protocols**
   - **What reliable teams do:**
     - **SIL/Gazebo parity:** Run the exact ROS 2 stack against randomized boulder/crater worlds before touching hardware ([UNH](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHqnRSsw5uNLqbaUlG1lFhTEdEJ0UMvZ_QLPf3oG6_FXd8KUnkR_cIj3b_tc4fsXQGXdFfEn8EfeSusYTE4gmT5t3hbnEcFsRy3h4cVpk2urt3Cp99RrBSr5G7EoHlXrpg3), [NASA RSIM](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFYANlzo00zKPmL8RqrEOirUczSSSH09tgz7KmOv4Pzumk-M2QGRU9b3zaJaKepn4WW9xgxhdF0-ZuaJ1ZJQH6BHmzeulEqev4XedIEwwovEK-ALPUpQP4fDg==)).
     - **Fault-injection matrix:** Intentionally drop Wi-Fi mid-run, block wheels to verify stall/no-progress recovery, and force off-path obstacle approaches.

---

### Part 2: Top 5 Enhancements for Your System

These 5 targeted enhancements directly address your hardware constraints (80 µs ESC deadzone, 27 cm 2D lidar, loose sand, no encoders) and resolve hesitations **A**, **B**, and **C**:

#### 1. Actuator-Aware Velocity Floor & Deadzone Compensation (Fixes Hesitation A & C)
* **Why:** In Hesitation A, `forward_avoid` commanded `0.07` and `collision_monitor` scaled it down further, pushing motor pulses below the **80 µs** wheel-motion threshold and causing a stall -> false "not moving" escape. In Hesitation C, curving at `0.3 rad/s` at very low linear speed dropped the inner wheel to `27–60 µs` (nearly pivoting for 5 s).
* **Concrete Fix:**
  - Add a **post-`collision_monitor` drive-floor / deadzone mapper** right before the STM32 bridge:
    - If `cmd_vel` is non-zero, enforce a minimum wheel pulse of **~85–90 µs** (above the 80 µs stall threshold) or **quantize** slow/tight-clearance commands into short, crisp pulses rather than continuous sub-80 µs creep.
    - Couple `forward_avoid`'s curve rate to linear speed: if `v_linear` drops below `0.15 m/s` (where `0.3 rad/s` starves the inner wheel), **switch from curving to a clean `turn-on-the-spot` (STM32 turn-by-angle)** instead of dragging the inner wheel at 27–60 µs.

#### 2. Heading-Aware Waypoint Cornering & Minimum Leg Length (Fixes Hesitation B & C)
* **Why:** In Hesitation B, a `0.3 m` breadcrumb leg caused a corner curve to overlap the next waypoint, triggering a `114°` pivot mid-curve. In Hesitation C, a waypoint was passed without stopping because the *leg-to-leg* angle was `<= 20°`, even though the *rover's actual heading* was `49°` off the next leg.
* **Concrete Fix:**
  - **Minimum leg length filter on `back` retrace:** After Douglas-Peucker (10 cm), merge or drop any segment shorter than **0.5–0.6 m** (comparable to the rover's 0.85 m length + 5–30 cm coast) so corner curves never straddle two waypoints.
  - **Check rover-to-leg heading, not just leg-to-leg:** Only allow "pass without stopping" (`<= 20°`) when **both** the leg-to-leg angle **and** `|rover_yaw - next_leg_yaw| <= 20°`. If the rover is `49°` off, stop and pivot cleanly before starting the next leg.
  - **Cancel active corner curves** immediately when a waypoint is reached/passed so leftover curve state cannot bleed into a pivot.

#### 3. Fused `yalio` PL-ICP + MPU6050 Gyro EKF (`robot_localization`)
* **Why:** `yalio` PL-ICP alone can lose lock or jitter during fast pivots or sparse-feature sand stretches, and your MPU6050 already tracks yaw well.
* **Concrete Fix:** Run `robot_localization` (`ekf_node`) fusing `yalio` `(x, y)` pose with MPU6050 `yaw_rate` (and `yaw` when `yalio` covariance spikes). This gives `route mode` and `world memory` a smooth, slip-immune heading estimate without using walls or markers.

#### 4. Downward-Tilted Depth Camera (or Stereo) for Crater & Low-Obstacle Blind Spots
* **Why:** Your RPLIDAR A2M8 is at **27 cm** height and cannot see objects `< 25 cm` near the rover or **craters** (negative-z drop-offs), forcing you to rely on a 10 s `world memory` decay.
* **Concrete Fix:** Add a single forward-tilted depth camera (e.g., RealSense/OAK-D) publishing a **ground-plane/crater-edge `LaserScan` or `PointCloud2`** into the same `forward_avoid` / `collision_monitor` costmap. Keep `world memory` (10 s) as a fallback for dust/occlusion.

#### 5. Structured Fault-Injection & Stall-Recovery Test Protocol
* **Why:** Your current AUTO run succeeded (`4 cm` end error, `102 s`), but hesitations A, B, and C show edge-case interactions between `forward_avoid`, `collision_monitor`, and `route mode`.
* **Concrete Fix:** Before adding excavation/dump states, run a 4-case repeatability matrix on loose sand:
  1. **Tight-gap pass (4–10 cm clearance):** Verify the new 85–90 µs floor prevents creeping stalls.
  2. **Off-heading waypoint entry (> 30°):** Verify the rover pivots instead of skipping.
  3. **Short-leg retrace:** Verify no `0.3 m` jogs survive breadcrumb pruning.
  4. **Comms-drop + wheel-block:** Verify watchdog soft-stop and bounded escape recovery.
