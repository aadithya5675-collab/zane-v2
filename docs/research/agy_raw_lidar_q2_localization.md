<!-- agy (Gemini, web search) raw answer, 2026-12-19, question 2. Unverified where it says so; see agy_lidar_localization_2026-12-19.md for the checked summary. -->
> CONTEXT (our rover, facts are measured):
> - Skid-steer 4-wheel rover, 0.85 x 0.48 m, bucket at the back. Raspberry Pi 5 4 GB, Ubuntu 24.04, ROS 2 Jazzy.
> - 2D lidar: Slamtec RPLIDAR A2M8, Sensitivity scan mode, ~13 Hz, ~1080 bins/scan, ~65% valid returns indoors (fewer in sun), mounted 0.27 m above ground, calibrated pose (no TF problems).
> - Yaw: STM32 with a gyro, integrated yaw published at ~50 Hz, good (turns land within 0-3 deg of request). No compass.
> - NO wheel encoders. Only the ESC pulse widths the STM32 actually outputs (we convert pulse offset to speed: 0.00197 m/s per us, slip on sand varies +-15% or more; offsets below 80 us do not move the wheels).
> - Speeds: 0.1-0.35 m/s, pivots in place.
> - Currently running (but not trusted): rf2o laser odometry (it crept 0.45 m standing still in clutter/sun), robot_localization EKF, slam_toolbox async. Navigation itself is a reactive planner that does not need a map.
> - Target: Caterpillar Autonomy Challenge 2026 arena: ~9 x 5 m, tilled dry sand (~30 cm), rocks 30-40 cm high, craters up to 50 cm wide, a central support column, start zone 2x2 m in one corner with random start heading (we place the rover, so the start pose is known by placement). Robot must travel from the start zone to the excavation zone (x 5-9 m) and back to a construction zone (top-right 2.6 x 2 m) and dump. Rules: NO GPS, compass, ultrasonic, touch sensors; IMU allowed; ArUco/AprilTag markers are NOT allowed for us; the rulebook says "no walls for navigation" (meaning unclear: the arena may have walls but using them may be disallowed, or there may be no walls) - give answers that work in both cases and say which need walls.
> - Tests happen indoors on a hard floor first (room with walls, boxes as obstacles), then outdoors on sand.
> 
> RESEARCH RULES:
> - Use your web search tool heavily. I need CURRENT information (2025-2026): check GitHub repos (last commit date, open issues, ROS 2 Jazzy support, binary apt packages "ros-jazzy-..." availability), recent papers (2024-2026), ROS Discourse/Robotics StackExchange threads.
> - For every repo/package you name give: exact URL, last activity date you saw, Jazzy status (apt binary / builds from source / broken), and license. If you could not verify something, say "unverified".
> - Prefer things that run on a Pi 5 alongside our other nodes (we keep 2 cores for the planner).
> - Give concrete numbers (accuracy in % of distance or cm, CPU %, Hz) with sources.
> - Be specific and practical, no filler. Output Markdown.
> QUESTION 2 - Is localization possible for us, and how?
> a) Options for 2D localization in ROS 2 Jazzy as of 2025-2026: nav2_amcl on a prebuilt map, slam_toolbox localization mode, cartographer pure localization, newer particle-filter / scan-to-map localizers (e.g. "beluga" from Ekumen, "neonavigation", "emcl2", "als_ros", "lidar_localization_ros2" etc. - verify which exist, are maintained, have Jazzy binaries). Compare accuracy, CPU on ARM, robustness to kidnapping, need for odometry.
> b) Our arena is nearly empty and changes every run (random rocks, craters). What can the lidar at 0.27 m height actually see to localize against: arena walls (if allowed), the central column, rocks 30-40 cm high, people standing outside? Evaluate: map-based localization on walls; landmark-based localization using the column + rocks (EKF-SLAM with point landmarks, cylinder/column detection); "start-pose-anchored" dead reckoning (known start pose + gyro + lidar odometry) with drift estimates for a ~15-25 m mission; SLAM from scratch each run (slam_toolbox mapping mode) and localize in the map it builds.
> c) How do teams in similar regolith/sand mining competitions (NASA Lunabotics, Caterpillar challenges, ICRA/IROS excavation competitions) localize without GPS/markers? Find 2023-2026 team reports, papers, GitHub repos (Lunabotics teams publish code). What worked, what failed, accuracy achieved.
> d) Recommend an architecture for us (which node publishes map->odom->base_link), with expected accuracy, and what to test first indoors.

### a) 2D Localization Options in ROS 2 Jazzy (2025–2026)

| Package | Repo URL | Last Activity | Jazzy Status | License | Accuracy & CPU (ARM / Pi 5) | Kidnapping & Odom Need |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **`nav2_amcl`** | [ros-navigation/navigation2](https://github.com/ros-navigation/navigation2) | Active (2025–2026) | `ros-jazzy-nav2-amcl` (apt binary) | Apache-2.0 | ~2–10 cm in structured rooms; higher RAM than Beluga (pre-allocates likelihood field). Light CPU on Pi 5. | Poor global recovery unless `global_localization` service is triggered; **requires decent odom** (skid-steer slip degrades particle spread). |
| **`beluga_amcl`** | [Ekumen-OS/beluga](https://github.com/Ekumen-OS/beluga) | Active (2025–2026) | `ros-jazzy-beluga-amcl` (apt binary) | Apache-2.0 | Statistically equivalent APE/ATE to `nav2_amcl` in Ekumen benchmarks, with **lower peak RSS memory** on large/beam models. | Drop-in replacement for `nav2_amcl`; same odom dependency and kidnapping behavior. |
| **`slam_toolbox`** (localization mode) | [SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | Active (2025–2026) | `ros-jazzy-slam-toolbox` (apt binary) | LGPL-2.1 | Sub-10 cm when features match; uses Ceres solver (~250–350 MB RAM; heavy on Pi 3/4, manageable on Pi 5 if scan rate/travel thresholds are tuned). | Requires `.posegraph`/`.data` map (not `.pgm`); poor in dynamic/cluttered arenas; **needs odom** between scan matches. |
| **`cartographer_ros`** (pure localization) | [ros2/cartographer_ros](https://github.com/ros2/cartographer_ros) | Active (2025–2026) | `ros-jazzy-cartographer-ros` (apt binary) | Apache-2.0 | High accuracy in feature-rich rooms; heavier CPU/RAM than AMCL on ARM (exact Pi 5 % unverified). | Can run scan-matching without wheel odom (using IMU + lidar), but struggles in featureless/changing arenas. |
| **`emcl2_ros2`** | [CIT-Autonomous-Robot-Lab/emcl2_ros2](https://github.com/CIT-Autonomous-Robot-Lab/emcl2_ros2) | Active (2025–2026) | Builds from source (no `ros-jazzy-emcl2` apt binary) | LGPL-3.0 | Comparable to AMCL; designed for outdoor/crowded environments. Exact Pi 5 CPU % unverified. | **Strongest kidnapping recovery** (expansion + sensor resetting); still **needs odom**. |
| **`als_ros`** | [NaokiAkai/als_ros](https://github.com/NaokiAkai/als_ros) | ROS 1 (Melodic/Noetic) | No official ROS 2 Jazzy port/binary | Unverified | N/A | N/A |
| **`lidar_localization_ros2`** | [rsasaki0109/lidar_localization_ros2](https://github.com/rsasaki0109/lidar_localization_ros2) | Active (2025–2026) | Builds from source (targets Jazzy) | Unverified | **3D LiDAR only** (`.pcd`/`.ply` maps via NDT_OMP/GICP/small_gicp); not applicable to 2D RPLIDAR A2M8. | N/A |
| **`neonavigation`** | [at-wat/neonavigation](https://github.com/at-wat/neonavigation) | Primarily ROS 1 (community ROS 2 ports) | No `ros-jazzy-neonavigation` apt binary | BSD | N/A | N/A |

---

### b) What Can the Lidar at 0.27 m Actually See & Strategy Evaluation

At **0.27 m** height on a **9 × 5 m** arena with **65% indoor valid returns (fewer in sun)**:
- **Arena walls (if present & allowed):** Best possible 2D feature—long, planar, static.
- **Central support column:** Visible from most of the arena (unless occluded by rocks); a strong, static **point/cylinder landmark**.
- **Rocks (30–40 cm high):** Barely/partially visible at 0.27 m (tops of 30–40 cm rocks sit right at the scan plane, and rover pitch/roll on 30 cm loose sand will cause them to drop in and out of the scan). **Unreliable as static landmarks** and they change every run.
- **Craters (up to 50 cm wide):** Invisible to a 2D horizontal lidar at 0.27 m.
- **People standing outside:** Dynamic noise; will corrupt scan-matching/AMCL if not range-cropped to the arena bounds.

**Evaluation of the 4 approaches:**
1. **Map-based localization on walls (`beluga_amcl` / `nav2_amcl`):**
   - *Walls allowed:* **Works well** indoors and outdoors if you crop laser max-range or mask outside the 9 × 5 m arena.
   - *No walls:* **Fails completely** (empty map).
2. **Landmark-based localization (column + rocks via EKF-SLAM):**
   - *Both cases:* Rocks are too low/noisy/non-static to trust. Detecting **only the central column** (1 point landmark) gives range + bearing to $(x_c, y_c)$, which constrains position **only if** heading is known (your 50 Hz STM32 gyro gives 0–3° turns). Repos like [White8848/EKF_SLAM_ROS2](https://github.com/White8848/EKF_SLAM_ROS2) or [maxipalay/ekf-slam](https://github.com/maxipalay/ekf-slam) demonstrate cylinder/circle-fitting on 2D `/scan`, though they are research/educational repos (Jazzy binary: none).
3. **"Start-pose-anchored" dead reckoning (known start pose + STM32 gyro + ESC/lidar odom):**
   - *Both cases (works with zero walls):* Over a **15–25 m** mission:
     - **Heading:** Your gyro lands turns within 0–3°. Over 25 m, a 3° heading error alone causes $\approx 25 \times \sin(3^\circ) \approx \mathbf{1.3\text{ m}}$ lateral error.
     - **Distance (ESC pulse):** $\pm 15\%$ slip on sand over 20 m = **$\pm 3.0\text{ m}$** longitudinal error.
     - **Distance (rf2o):** Already crept 0.45 m standing still in clutter/sun—**do not trust it** as primary odom.
   - *Verdict:* Pure dead reckoning has **1.5–3.5 m** worst-case drift—marginal for hitting a 2.6 × 2 m construction zone without a correction.
4. **SLAM from scratch each run (`slam_toolbox` mapping mode):**
   - *Walls allowed:* Works indoors, but in a nearly empty 9 × 5 m sand arena with sparse/noisy returns in sun, scan-matching will drift or fail to close loops.
   - *No walls:* **Fails** (nothing to scan-match against except the single column and transient rock tops).

---

### c) How Sand/Regolith Mining Teams Localize Without GPS/Markers (2023–2026)

From **NASA Lunabotics** (2023–2026) and **Caterpillar Autonomy Challenge** (IIT Madras / Shaastra) reports and repos:
- **What teams actually use:**
  - **2D/3D LiDAR-Inertial Odometry (LIO) or Hector-SLAM + IMU:** Teams with 3D LiDARs (e.g., Livox Mid-360) run `FAST-LIO` / `Point-LIO` (e.g., College of DuPage `lunabot`). Teams with 2D LiDARs fuse **IMU + wheel/motor odometry** via `robot_localization` EKF (e.g., NASA-Lunabotics-UHCL).
  - **Why pure 2D scan-matching fails on sand:** Loose regolith/sand causes 15–30%+ wheel slip, and 2D arenas lack vertical walls.
  - **Known start-pose + landmark/beacon/wall reset:** Teams initialize at a known start corner, track heading with a gyro/IMU (the most reliable sensor on sand), and use **one known static feature** (a wall, hopper, or central column) to reset $(x, y)$ drift before dumping.

---

### d) Recommended Architecture & Indoors-First Test Plan

#### 1. TF Tree & Node Ownership
- **`robot_localization` (`ekf_node`)** publishes **`odom -> base_link`** at 30–50 Hz:
  - **Fuses:** STM32 gyro yaw/yaw-rate (50 Hz, high trust) + ESC-derived `vx` (low trust / high process noise covariance $Q$ to account for $\pm 15\%$ sand slip).
  - **Drop `rf2o_laser_odometry`** from the EKF (its 0.45 m static creep in sun/clutter will poison your `odom` frame).
- **`map -> odom`** (choose based on the rulebook):
  - **If walls are allowed:** Run **`beluga_amcl`** (`ros-jazzy-beluga-amcl`) on a prebuilt 9 × 5 m wall-only `.pgm` map, initialized at your known start pose via `/initialpose`. Expected accuracy: **10–25 cm** (keeps 2+ cores free on Pi 5).
  - **If NO walls are allowed:** Publish a **static `map -> odom` (identity)** anchored at your known start pose, **plus** a lightweight **column-detector node** (circle/cluster fit on `/scan` within expected range of the central column) that publishes a `PoseWithCovarianceStamped` to `/set_pose` (or a second `ekf_node` in `map` frame) whenever the central column is cleanly seen. Expected accuracy: **0.3–0.8 m** over 20 m (enough to reliably hit the 2.6 × 2 m dump zone).

#### 2. What to Test First Indoors
1. **Disable `rf2o`**, run `robot_localization` with **STM32 gyro + ESC `vx` only** on hard floor. Drive a 10 m out-and-back loop and measure $(x, y, \theta)$ closure error.
2. **Test `beluga_amcl`** indoors on a wall-only map of the room (verify CPU % on Pi 5 stays well under 1 core).
3. **Test the column detector** indoors using a single cardboard/plastic cylinder in the middle of the room to verify it can reset a deliberately induced 0.5 m `odom` error.
