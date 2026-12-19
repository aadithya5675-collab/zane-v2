# Lidar distance measurement and localization: research summary (2026-12-19)

Five agy (Gemini, web search) jobs, raw answers in `agy_raw_lidar_q1..q5_*.md`. Everything in the tables below was
**checked by us** on GitHub (API, 2026-12-19) and in the official Jazzy release list (`ros/rosdistro` jazzy
`distribution.yaml`). Where agy was wrong, it says so.

## 1. Candidates for measuring distance with the lidar (lidar odometry)

| Option | Repo | Last push | Jazzy | License | Gyro prior? | Notes |
|---|---|---|---|---|---|---|
| **cartographer_ros** (2D, local trajectory builder only) | github.com/ros2/cartographer_ros | maintained | **apt binary** 2.0.9003 | Apache-2.0 | yes: `use_imu_data`, also deskews | `use_odometry=false` works without encoders; `motion_filter` stops updates while still. Heavier CPU. |
| **mola_lidar_odometry** (`lidar2d.yaml` pipeline) | github.com/MOLAorg/mola_lidar_odometry | 2026-12-17 | **apt binary** 3.8.0 | GPL-3.0 | yes: `imu_sensor_label` | 2D pipeline file confirmed to exist. Very active. CPU on Pi unknown. |
| **ros2_laser_scan_matcher** (Censi PL-ICP) | github.com/AlexKaravaev/ros2_laser_scan_matcher | 2025-08-11 | source (needs AlexKaravaev/csm, last push 2020) | none declared (csm LGPL-3.0) | **via TF only**: the first guess is the change in the odom TF. agy's `use_imu` parameter **does not exist**. | Keyframes (`kf_dist_linear` 0.10 m, `kf_dist_angular` 10°) = no creep when still. Light. |
| **yalio-ros2** (PL-ICP, lifecycle) | github.com/Myzhar/yalio-ros2 | 2026-06-11 | source (Humble/Jazzy) | Apache-2.0 | no | Publishes `/odom_icp` with Hessian covariance (grows when the scene is degenerate: good for the EKF). Scan-to-keyframe. 4 stars, new. |
| rf2o_laser_odometry (current) | github.com/MAPIRlab/rf2o_laser_odometry | 2024-01-31 | source (**not** an apt binary; agy said it was) | GPL-3.0 | no | Crept 0.45 m standing still. All 5 agy answers say drop it as primary. |
| slam_toolbox | apt 2.8.5 | maintained | apt | LGPL-2.1 | — | **Not an odometry source**: needs an external `odom→base_link`; gives `map→odom`. |
| kiss-icp / small_gicp / genz-icp | PRBonn, koide3, cocel-postech | active | source | MIT | no | 3D methods; need LaserScan→PointCloud2, degenerate in 2D. Not first choice. |
| hector_slam_ros2 | RobotX-Workshops/hector_slam_ros2 | 2026-04-13 | source | BSD-2 | no | 0 stars workshop port. Skip. |

Expected accuracy (agy, from literature, not measured by us): **1–3 % of distance indoors** with walls/boxes;
outdoors the RPLIDAR A2 (triangulation) loses returns in direct sun and open sand gives too few features, so scan
matching can drift or fail there. Range-gate to ≤ 6 m, `min_range` ≥ 0.30 m.

## 2. Localization: is it possible?

Map-based localizers (all need an odometry source between scans):

| Option | Jazzy | Notes |
|---|---|---|
| nav2_amcl | apt (Nav2 1.3.14) | Needs a map with static structure. |
| **beluga_amcl** (Ekumen) | **apt** 2.2.0, pushed 2026-12-18 | Drop-in AMCL, lower memory. |
| emcl2_ros2 | source, pushed 2026-12-04 | Best kidnap recovery. |
| slam_toolbox localization mode | apt | Needs its own posegraph map. |
| cartographer pure localization | apt | Can run on IMU + lidar without wheel odom. |
| als_ros | ROS 1 only (2023) | — |
| lidar_localization_ros2 | source | 3D lidar only. |

What the lidar at 0.27 m can localize against in the competition arena:
- **Arena walls** (if they exist and are allowed — the rulebook says "no walls for navigation"): best feature; AMCL on
  a 9 × 5 m wall map → **~10–25 cm** (agy estimate).
- **Central support column**: one static landmark, visible from most of the arena. With our good gyro heading, a
  range+bearing fix to it corrects x/y. agy estimate **0.3–0.8 m** over a 20 m mission.
- Rocks (30–40 cm, scan plane at 27 cm) flicker in and out and change every run; craters are invisible to the lidar.
- **Dead reckoning only** (known start pose + gyro + pulse speed): 3° heading error → 1.3 m sideways over 25 m;
  ±15 % slip → ±3 m along track. Too much for the 2.6 × 2 m construction zone without a correction.
- Lunabotics teams (GitHub search 2025–2026) mostly use AprilTags or 3D lidar + Jetson; not applicable (no markers
  for us, 2D lidar, Pi 5). agy's claims about specific team stacks are **unverified**.

**Answer:** yes, partly. Indoors (walls, boxes) map-based localization works. In the arena it depends on the walls
rule; without walls the realistic option is start-pose dead reckoning + lidar odometry where features exist + a
column fix.

## 3. Fusion (all 5 answers agree)

- `robot_localization` EKF (apt 3.8.4) publishes `odom→base_link`: STM32 gyro yaw (main heading), pulse speed as
  `vx` with large covariance, **zero-velocity update** when the ESC output is under the 80 µs deadband, lidar odometry
  `vx, vy` only (never its yaw, to avoid fighting the gyro). Slip check: pulses say moving, lidar says still → trust lidar.
- `fuse` (factor graph, apt 1.1.6) is maintained but heavier and harder to tune; stay with `robot_localization`.
- Wheel encoders: the OG555 rear shafts take Hall encoders; STM32 timers in encoder mode. Still slip on sand, but exact
  zero-speed and wheel-vs-gyro slip detection. Hardware change, operator's call.

## 4. Testing distance accuracy (q4)

Ground truth: tape + floor marks (±1 cm, end points), laser distance meter to a wall (±2 mm), overhead camera with a
marker **on the robot** for tests only (±1 cm; C270 covers ~2.2 × 1.3 m at 2.5 m height; phone covers more).

Protocol: 3 min standing still (indoor, person walking by, sun); straight 3 m at 0.10/0.22/0.35 m/s ×3; out-and-back
4 m with a 180° pivot ×3; pure pivots 90/180/360°; 2–3 m square ×3; near walls vs open space, with/without boxes.

Metrics: scale error %, end-point error, drift per metre, creep per minute, pivot translation; **evo** (pushed
2026-12-17) reads ROS 2 mcap bags through `rosbags` (confirmed in its source). Align without scale (`-a`, no `-s`).

Suggested pass marks (agy): creep < 2 cm/min, scale < 2.5 %, < 3 cm per 360° pivot, out-and-back end error < 30 cm.

## 5. What we can do without touching the rover code

1. **Offline first, on bags we already have** (dev machine has WSL Ubuntu 24.04 + ROS Jazzy): replay
   `run_20261219_184930` etc. through cartographer (apt), mola_lidar_odometry (apt), ros2_laser_scan_matcher and
   yalio (source), and compare standing-still creep and path shape against rf2o. No ground truth yet, but it shows
   creep, jumps and CPU.
2. **Indoor test day** with tape + laser meter (+ overhead camera if mounted): the protocol above, recording `/scan`,
   `/stm/yaw`, `/esc/pulse_us`, `/tf*` plus whichever odometry node is chosen.
3. Then decide on EKF fusion and localization (AMCL on a room map indoors; column fix for the arena).
