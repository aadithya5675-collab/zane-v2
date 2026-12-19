Here is a technical breakdown and test plan tailored to your rover (0.83 × 0.46 m skid-steer, Raspberry Pi 5 4 GB, ROS 2 Jazzy, RPLIDAR A2M8 @ ~13 Hz, MPU6050 Madgwick yaw, no encoders, ESC pulse commands only).

---

### 1. Methods to Measure Distance Travelled from a 2D LiDAR

| Method | Matching Type | Expected Accuracy (% of distance) | Failure Modes (Your Setup) | Pi 5 (ARM64) CPU |
| :--- | :--- | :--- | :--- | :--- |
| **PL-ICP / CSM** (Censi, ICRA 2008) | Scan-to-scan or scan-to-keyframe (point-to-line) | **~1–3%** indoors with structure; **5–15%+** in sparse sand/clutter | Featureless corridors, sparse boulders (under-constrained), sun dropouts breaking line fitting | **Very low** (~1–3 ms/scan, <5% of 1 core) |
| **Correlative Scan Matching (CSM)** (Olson 2009; Cartographer / Karto) | Scan-to-submap (grid-based branch-and-bound) | **~0.5–2%** indoors; **2–8%** outdoors with boulders | Very sparse scenes (<10–15% valid returns), large angular motion if grid search window is too small | **Moderate** (~10–25 ms/scan; 15–35% of 1 core) |
| **Hector Mapping** (Kohlbrecher et al., SSRR 2011) | Scan-to-map (Gauss-Newton on bilinear occupancy grid) | **~1–2%** indoors | Fast turns without gyro, low scan rate (~13 Hz) during rapid skid-steer turns, sparse outdoor scenes | **Low–Moderate** (~5–15 ms/scan) |
| **rf2o** (Jaimez et al., ICRA 2016) | Scan-to-scan (dense range-flow gradient) | **~1–3%** indoors in static scenes; **fails** outdoors with dropouts | **You already hit its main failure:** sun dropouts & sparse clutter create false range gradients → **stationary creep (0.45 m)** | **Very low** (~1 ms/scan) |
| **NDT (2D Normal Distributions Transform)** | Scan-to-scan / scan-to-map (Gaussian cells) | **~1–4%** indoors | Cell size sensitivity; sparse outdoor points leave cells with <3 points (ill-conditioned) | **Low–Moderate** (~5–15 ms/scan) |
| **KISS-ICP** (Vizzo et al., RA-L 2023) | Scan-to-local-map (point-to-point + adaptive threshold) | **~0.5–1.5%** in 3D; **not natively 2D** | **Degenerate in 2D** (designed for 3D point clouds; single-plane `Z=0` lacks vertical constraints and struggles with sparse 2D scans) | **Moderate** (~10–20 ms/scan) |

**Why Gyro-Aided (Yaw-Fixed) Matters:**
In 2D scan matching, rotation ($\Delta\theta$) and translation ($\Delta x, \Delta y$) are strongly coupled—a $1^\circ$ yaw error at 10 m range looks like a 17 cm lateral shift. Fixing $\Delta\theta$ from your MPU6050 Madgwick yaw (or using it as a tight prior) reduces the search space from 3-DOF to **2-DOF $(x, y)$**, which:
1. Prevents rotational drift from corrupting distance.
2. Cuts CPU and convergence failures in sparse outdoor boulder fields.
3. Eliminates "yaw-induced creep" when stationary.

---

### 2. Concrete ROS 2 Jazzy Repositories & Status

1. **`cartographer_ros`** (`ros-jazzy-cartographer`, `ros-jazzy-cartographer-ros`) — **Recommended first**
   - **Status:** Official apt binaries for ROS 2 Jazzy. Actively maintained.
   - **Gyro input:** Set `TRAJECTORY_BUILDER_2D.use_imu_data = true` (subscribes to `/imu`), `use_odometry = false` (in `cartographer_ros` Lua config). It uses IMU for gravity/yaw priors and scan-to-submap correlative + Ceres matching.
   - **Note:** Can output `/odom` or `map -> odom` TF; very resilient to sun dropouts because it matches against a local submap rather than a single previous scan.

2. **`ros2_laser_scan_matcher`** ([AlexKaravaev/ros2_laser_scan_matcher](https://github.com/AlexKaravaev/ros2_laser_scan_matcher))
   - **Status:** Community port of Censi's CSM (PL-ICP). Not in `apt`; build from source (may need minor `rclcpp`/`tf2` header tweaks on Jazzy).
   - **Gyro input:** Supports `use_imu: true` (uses IMU orientation as initial guess for scan matching).

3. **`slam_toolbox`** (`ros-jazzy-slam-toolbox`)
   - **Status:** Official apt binaries for Jazzy, primary ROS 2 2D SLAM.
   - **Limitation:** **Does NOT have an odometry-free mode** (there is no `use_odometry` parameter). It strictly requires an existing `odom -> base_link` TF from another source (e.g., `ros2_laser_scan_matcher` or `robot_localization`).

4. **`hector_slam`** ([KiiiLin/hector_slam_humble](https://github.com/KiiiLin/hector_slam_humble))
   - **Status:** Community Humble port; builds on Jazzy from source.
   - **Gyro input:** Originally designed for 6-DOF IMU + 2D LiDAR (uses roll/pitch for scan projection, yaw as prior).

5. **`kiss-icp`** ([PRBonn/kiss-icp](https://github.com/PRBonn/kiss-icp))
   - **Status:** Builds on Jazzy from source, but expects `PointCloud2` (3D). Requires a `LaserScan` → `PointCloud2` bridge and is **not recommended** for sparse 2D RPLIDAR A2M8 outdoors.

6. **Custom Python/NumPy 2D ICP (~80–120 lines)**
   - **Status:** Easy to write for offline rosbag2 evaluation. Fix $\Delta\theta$ from `/imu` yaw, undistort the 13 Hz scan, and solve 2-DOF $(x, y)$ point-to-line or point-to-point ICP with a Huber/Cauchy loss.

---

### 3. How to Test Accuracy Properly (No Fiducials, No MoCap)

#### Test Scenarios
1. **Standing-Still Drift Test (5 minutes):**
   - Rover powered on, motors disarmed (0 ESC pulse), indoors and outdoors in direct sun.
   - **Pass criterion:** Total drifted distance $< 0.02\text{ m}$ over 5 min (vs. your 0.45 m failure with `rf2o`).
2. **Straight-Line Tape-Measured Runs (5 m, 10 m, 20 m):**
   - Lay a fiberglass tape measure on the ground. Align rover's rear bumper/wheel axle to a physical mark at $0.00\text{ m}$ and stop at the target mark.
   - **Repetitions:** Minimum **3–5 runs per surface** (indoor concrete, outdoor sand) and **2–3 speeds** (e.g., 0.2 m/s, 0.5 m/s, max speed) to isolate **motion distortion**.
3. **Out-and-Back Loop (10 m out, 180° turn, 10 m back to exact start mark):**
   - Separates **scale error** (total distance out vs. tape) from **heading/turn error** (lateral offset when returning to start).
4. **Laser Distance Meter / Total Station to a Flat Wall:**
   - Place a flat board/wall behind the start line. Measure true distance to the wall before and after each straight run with a handheld laser distance meter ($\pm 1.5\text{ mm}$ accuracy).
5. **Ground-Truth Comparison (Indoors):**
   - Run `slam_toolbox` or `cartographer` in full mapping mode indoors with loop closures as a reference trajectory, and compare your odometry's **Relative Pose Error (RPE)** against it.

#### Metrics to Report
- **End-point error (%):** $\frac{\|p_{\text{est}} - p_{\text{true}}\|}{D_{\text{true}}} \times 100\%$
- **Scale error (%):** $\frac{D_{\text{est}} - D_{\text{true}}}{D_{\text{true}}} \times 100\%$
- **Drift per metre (m/m):** End-point error divided by total path length.
- **Stationary creep rate (m/min):** Total path length integrated while velocity command $= 0$.

#### Offline Evaluation via `rosbag2` (MCAP)
Record **one** clean MCAP bag per run containing `/scan`, `/imu/data` (or Madgwick yaw), and `/esc_cmd` (or `/cmd_vel`). Replay offline (`ros2 bag play --clock`) to tune parameters across Cartographer, CSM, and custom ICP on the exact same sensor data.

---

### 4. Recommendations for This Rover

1. **Try `cartographer_ros` (2D, `use_imu_data = true`, `use_odometry = false`) first**, or **gyro-aided PL-ICP (`ros2_laser_scan_matcher`)** if you want minimal CPU.
2. **Pre-filter `/scan` before matching:**
   - Drop `range < 0.25 m` (rover chassis) and `range > 10.0 m` (A2M8 noise/sunlight outliers).
   - Reject scans with `< 40` valid rays (severe sun dropout) instead of feeding them to the matcher.
3. **Key Parameters (starting point):**
   - **Max correspondence distance:** `0.3–0.5 m` (indoors), `0.5–0.8 m` (outdoors on sand).
   - **Keyframe distance:** `0.15–0.25 m` or `10°` rotation (prevents stationary/slow-speed drift accumulation!).
   - **Iterations:** `20–30` max.
   - **Scan undistortion:** At 13 Hz (77 ms/scan), a fast skid-steer turn at $90^\circ/\text{s}$ rotates $7^\circ$ *during* one scan. Interpolate each ray's timestamp using the high-rate STM32/MPU6050 yaw.
4. **Expected Accuracy:**
   - **Indoors (structured):** **1–3%** of distance travelled.
   - **Outdoors (sand + boulders + sun):** **3–8%** of distance travelled (can degrade to >10% in open sand with <20% valid rays).
5. **Preventing Stationary Creep in `robot_localization` (`ekf_node`):**
   - **Use `use_control: true`** with `cmd_vel` (or your ESC command converted to `Twist`) and `control_timeout: 0.2`.
   - **Add a lightweight Zero-Velocity Update (ZUPT) node:** When ESC pulse commands are in the deadband (e.g., for $>0.2\text{ s}$), publish a `geometry_msgs/TwistWithCovarianceStamped` with `vx = 0, vy = 0, vyaw = 0` and tiny covariance (`1e-6`).
   - **Do NOT fuse MPU6050 linear acceleration** (`imu0_config` linear accel = `false`)—double-integrating MEMS accel noise is a major source of stationary drift.
   - Set `dynamic_process_noise_covariance: true`.

---

### Practical Numbered Test Protocol

1. **Record Baseline Bags:** Record 5-min stationary bags (indoors + outdoors in sun) and 3× 10 m straight-line + 3× 10 m out-and-back MCAP bags at 0.3 m/s and 0.6 m/s with `/scan`, `/imu/data`, and `/esc_cmd`.
2. **Verify Stationary Drift Offline:** Replay the 5-min stationary bags through `cartographer_ros` (2D, `use_imu_data = true`) and `ros2_laser_scan_matcher` (keyframe = 0.2 m). Confirm total drift $< 0.02\text{ m}$.
3. **Measure Scale & Heading Error:** Replay the 10 m straight and out-and-back bags. Compare estimated `odom` distance against the tape-measured 10.00 m and laser-distance-meter wall readings.
4. **Check Motion Distortion:** Compare 0.3 m/s vs. 0.6 m/s error. If 0.6 m/s error is $>2\times$ higher, enable gyro-based scan undistortion.
5. **Enable EKF + ZUPT:** Fuse LiDAR `odom` $(x, y)$ + MPU6050 yaw $(\theta)$ + ZUPT (from ESC deadband) in `robot_localization`, and re-run Step 2 & 3 to confirm zero stationary creep and $<3\%$ indoor / $<8\%$ outdoor distance error.
