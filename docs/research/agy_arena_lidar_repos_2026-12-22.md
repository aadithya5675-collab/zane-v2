### Repo Assessment

1. **`PRBonn/kinematic-icp`** `[checked in source/docs]`:
   - **Prior & Bounds:** Tightly couples point-to-point ICP with wheel odometry via TF (`odom` → `base_link`), dynamically weighting sensor vs. motion prior to handle geometric degeneracy `[checked in source/docs]`. Does not ingest raw `/imu` directly; requires an `odom` TF (e.g., `robot_localization` fusing ESC speed + STM32 gyro) `[checked in source/docs]`.
   - **2D / Jazzy / Arm64:** Native 2D `LaserScan` via `use_2d_lidar:=true`; official ROS 2 Jazzy support; MIT license; lightweight C++ on Pi 5 `[checked in source/docs]`, `[from memory: arm64 builds cleanly]`.
   - **Key params:** `use_2d_lidar:=true`, `base_frame`, `wheel_odom_frame`, `lidar_odom_frame`, `publish_odom_tf` `[checked in source/docs]`.

2. **`MOLAorg/mola_lidar_odometry`** `[checked in source/docs]`:
   - **Prior & Bounds:** Supports `LaserScan` and `Imu` via `BridgeROS2` (`mola-state-estimation` for LIO/IMU fusion) `[checked in source/docs]`.
   - **2D / Jazzy / Arm64:** Official `ros-jazzy-mola-lidar-odometry` apt binaries; GPLv3 license `[checked in source/docs]`. Heavier than pure 2D ICP `[from memory]`.
   - **Key params:** `subscribe` with `msg_type: "LaserScan"`, `lidar_topic_name:=/scan` `[checked in source/docs]`.

3. **`ros2/cartographer_ros` (2D + IMU)** `[checked in source/docs]`:
   - **Prior & Bounds:** Native IMU pose extrapolator (`use_imu_data = true`) + correlative scan matcher (`use_online_correlative_scan_matching = true`) that bounds search window `[checked in source/docs]`.
   - **2D / Jazzy / Arm64:** Native 2D `LaserScan`; Apache 2.0 `[from memory]`. Note: `imu_gravity_time_constant` expects linear acceleration including gravity `[checked in source/docs]`; gyro-only STM32 requires synthetic gravity or `use_imu_data = false` + `use_odometry = true` via `robot_localization` `[from memory]`.

4. **`PRBonn/kiss-icp`** `[checked in source/docs]`:
   - **Prior & Bounds:** Constant-velocity model only; **no** external IMU/odom prior; adaptive threshold (`max_correspondence_distance` via `initial_threshold`) `[checked in source/docs]`.
   - **2D / Jazzy:** ROS 2 Jazzy supported, but expects `PointCloud2` (needs `laser_geometry` conversion) `[checked in source/docs]`.

5. **`cocel-postech/genz-icp`** `[checked in source/docs]`:
   - **Prior & Bounds:** Degeneracy-aware point-to-point/plane weighting, **no** external IMU/odom prior; expects `PointCloud2` `[checked in source/docs]`.

6. **`AlexKaravaev/ros2_laser_scan_matcher`** `[checked in source/docs]`:
   - **Prior & Bounds:** `use_imu` / `use_odom` are listed under *"Will be released features"* (not active) `[checked in source/docs]`. Only `publish_odom`, `publish_tf` `[checked in source/docs]`.

7. **`MAPIRlab/rf2o_laser_odometry`** `[checked in source/docs]`:
   - **Prior & Bounds:** Pure range-flow, **no** IMU prior; pure/fast rotations can fail (`Eigensolver couldn't find a solution`) `[checked in source/docs]`.

8. **`Myzhar/yalio-ros2`** `[checked in source/docs]`:
   - **Prior & Bounds:** Pure PL-ICP scan-to-scan; **no** IMU/odom prior or max-correction parameters `[checked in source/docs]`.

9. **`SteveMacenski/slam_toolbox` + `cra-ros-pkg/robot_localization`** `[checked in source/docs]`:
   - `slam_toolbox` takes `odom` → `base_link` TF (no raw IMU) `[checked in source/docs]`; `robot_localization` (`ekf_node`, `two_d_mode: true`) fuses STM32 gyro yaw + ESC speed into `odom` → `base_link` `[checked in source/docs]`.

---

### (1) Top 3 Ranked for This Rover
1. **`robot_localization` (`ekf_node`) + `PRBonn/kinematic-icp` (`use_2d_lidar:=true`)**: Directly mirrors your working prototype—EKF supplies the gyro-locked + ESC-bounded `odom` → `base_link` prior, and `kinematic-icp` performs local scan-to-map ICP constrained by that kinematic prior without needing arena walls.
2. **`MOLAorg/mola_lidar_odometry` + `mola_state_estimation`**: Official Jazzy apt binaries, native `LaserScan` + `Imu` support, strong degeneracy handling, though heavier and GPLv3.
3. **`robot_localization` + `cartographer_ros` (2D, `use_odometry = true`, `use_imu_data = false`)**: Correlative scan matcher + EKF prior prevents 157° jumps, but global submap/loop-closure machinery is overkill if arena walls cannot be used.

---

### (2) Lidar Driver & `laser_filters` for Sparse Sandy Scenes
- **`sllidar_ros2`**: Keep `scan_mode: 'Sensitivity'` (since your unit supports it and sees more returns; note upstream docs list `Standard` as default for A2M8 `[checked in source/docs]`), `angle_compensate: 'true'`, `serial_baudrate: 115200` `[checked in source/docs]`.
- **`laser_filters`**: Your current chain drops returns from 37–47% to 29–33%. In sparse sand:
  - **Relax `ScanShadowsFilter`**: `min_angle: 5.0`, `max_angle: 175.0`, `neighbors: 0` or `1` (currently `2` deletes valid sparse edge points on rocks/berms) `[checked in source/docs]`.
  - **Relax/disable `LaserScanSpeckleFilter`**: `filter_type: 0`, `max_range: 2.0`, `max_range_difference: 0.25`, `filter_window: 1` (or remove it—in 300-point scans, isolated valid returns look like speckles) `[checked in source/docs]`.

---

### (3) Detecting a Stalled Rover from Sparse Scans
Compare `kinematic-icp` displacement $\|\Delta \mathbf{p}_{\text{icp}}\|$ (or scan-to-local-map residual) against ESC-commanded displacement $\|\Delta \mathbf{p}_{\text{esc}}\|$ over a 0.5 s window: if $\|\Delta \mathbf{p}_{\text{esc}}\| > 0.05\text{ m}$ while $\|\Delta \mathbf{p}_{\text{icp}}\| < 0.01\text{ m}$ and gyro $|\Delta\theta| < 1^\circ$, the wheels are slipping/stalled `[from memory]`.

### (4) The One Test to Prove or Kill the Top Pick
Run `kinematic_icp` `offline_node.launch.py` (`use_2d_lidar:=true`) on your 3 MCAP recordings fed by `robot_localization` (`ekf_node` fusing STM32 gyro yaw + ESC speed) `[checked in source/docs]`. **Pass:** zero >0.15 m / >5° jumps and scan-to-scan mismatch ≤4.5 cm (matching your prototype's 2.2–4.4 cm). **Kill:** any jump >0.2 m or divergence when ESC stalls on sand.
