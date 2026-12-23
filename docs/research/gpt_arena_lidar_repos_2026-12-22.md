## Verdict

**I would trial Kinematic-ICP first, but keep your prototype as the benchmark.** I found no verified drop-in replacement combining gyro-locked yaw, translation-only matching, a rolling scan window and an ESC-dependent hard displacement bound.

Your replay results are compelling, although scan mismatch alone does not establish odometry accuracy.

**Labels:** **[C]** checked in source/docs. **[M]** from memory or engineering recommendation, including proposed tuning.

## 1. Ranked shortlist

### 1. [PRBonn/kinematic-icp](https://github.com/PRBonn/kinematic-icp)

- **[C]** Native LaserScan support, planar kinematic constraints, external odometry through TF, separate corrected odometry output. MIT. ROS 2. Latest release listed is [v0.1.1](https://github.com/PRBonn/kinematic-icp/releases).
- **[C]** No verified gyro-lock or hard displacement rejection parameter.
- **[M]** Feed integrated ESC speed and gyro yaw as `odom → base_link`. Skid-steer lateral slip and commanded motion during stalls are the main risks. Expected moderate CPU.
- **[C]** [Launch source](https://github.com/PRBonn/kinematic-icp/blob/main/ros/launch/online_node.launch.py):

```bash
ros2 launch kinematic_icp online_node.launch.py \
  lidar_topic:=/scan_filtered use_2d_lidar:=true \
  wheel_odom_frame:=odom base_frame:=base_link \
  visualize:=false
```

### 2. [Cartographer 2D](https://github.com/ros2/cartographer_ros)

- **[C]** LaserScan, IMU, odometry prediction, local submaps and soft pose penalties. Apache-2.0. [ROS Index](https://index.ros.org/p/cartographer_ros/) updated 2025-05-24.
- **[M]** Closest architectural alternative. Heavier CPU. Its IMU integration expects acceleration and angular velocity, making yaw-only STM32 output problematic. No hard step guarantee.
- **[C]** [Actual configuration keys](https://github.com/ros2/cartographer/blob/ros2/configuration_files/trajectory_builder_2d.lua). **[M]** Trial values, with complete IMU data:

```lua
num_laser_scans = 1
use_odometry = true
TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 8.
POSE_GRAPH.optimize_every_n_nodes = 0
```

### 3. [RF2O](https://github.com/MAPIRlab/rf2o_laser_odometry) + [robot_localization](https://github.com/cra-ros-pkg/robot_localization)

- **[C]** RF2O uses planar range flow, GPL-3.0. Authors report 0.9 ms/core on their hardware. No verified external prediction input.
- **[C]** robot_localization supports IMU, odometry and Mahalanobis rejection, but cannot constrain RF2O internally. Apache-2.0. [ROS Index](https://index.ros.org/p/robot_localization/) updated 2026-11-02.
- **[M]** Lowest expected CPU. Fuse gyro yaw rate and RF2O velocity using [`two_d_mode: true`, `odom0_twist_rejection_threshold: 3.0`](https://github.com/cra-ros-pkg/robot_localization/blob/ros2/params/ekf.yaml). Validate covariance first.

**[C]** I could not verify exact latest commit dates, Jazzy arm64 binaries or Pi 5 benchmarks across these candidates. Release/index dates above are distinct from commit dates.

## 2. Other repositories

| Repository | Assessment |
|---|---|
| [KISS-ICP](https://github.com/PRBonn/kiss-icp) | **[C]** Point-cloud-oriented [ROS interface](https://github.com/PRBonn/kiss-icp/blob/main/ros/launch/odometry.launch.py). **[M]** Poorer fit than Kinematic-ICP. |
| [AlexKaravaev matcher](https://github.com/AlexKaravaev/ros2_laser_scan_matcher) + [CSM](https://github.com/AlexKaravaev/csm) | **[C]** IMU/odom inputs listed as future features. [Source](https://github.com/AlexKaravaev/ros2_laser_scan_matcher/blob/master/src/laser_scan_matcher.cpp) exposes `max_linear_correction`, `max_angular_correction_deg`. No verified hard output gate. |
| [YALIO](https://github.com/Myzhar/yalio-ros2) | **[C]** Jazzy, Apache-2.0, keyframes and covariance. No documented prior/IMU/max-correction controls found. Full parameter-source verification incomplete. |
| [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | **[C]** Requires odometry TF. **[M]** Persistent mapping conflicts with your constraints. |
| [GenZ-ICP](https://github.com/cocel-postech/genz-icp) | **[C]** Adaptive degeneracy-aware ICP, ROS 2 support. **[M]** Poor match for sparse planar geometry. |
| [MOLA](https://github.com/MOLAorg/mola_lidar_odometry) | **[C]** Jazzy, GPLv3, lidar-inertial framework. **[M]** Excess integration complexity. |

## 3. LiDAR tuning

**[C] Important:** Slamtec’s [A2M8 launch file](https://github.com/Slamtec/sllidar_ros2/blob/main/launch/sllidar_a2m8_launch.py) declares `scan_mode` but omits it from node parameters. Use the [driver directly](https://github.com/Slamtec/sllidar_ros2/blob/main/src/sllidar_node.cpp).

**[M]** Trial configuration:

```bash
ros2 run sllidar_ros2 sllidar_node --ros-args \
  -p serial_baudrate:=115200 \
  -p scan_mode:=Sensitivity \
  -p angle_compensate:=true \
  -p scan_frequency:=12.5
```

**[C]** `scan_frequency` affects compensation calculations. It does not establish actual motor RPM.

**[M]** Keep body masking. Disable both shadow and speckle filters initially. Restore individually only if replay improves. Use [verified range-filter keys](https://github.com/ros-perception/laser_filters/blob/ros2/examples/range_filter_example.yaml):

```yaml
type: laser_filters/LaserScanRangeFilter
params:
  use_message_range_limits: false
  lower_threshold: 0.15
  upper_threshold: 8.0
```

## 4. Stall detection and decisive test

**[M]** Compare gyro-derotated scans over 0.5 seconds. Flag probable stall when predicted travel exceeds 10 cm but measured translation stays below 2 cm for three windows. Require sufficient geometric observability. Otherwise report unknown.

**[M]** Replay all three bags with identical wall exclusion and inject ESC motion during stationary intervals. Reject Kinematic-ICP if it follows fictitious motion, introduces jumps, or consistently loses to your prototype. Maximum physical translation is **3.6 cm per nominal scan**. Use independent measured endpoints wherever available.
