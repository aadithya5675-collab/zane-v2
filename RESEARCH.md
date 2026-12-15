# Research: what v1 got wrong, and what v2 reuses

Checked 2026-12-15 against the GitHub API, index.ros.org and the 2026 rulebook.
Nothing has been built or run yet. Every "USE" below still has to pass a bench test (see ROADMAP.md).

## Rules that drive the design

- **Walls** may not be used for mapping, navigation or collision avoidance, and we have to *prove* that to the judges.
  So wall points get cropped out of the scan before anything else sees it.
- **Random start pose and heading.** The robot must work out where it is and which way it faces.
  Up to 4 ArUco/AprilTag markers are allowed on the start-zone frame (≤ 60 cm high; one may go on the start-zone wall).
- **Cameras:** 0 cameras = 120 pts, 1 = 60, 2 = 0. **Use one camera at most.**
- **No "point and traverse"** for the 300-pt travel autonomy: the route has to come from detecting obstacles and planning.
- **Banned:** compasses (MPU6050 has no magnetometer, so this is fine), GPS, ultrasonic sensors, touch sensors, pneumatic tyres.
  IR ToF is allowed.
- **Arena:** about 9 × 5 m of sand. At least 3 boulders (30–40 cm), at least 3 craters (≤ 40–50 cm), and a central column.
  Berm target is 1.5 × 0.9 m.
- **Full autonomy (600 pts)** = 2 or more dig–carry–dump cycles. Each rock touched or crater crossed costs −20.

## What went wrong in v1

1. **Everything was custom.** About 10.3k lines of hand-written nodes, with a 1834-line local planner and a 1705-line marker seek.
   No Nav2, slam_toolbox, robot_localization or ros2_control was used.
   Every bug therefore had to be found and fixed by us, and almost every change in CHANGES.md is marked "not run on the rover".
2. **Odometry was guessed.**
   - Commanded speed was 1.7× the real speed, giving 0.15–3.8 m of error.
   - The custom scan matcher could only measure translation, and it crept 0.45 m while the rover was standing still.
   - The matcher also matched on walls (`scan_odometry.py:14`), which is a rule problem.
3. **Sensor directions were never pinned down.**
   - LiDAR yaw was flipped twice (12-09, then 12-12).
   - Gyro yaw was inverted on 12-12, the ESC direction is inverted, and the depth pitch sign was wrong.
   - Nothing verified these at startup.
4. **Hardware faults were patched in software.**
   - I2C bus lock-ups between the ToF and the gyro.
   - A hung ToF read froze its node.
   - Pi undervoltage was "ignored".
   - Hardware PWM failed on the Pi 5, so it fell back to jittery software PWM.
5. **Too many knobs.** The parameter file is 864 lines and dozens of changes have rollback switches, so nobody knew which combination worked.
6. **The fallback was a blind timed loop** (`tools/shuttle.py`). That shows the autonomy stack never became trustworthy.

## Calibration worth carrying over (from v1 `config/rover_params.yaml`)

Re-check each value on the bench. They are starting points, not truth.

- **ESCs:** 50 Hz, neutral 7.5 % duty. Direction is inverted: forward ≤ 7.0 %, reverse ≥ 8.0 %.
  Right ESC on GPIO 12 (pin 32), left on GPIO 13 (pin 33).
- **LiDAR:** mounted 180° (yaw offset 180), run in **Sensitivity** mode (it is near-blind in Standard), scan plane ≈ 0.153 m above ground.
- **MPU6050:** bus 1, address 0x68, ±500 dps, 21 Hz DLPF, 200 Hz sample rate.
  Use CLKSEL=0 (CLKSEL=1 hung it). Yaw is inverted.
- **VL53L0X:** bus 5 (GPIO 22/23), XSHUT on GPIO 17, mounted 0.19 m up at 45°.
  Crater threshold is a 0.07 m drop, confirmed by 6 readings in a row.
- **Camera (old webcam mount):** 0.22 m up, pitched 8.7° down.
- **Skid steer on soil:** pivot needs much more duty than on the floor (pivot_duty 1.3–1.8 in v1 units).
- **Lift/tilt:** lift on GPIO 18 (pin 12), tilt on GPIO 19 (pin 35), servo range 500–2500 µs over 270°.
  The lift must get no pulses while idle.

## Your link list, verified

Every repo and video exists. Verdicts are for a Pi 5 with Ubuntu 24.04 + Jazzy and **no encoders**.

| Repo | Verdict | Why |
|---|---|---|
| [Slamtec/sllidar_ros2](https://github.com/Slamtec/sllidar_ros2) | **USE** | Official A2M8 driver (source build) |
| [SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) | **USE** | Jazzy apt. Feed it the wall-cropped scan |
| [cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization) | **USE** | EKF: lidar odometry + gyro yaw rate |
| [CCNYRoboticsLab/imu_tools](https://github.com/CCNYRoboticsLab/imu_tools) | **USE** | Jazzy apt |
| [christianrauch/camera_ros](https://github.com/christianrauch/camera_ros) | USE if Pi Cam 3 | Needs the Pi libcamera fork on Pi 5 |
| [erykpawelek/libcamera_ros2_setup](https://github.com/erykpawelek/libcamera_ros2_setup) | USE as a guide if Pi Cam 3 | Pi 5 + 24.04 + Cam 3 build steps |
| [ros-drivers/usb_cam](https://github.com/ros-drivers/usb_cam) | USE if webcam | Jazzy apt |
| [uleroboticsgroup/yasmin](https://github.com/uleroboticsgroup/yasmin) | **USE** | Simple state machine for dig → carry → dump |
| [BehaviorTree/BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2) | Optional | Only if YASMIN proves too simple |
| [ros-controls/ros2_control_demos](https://github.com/ros-controls/ros2_control_demos) | Reference | Without encoders, ros2_control adds little |
| [joshnewans/articubot_one](https://github.com/joshnewans/articubot_one) | Reference | Best layout example (URDF, launch, Nav2 config); Humble-era |
| [joshnewans/diffdrive_arduino](https://github.com/joshnewans/diffdrive_arduino) | Reference | Needs encoders and an Arduino |
| [hiwad-aziz/ros2_mpu6050_driver](https://github.com/hiwad-aziz/ros2_mpu6050_driver) | Reference | Old (2022); use only the gyro rate |
| [grupo-avispa/depth_anything_v2_ros2](https://github.com/grupo-avispa/depth_anything_v2_ros2) | Reference | Needs CUDA |
| [itaim18/DANIEL](https://github.com/itaim18/DANIEL) | Reference | Needs a Hailo-8L HAT |
| [Arjunros/nav2-vl53l1x-obstacle-layer](https://github.com/Arjunros/nav2-vl53l1x-obstacle-layer) | Reference | Humble, via ESP32 |
| [Matthew-Garcia/uhcl-lunar-hawks-lunabotics](https://github.com/Matthew-Garcia/uhcl-lunar-hawks-lunabotics), [URC-kaist](https://github.com/URC-kaist), [Space-Mining list](https://github.com/OpenSpace-Lab/Space-Mining-with-Robotics-List) | Reference | Reading material |
| [adityakamath/tof_imager_ros](https://github.com/adityakamath/tof_imager_ros) | Skip | For 8×8 VL53L5CX, not our VL53L0X |
| [spatio_temporal_voxel_layer](https://github.com/SteveMacenski/spatio_temporal_voxel_layer) | Skip | 3D voxels, too heavy for the Pi |
| DRISHTI, depth-anything-v3-trt, LuMon-depth, MoonAnything, LUNA_BOT, polatztrk/depth_anything_ros | Skip | GPU-only, research or dataset code, abandoned, or 0–2 stars |

All 7 videos resolve (Articulated Robotics ×5, Adaptive AgroTech, The Construct). Watch the Articulated Robotics ones in Stage 1–3 order.

## Gaps your list missed

| Need | Pick | Notes |
|---|---|---|
| Odometry without encoders | [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry) (`ros2` branch) | 2D lidar odometry. Source build on Jazzy is unverified |
| Remove walls from the scan | [ros-perception/laser_filters](https://github.com/ros-perception/laser_filters) | `box_filter` in the arena frame keeps only points inside the arena shrunk by about 0.3 m |
| Initial pose and heading | [christianrauch/apriltag_ros](https://github.com/christianrauch/apriltag_ros) or [pal-robotics/aruco_ros](https://github.com/pal-robotics/aruco_ros) | Jazzy apt. Markers on the start-zone frame |
| PWM on Pi 5 | [Pioreactor/rpi_hardware_pwm](https://github.com/Pioreactor/rpi_hardware_pwm) | `dtoverlay=pwm-2chan`: GPIO 12/13/18/19 are the 4 hardware channels. v1 saw this fail; re-test |
| cmd_vel → ESC | Write our own (~50 lines) | No encoder-less PWM skid-steer driver exists |
| Full Lunabotics stack to learn from | [PurdueLunabotics/purdue_lunabotics](https://github.com/PurdueLunabotics/purdue_lunabotics) | Behavior, nav, SLAM, perception; built for a Jetson |
| Other Lunabotics stacks | [GOFIRST-Robotics/Lunabotics](https://github.com/GOFIRST-Robotics/Lunabotics), [Cardinal-Space-Mining/lance-2025](https://github.com/Cardinal-Space-Mining/lance-2025) | Reference only |

## Known risks

- **Sparse scene.** Once the walls are cropped, the lidar sees only about 3 boulders and the column.
  Scan matching may drift. Mitigations: the gyro carries heading, and re-sighting the start markers corrects position.
- **Chicken and egg.** Cropping the walls by arena box needs a pose, and the pose needs the markers.
  So localize from the markers first, then start the filter.
- **Depth on Pi CPU** is slow: about 1 FPS for Depth Anything V2 in plain PyTorch.
  ONNX/ncnn timings are unknown, so we will benchmark before committing to it.
  Craters may be better served by the ToF plus a ground-plane check.
- **Ask the judges early** whether cropping walls in software counts as "not using walls".
