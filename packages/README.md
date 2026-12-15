# Workspace layout

Upstream packages (cloned into `src/` from `zane.repos`, plus apt) do the work.
Our packages only wire them together.

| Package | What it is | Own code |
|---|---|---|
| `zane_description` | URDF/xacro: `base_link` → `laser` frame, published by `robot_state_publisher` | none (xacro only) |
| `zane_drive` | `esc_driver` node: `/cmd_vel` → ElectroCraze pulses on GPIO 12/13 via lgpio | yes, about 100 lines + tests |
| `zane_bringup` | one launch file per layer + one config file per upstream node | launch/config only |

## Data flow

```
sllidar_ros2 ──/scan_raw──► laser_filters (drop rover body) ──/scan──┬─► rf2o_laser_odometry ──/odom_rf2o──┐
                                                                      ├─► slam_toolbox ──/map, TF map→odom   │
                                                                      └─► Nav2 costmaps + collision_monitor  │
ros2_mpu6050 ──/imu/mpu6050──► imu_complementary_filter ──/imu/data──────────────────────────────────────┤
                                                       robot_localization EKF ◄────────────────────────────┘
                                                       ──/odometry/filtered, TF odom→base_link
explore_lite ──goal (nearest frontier on /map)──► Nav2: NavFn A* path → Regulated Pure Pursuit
        → /cmd_vel_nav → velocity_smoother → collision_monitor → /cmd_vel → zane_drive esc_driver → GPIO
```

- **Distance travelled:** rf2o measures how the obstacles in the scan shift between frames (vx, vy).
  The IMU gives yaw rate. The EKF combines them. slam_toolbox then corrects drift by matching against its map.
- **No name clashes:** every node has its own name and config file, and topics are remapped explicitly
  (`scan` → `scan_raw`, `scan_filtered` → `scan`, `imu/data_raw` → `imu/mpu6050`).
  Only the EKF publishes `odom→base_link`, and only slam_toolbox publishes `map→odom`.
- **Threading:** `esc_driver` runs its cmd_vel callback and its 50 Hz output timer in separate callback groups
  on a `MultiThreadedExecutor`. The upstream nodes manage their own threads.
  `run.launch.py` staggers the layers by a few seconds so each one finds the TF it needs.

## Run (on the Pi)

```bash
source /opt/ros/jazzy/setup.bash && source ~/zane-v2/install/setup.bash
ros2 launch zane_bringup run.launch.py                 # dry run: motors off, pulses only on /esc/pulse_us
ros2 launch zane_bringup run.launch.py motors:=true    # drives: only with permission and a clear area
```

Each layer can also be launched alone: `sensors`, `localization`, `slam`, `navigation`, `explore`, `drive`.

## Not measured yet (values in config are estimates)
- Lidar yaw **set from a hand test (2026-12-15)**: a hand 20 cm in front of the rover showed up at **+52°** in the lidar's own frame
  (cluster 27–77°, 0.25 m, gone in the baseline scan), so `lidar_yaw = -52° = -0.908 rad`. Lidar x/y/z are still the STL estimates.
  **Confirmed:** a hand on the rover's left showed up at lidar 149° → rover **97°** (left = +90°, so 7° off, within hand placement).
- IMU yaw sign **confirmed (2026-12-15)**: a hand-turned ~90° left turn integrated to **+88.1°** (positive = left, correct).
  It then held 88.0→88.1° over 8 s at rest (about 0.01 °/s drift after calibration). No inversion is needed.
- `max_wheel_speed_mps` (0.15 estimate) and the turning response on the floor.
