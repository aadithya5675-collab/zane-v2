# Workspace layout

Upstream packages (cloned into `src/` from `zane.repos`, plus apt) do the work.
Our packages only wire them together.

| Package | What it is | Own code |
|---|---|---|
| `zane_description` | URDF/xacro: `base_link` → `laser` frame, published by `robot_state_publisher` | none (xacro only) |
| `zane_drive` | `esc_driver` node: `/cmd_vel` → ElectroCraze pulses on GPIO 12/13 via lgpio | yes, about 100 lines + tests |
| `zane_bringup` | one launch file per layer + one config file per upstream node | launch/config only |
| `zane_viz` | `map_view` node: live top-down map in a browser at `http://<pi>:8081/` | yes, about 200 lines |

## Data flow

```
sllidar_ros2 ──/scan_raw──► laser_filters (drop rover body) ──/scan──┬─► yalio (PL-ICP) ──/odom_yalio─────┐
                                                                      ├─► slam_toolbox ──/map, TF map→odom   │
                                                                      └─► Nav2 costmaps + collision_monitor  │
ros2_mpu6050 ──/imu/mpu6050──► imu_complementary_filter ──/imu/data──────────────────────────────────────┤
                                                       robot_localization EKF ◄────────────────────────────┘
                                                       ──/odometry/filtered, TF odom→base_link
explore_lite ──goal (nearest frontier on /map)──► Nav2: Smac Hybrid-A* path (full footprint, forward only) → Regulated Pure Pursuit
        → /cmd_vel_nav → velocity_smoother → collision_monitor → /cmd_vel → zane_drive esc_driver → GPIO
```

- **Distance travelled:** yalio (PL-ICP scan matching, chosen 2026-12-20 in bench/lidar_odom) measures how the obstacles in the scan shift between frames (vx, vy).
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

## Planning and no reversing (2026-12-15, after the first motor run)
- **Planner: Smac Hybrid-A\*** (A* over x, y and heading). It checks the rover's real footprint polygon
  (0.83 × 0.46 m, bucket at the back) at every heading, so a gap is only used if the whole body fits.
  This is v1's "oriented planner" idea (commit `4168d3f`) using Nav2's stock planner.
  `DUBIN` motion = forward only. Minimum turning radius 0.3 m.
- **No reversing anywhere:**
  - The behaviour tree is `config/bt_no_reverse.xml` (the stock tree minus BackUp).
  - `behavior_server` has no backup or drive_on_heading.
  - The velocity smoother allows a minimum of 0 m/s forward.
  - `esc_driver` has `allow_reverse: false` and drops any backward command.
  - Pivot turns still spin one side backward; that is turning, not reversing.
- **Self filter:** the rover outline + **6 cm**, as v1 found (commit `6d1580f`: tyres and wires return just outside the body).
- **Live view:** `http://<pi>:8081/` shows the costmap (white obstacles, red inflation, blue unknown), the lidar scan,
  the planned path in yellow, frontiers, the footprint with a front arrow, and the distance travelled.
- **Every run is recorded** to `~/bags/run_<time>` (commands, pulses, odometry, scan, plan, TF), so the next odd move can be replayed.
