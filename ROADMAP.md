# Roadmap

One stage at a time. A stage is done only when its test passes **on the rover**, not in sim.
Custom code is allowed only where no maintained package does the job; each such piece is listed.

Target: Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy `ros-base`.

## Stage 0: Bring-up, one sensor at a time
- Keep the Pi's current OS (no reflash). First check which OS and ROS distro it runs, and that Jazzy packages install on it.
- Fix the power problem first: the Pi needs a 5 V / 5 A supply that holds up under load.
- Each sensor runs on its upstream driver:
  - `sllidar_ros2` (A2M8, Sensitivity mode)
  - MPU6050 gyro node
  - VL53L0X node
  - the chosen camera
- **Done when:** RViz shows every topic. A hand test shows directions are right (object in front appears in front; turning left gives +yaw). The result is written into the URDF.

## Stage 1: Drive and actuators
- Custom: `cmd_vel` → two ESC PWMs. Lift: pot-threshold up/down. Tilt: servo angle.
- `teleop_twist_keyboard` drives it. `twist_mux` will later arbitrate teleop vs autonomy.
- Wire a COTS E-stop that cuts battery power to all controllers, as the rules require.
- **Done when:** drives straight and pivots on sand under teleop; lift and tilt hit both ends repeatably.

## Stage 2: Odometry without encoders
- `laser_filters` crops the walls. Then `rf2o_laser_odometry` gives velocity, and the `robot_localization` EKF fuses it with the gyro yaw rate.
- **Done when:** a 3 m drive and a 90° turn each come out within a set error, measured with a tape. That limit is set on the day.

## Stage 3: Start pose by placement
- Markers are not allowed. We place the rover at a known spot and heading in the start zone; that pose is a launch parameter
  that seeds the EKF and slam_toolbox. (Custom: a few lines in the launch file.)
- **Done when:** placed by hand 5 times, the robot's arena-frame pose in RViz matches the tape-measured placement within ±5 cm / ±3°.

## Stage 4: Map and plan
- `slam_toolbox` maps the cropped scan, and Nav2 plans around boulders and the column to the excavation zone.
- The arena outline goes in as a keepout, not as a wall the robot senses.
- **Done when:** the robot reaches the excavation zone through a boulder slalom without contact.

## Stage 5: Craters and small obstacles
- The ToF gives the drop check. The camera adds a ground-plane depth check or a detector.
- Benchmark Depth Anything V2 Small (ONNX/ncnn) on the Pi before choosing it.
- Detected craters are marked lethal in the costmap.
- **Done when:** the robot stops for or routes around every test crater.

## Stage 6: Mission
- A `yasmin` state machine runs: localize → go to dig → dig → go to berm → dump → repeat.
- Every step has a timeout, and the stop command is honoured.
- **Done when:** two full cycles hands-free.

## Open decisions
- Camera choice (1 camera max for points).
- Pins for the lift driver (BTS needs 2 PWM or 1 PWM + direction, plus enable). Which ADC reads the lift pot.
- Gazebo sim of the same launch files: optional, after Stage 2.
