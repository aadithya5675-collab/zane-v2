# Research: what v1 got wrong, and what v2 reuses

Checked 2026-12-15 against the GitHub API, index.ros.org and the 2026 rulebook.
Nothing has been built or run yet. Every "USE" below still has to pass a bench test (see ROADMAP.md).

## Rules that drive the design

- **Walls** may not be used for mapping, navigation or collision avoidance, and we have to *prove* that to the judges.
  So wall points get cropped out of the scan before anything else sees it.
- **Start pose (updated rule, 2026-12-15):** ArUco/AprilTag markers are **not allowed**.
  Instead we place the rover in the start zone facing the direction we choose, so the initial pose is known by placement.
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
| PWM on Pi 5 | [Pioreactor/rpi_hardware_pwm](https://github.com/Pioreactor/rpi_hardware_pwm) | `dtoverlay=pwm-2chan`: GPIO 12/13/18/19 are the 4 hardware channels. v1 saw this fail; re-test |
| cmd_vel → ESC | Write our own (~50 lines) | No encoder-less PWM skid-steer driver exists |
| Full Lunabotics stack to learn from | [PurdueLunabotics/purdue_lunabotics](https://github.com/PurdueLunabotics/purdue_lunabotics) | Behavior, nav, SLAM, perception; built for a Jetson |
| Other Lunabotics stacks | [GOFIRST-Robotics/Lunabotics](https://github.com/GOFIRST-Robotics/Lunabotics), [Cardinal-Space-Mining/lance-2025](https://github.com/Cardinal-Space-Mining/lance-2025) | Reference only |

## Known risks

- **Sparse scene.** Once the walls are cropped, the lidar sees only about 3 boulders and the column.
  Scan matching may drift, and with no markers there is no absolute fix after the start.
  Mitigations: the gyro carries heading, and slam_toolbox loop closure on the boulders and column when they are re-seen.
- **Wall crop needs a pose.** The arena box filter works in the arena frame, so it relies on the start pose from placement
  plus odometry. If odometry drifts, the crop drifts with it; keep the crop margin generous (about 0.3 m).
- **Depth on Pi CPU** is slow: about 1 FPS for Depth Anything V2 in plain PyTorch.
  ONNX/ncnn timings are unknown, so we will benchmark before committing to it.
  Craters may be better served by the ToF plus a ground-plane check.
- **Ask the judges early** whether cropping walls in software counts as "not using walls".

## Gemini research round 1 (2026-12-15), checked

Six questions went to Gemini via `agy -p`. Every repo it cited was then checked with the GitHub API.
What Gemini got wrong or couldn't back up is marked.

### Lidar odometry in a sparse arena
- **slam_toolbox cannot be the only odometry.** It needs an `odom → base_link` transform from somewhere else.
  So Stage 2 must produce odometry before Stage 4 can map.
- **rf2o** ([MAPIRlab](https://github.com/MAPIRlab/rf2o_laser_odometry), 503★, last push 2024-01).
  Gemini called issue #43 a Jazzy build bug. In fact it is a user stuck on "Waiting for laser_scans" (a topic/config problem).
  A Jazzy build is still untested.
- **Alternative:** [AlexKaravaev/ros2_laser_scan_matcher](https://github.com/AlexKaravaev/ros2_laser_scan_matcher) (88★, 2025-08).
  It has open Jazzy build-failure issues #16 and #19 (#19 is a fix PR).
- **KISS-ICP** v1.3.0 (2026-04-26) supports Jazzy, but it is built for 3D; on a single 2D ring it is likely degenerate.
- **Agreed plan:** the scan matcher constrains x/y, and the gyro yaw rate constrains heading, fused in the EKF.
  Gemini's EKF config is a starting point. Gemini and our own risk list agree that sparse scenes are the weak spot.
  Stage 2 has to measure the drift.
- **Gemini's suggestion of visual odometry** as a backup: noted, not planned yet. It costs CPU and the one camera.

### Depth and craters on Pi 5 CPU
- Gemini says Depth Anything V2 Small runs at about 2–5 FPS with ONNX Runtime. **It gave no source for that number.**
  The only measured figure we have is about 1.1 FPS in PyTorch. Benchmark it ourselves.
- ONNX weights for Depth Anything V2 Small exist on Hugging Face as `onnx-community/depth-anything-v2-small-ONNX`.
  The export tool is [fabio-sim/Depth-Anything-ONNX](https://github.com/fabio-sim/Depth-Anything-ONNX) (450★).
  There is also an ncnn port, [futz12/ncnn_dptv2](https://github.com/futz12/ncnn_dptv2) (8★).
- MiDaS small is a fallback. [isl-org/MiDaS](https://github.com/isl-org/MiDaS) is archived.
- **Useful idea:** use the ToF reading as the scale anchor. Its spot on the ground gives true distance,
  which turns relative depth into metres. Then fit a ground plane with RANSAC: points below the plane are craters, points above are rocks.
- There is no ready ROS 2 package for this. It is a custom node (ONNX Runtime, 256 px, 4 threads), so Stage 5 accepts custom code here.

### PWM, pot ADC and BTS7960 on Pi 5
- The Pi 5 has 4 hardware PWM channels: GPIO 12/13/18/19 are channels 0–3.
  Gemini says all four need `dtoverlay=pwm-4chan` or two pwm-2chan overlays with pin parameters.
  Check `/boot/firmware/overlays/` on the Pi for which ones exist.
- The pwmchip number differs per kernel (often `pwmchip2`). Find it with `ls -l /sys/class/pwm/`.
- Gemini says the RP1 clock bug that hit v1 ("failed to get clock rate") was fixed in later 6.6 kernels.
  **Unverified.** Check the Pi's kernel version in Stage 0.
- Library: `rpi-hardware-pwm` for ESCs and servos. lgpio/gpiozero software PWM (about 1 kHz) for the BTS7960 RPWM/LPWM.
  pigpio and RPi.GPIO do not work on Pi 5.
- **Pot:** an ADS1115 on I2C bus 1 at 0x48, with the pot on 3.3 V and GND and the wiper on A0.
  This answers the open ADC question in HARDWARE.md, if we buy one.

### Drivers
- MPU6050: [kimsniper/ros2_mpu6050](https://github.com/kimsniper/ros2_mpu6050) (21★, pushed 2026-11, C++, has a calibration tool) is newer than hiwad-aziz.
  Try it first.
- VL53L0X: no maintained ROS 2 I2C driver exists. It will be a small custom rclpy node publishing `sensor_msgs/Range` on `/dev/i2c-5`.
- Gemini says the Pi 5 I2C controller handles clock stretching properly, so v1's lockups point to wiring, pull-ups or power.

### Nav2 on sand
- **Controller:** Regulated Pure Pursuit first, because it is light. Try MPPI only if CPU allows.
  The MPPI 45 % speed-up claim is real (Nav2 PR #4174).
- **Craters:** the ToF and camera detections must be published as a PointCloud2 into a costmap obstacle layer.
- **KeepoutFilter** stops *driving* near the walls but not *sensing* them. The laser_filters crop is still required.
- Run Nav2 as composed nodes to save CPU, and fit the Pi 5 active cooler.

### Competition code to learn from
| Repo | Checked | Use |
|---|---|---|
| [College-of-DuPage-Lunabotics/lunabot_ros](https://github.com/College-of-DuPage-Lunabotics/lunabot_ros) | 19★, pushed 2026-10, **has a `jazzy` branch** | Best layout reference: bringup / config / nav action servers / msgs. Their sensors (Livox 3D, RealSense) differ |
| [PurdueLunabotics/purdue_lunabotics](https://github.com/PurdueLunabotics/purdue_lunabotics) | see above | Stall/current protection for dig and dump |
| [KJdotIO/innex1-rover](https://github.com/KJdotIO/innex1-rover) | 9★, archived 2026-06, Humble | Small Python mission manager and Nav2 collision-monitor config |
| [chicagoedt/Lunabotics_2025](https://github.com/chicagoedt/Lunabotics_2025) | 2★, 2025-01 | Skip |
| "NASA-Lunabotics-UHCL-Lunar-Hawks" org | **does not exist** (Gemini error) | — |

## Gemini research round 2 (2026-12-15): every component, checked

Nine questions went to `agy -p`, one per component. Where Gemini contradicts our own rover data, **our data wins**, marked ⚠.

### Drive: ElectroCraze 20D-BD v2
- 3.3 V Pi PWM is very likely enough for its servo input. That is unverified for this exact board; bench-test it.
- Leave the BEC red wire off the Pi. Share ground. Use Normal mode, with left/right mixing done in our cmd_vel node.
- Add a 0.3 s cmd_vel watchdog that sends 1500 µs, as well as relying on the board's own signal-loss stop.
- 6 V ride-on motors run on 3S see roughly double the voltage. Cap the pulse range in software (start about 1250–1750 µs)
  and add a ramp (slew) limit. **Unknown: our motor model and stall current.** That decides whether 20 A per channel is enough for 2 motors.

### RPLIDAR A2M8
- Build `sllidar_ros2` from source and use its `create_udev_rules.sh` (gives `/dev/rplidar`). 115200 baud. The repo has `sllidar_a2m8_launch.py`.
- ⚠ Gemini says A2M8 only supports Standard/Express and that Sensitivity fails. **Our v1 rover ran A2M8 in Sensitivity and was near-blind in Standard.**
  Keep Sensitivity, and check the mode list the node prints at startup.
- **Spin-up current:** Gemini claims 1.2–1.5 A, more than the Pi 5's default 600 mA USB limit. Not checked against the datasheet.
  Fix with `usb_max_current_enable=1` plus a 5 A supply, or power the lidar from a separate 5 V regulator.
- Mount high enough to see 30–40 cm boulders but low enough not to hit sand on slopes (v1 scan plane ≈ 0.153 m). Add a sun hood and a dust shield.
- **laser_filters wall crop:** `LaserScanBoxFilter` with `box_frame: map` and `invert: true` keeps only the inside of the box.
  The box is the arena minus a margin.

### MPU6050
- `kimsniper/ros2_mpu6050` targets **Humble** (its README says so), so expect small fixes for Jazzy.
- Settings: ±250 or ±500 °/s, DLPF 20–42 Hz, 500–1000 still samples at boot for gyro bias.
- Mount on soft standoffs away from the motors. Use 4.7 kΩ pull-ups and 100 kHz I2C.
- `imu_complementary_filter` (Jazzy apt, checked) estimates gyro bias online, so prefer it over Madgwick with no magnetometer.
- **Upgrade worth considering:** BNO085 in Game Rotation Vector mode (no compass, fuses on-chip, low yaw drift) or ICM-42688-P.
  ⚠ Gemini's link to `bno08x_ros2_driver` on index.ros.org returns 404; a driver would need finding.

### VL53L0X
- 940 nm, so sunlight cuts its range a lot. Shade the sensor.
- At 45° onto sand, expect roughly 0.8–1.0 m usable range. Not measured on sand; measure it ourselves.
- Use **High Accuracy** (200 ms) rather than Long Range mode outdoors.
- Library: `adafruit-circuitpython-vl53l0x` with `adafruit-extended-bus` (`ExtendedI2C(5)`).
- Gemini says GPIO 22/23 needs the bit-banged `dtoverlay=i2c-gpio,bus=5,i2c_gpio_sda=22,i2c_gpio_scl=23`.
  Check what v1's Pi actually has in `/boot/firmware/config.txt`.
- **Better crater sensor:** VL53L5CX (8×8 zones, 45°×45° view) sees a whole strip ahead instead of one spot. Worth buying.

### Camera choice → **Lenovo USB webcam**
- It works on Ubuntu 24.04 with `ros-jazzy-usb-cam` as is. It has an IR-cut filter, so no NoIR magenta cast in daylight.
- The Pi Cam 3 NoIR needs a source-built Pi libcamera fork plus `camera_ros`, and gets a strong colour cast outdoors.
  That hurts depth models trained on normal RGB images.
- Run the webcam at 640×480 MJPEG. Depth inference at 1–3 FPS on the CPU is the bottleneck either way.

### Tilt servo (60 kg·cm, 270°) and lift
- 500–2500 µs at 50 Hz over 270°. Stall current is about 4 A at 6 V and about 6.5 A at 8.4 V,
  so it needs its **own 6–8.4 V UBEC rated ≥ 6–10 A**, fed after the E-stop, with ground shared with the Pi.
- Fix jitter with hardware PWM (sysfs / `rpi-hardware-pwm`), or offload to a PCA9685 or RP2040 if the RP1 PWM misbehaves.
- **Lift pot:** ADS1115 (0x48) or ADS1015 on I2C. Python polling gives about 100–250 Hz, which is plenty.
  Control is bang-bang with hysteresis (±2–5 % of travel). Add limit switches in the motor line at both ends.
- **Lift motor driver: IBT-2 (BTS7960)** (confirmed by the team 2026-12-15). Drive it with lgpio/gpiozero PWM
  (about 1 kHz) on RPWM for one direction and LPWM for the other, with R_EN/L_EN high.
  It needs **two PWM pins plus enables**, not one servo signal. Pin assignment is still open.

### Power, E-stop, energy logger
- **Pi 5 supply:** Pololu D36V50F5 (5 V, 5.5 A; product page checked) or an adjustable buck trimmed to 5.15 V,
  into the USB-C port with short thick leads. Set `PSU_MAX_CURRENT=5000` in the EEPROM and `usb_max_current_enable=1`.
- ⚠ Gemini didn't have the rulebook. **The rules (E-stop rule 8) explicitly allow a separate small battery that powers only the Pi**
  and bypasses the E-stop. That also removes motor brown-outs from the Pi.
- **E-stop:** a COTS mushroom button (≥ 40 mm, latching, twist or pull to reset) switching a 12 V continuous-duty contactor (40–100 A),
  with a flyback diode on the coil.
- **Order:** battery → main fuse (40–50 A) → **inline watt meter** (COTS, shows Wh) → E-stop contactor → distribution.
  The rules want the meter before the kill switch and mounted high and visible.
- Star ground at one bus bar. Put 470 µF + 0.1 µF across the motor controller input.
  Keep the I2C wires twisted and away from motor leads.
- **Energy budget:** 3S 3500 mAh ≈ 31 Wh usable. Gemini estimates about 50 Wh for 30 minutes of driving on sand, so expect about **18–21 min**.
  That is a rough estimate and depends on the motors. Measure current on the first sand drive. A bigger pack may be needed.

### Compute on a Pi 5 4 GB
- Nav2 + slam_toolbox + lidar is reported at about 70–75 % CPU and 1.5–2 GB RAM. Sources are forum and Reddit level, unverified.
- **Must:** the official active cooler, a 2–4 GB zram/swap, Nav2 composed, ONNX capped at 2 threads and 1–2 Hz.
  Build on the laptop where possible.
- Everything autonomous stays on the Pi. The laptop only gets RViz and compressed telemetry.
  Use CycloneDDS (`ros-jazzy-rmw-cyclonedds-cpp`), or Zenoh if Wi-Fi is bad.

### Simulation (optional, after Stage 2)
- Gazebo Harmonic with `gz_ros2_control` + `diff_drive_controller`, with both left and right wheels listed (that is how skid steer is done).
  Turn off its odometry transform so the sim uses lidar odometry like the real rover.
- Model craters as a heightmap. Model the ToF as a narrow range sensor pitched down.
  A small node turns "deeper than flat ground" into obstacle points.
- `lunabot_sim` is Humble/Gazebo Classic only. `articubot_one` needs porting to Harmonic.
