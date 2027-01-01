# Zane v2 in short (1 January 2027)

## 1. How the program works

```
transmitter ─┐                                         ┌─ lidar (tall things, own position)
             ▼                                         ▼
  STM32: gyro, motors, ◄──── USB/serial ────► Pi: planner decides ~10 times a second ◄─ camera (craters, low rocks)
  tilt servo, lift + encoder                           ▲
                                                       └─ Nano: data logger + TF-Luna (new, off)
  laptop: dashboard sets every value, uploads, fetches the recording, writes the run report
```

| Part | What it does | Where |
|---|---|---|
| STM32 | Reads transmitter, gyro and lift encoder. Drives motors, tilt servo and lift. OFF / MANUAL / AUTO. Runs the dig and dump steps. Stops when the radio or the Pi is lost. | `firmware/stm32_esc` |
| Start and stop | AUTO switch starts the run, starts a crashed program again, goes on where it was | `auto_launcher.py`, `state.py` |
| Link to the STM32 | Sends speed and turns, dig and dump; gets angle, tilt and mode back | `stm_bridge.py`, `stm_link.py` |
| Where am I | Gyro for the direction, lidar and camera for the way driven, white boards and their ArUco tags against the error | `gyro_odom.py`, `cam_odom.py`, `arena.py`, `tags.py` |
| What is in the way | Lidar: tall things. Camera with a depth network: craters and low rocks on a map | `world_memory.py`, `camera_hazards.py`, `hazard_map.py` |
| Planner | Route, dig and dump points, way round everything, fence at the glass, what to do when stuck. With the tags on it turns the bucket on to the dump point | `forward_avoid.py`, `goal.py`, `escape.py`, `speed_plan.py` |
| Emergency brake | Stops before contact, whatever the planner wants | `collision_monitor_simple.yaml` |
| Battery | Reads the Nano's USB cable: the data logger's values, and the TF-Luna's distances for the camera program | `battery.py`, `firmware/nano_logger` |
| Laptop | Page to set everything, run report | `bench/dashboard.py`, `bench/run_report.py` |

The dashboard page **Logic** has 12 switches, only for what is new or still being tried. The logic that is tested and works is always on.

## 2. Map of what is not used

Only replaced drawings were deleted (31 December, still in git). Lines are counted, comments included.

| What | Lines | Where | State |
|---|---|---|---|
| Nav2, SLAM, exploring | 433 | `navigation/slam/explore.launch.py`, `nav2/slam/explore.yaml`, `bt_*.xml` | AUTO never starts it. Keep the package Nav2 on the Pi: the emergency brake comes from it |
| Odometry of the runs before the arena | 72 | `localization.launch.py`, `yalio.yaml`, `ekf.yaml` | only without `arena:=true` |
| Motors and gyro straight at the Pi | 185 | `esc_driver.py`, `mixing.py`, `imu*.yaml` | the STM32 does this now |
| Live map picture | 245 | `packages/zane_viz` | only with `view:=true` |
| Two VL53L0X | 501 | `tof.py`, `bench/tof_*.py` | left out. In simulated runs they made it worse |
| Turning to fit the start scan | 62 | `snap.py` | off. It measures by the walls, which the rules forbid |
| Old obstacle memory | 54 | `memory.py` | replaced by `world_memory.py` |
| Old backing out | 27 | `plan_reverse` in `avoid.py` | replaced by `escape.py` |
| Curves at plain corners | 33 | `corner_kind`, `blend_start`, `simplify_path`, `_blend_cmd` | works, but the route has no plain corner |
| Dig and dump on the spot | 28 | `_sequence` in `forward_avoid.py` | only for the bucket test |
| Settings nothing reads | 3 | `pivot_margin`, `arc_check`, `gap_aim_max_deg` | in the settings files |
| Tools nobody calls | 243 | `bench/bucket_run.py`, `stm_monitor.py`, `turn_centre.py`, `lift_pose.py` | by hand only |

How this was found: 12 simulated 10-minute runs with a record of every line that ran, and a search for functions that nothing calls (there are none). Of the planner's 1175 lines 891 ran. The rest is
mostly for faults: restarts, a silent camera, a lost lidar. Keep that part.

Taken off the dashboard: both VL53L0X, the TF-Luna wired to the Pi, "Prepare the Pi", the old sensor limits, the seven settings for fitting the start scan, two settings that never acted.

**Is each logic safe to switch off?** In the simulator each of the 25 planner logics was off once, alone, for two drives of 4 minutes. The rover kept driving its rounds every time and touched nothing.
Normal is 37 to 39 m in that time. Clearly less without *Special moves out of a corner* (18 m in one of the two) and without *A push goes before every limit* (29 and 34 m): both are always on. Several
switched off together was not tried.

## 3. TF-Luna, fixed, on the Nano

**Idea (yours):** the camera finds a crater. The TF-Luna confirms it, or takes it away when it saw flat sand there. It never makes a crater by itself.

**Place:** on the printed `tof_mount` with the small holder on top (`docs/SENSOR_WIRING.pdf`). Lens 19 cm high, 25° down, straight ahead. It meets flat sand 33 cm before the bumper and reads about 45 cm there.

**Wires:** pin 1 → 5 V of the Pi, pin 3 → Nano D0, pin 4 → GND of Nano and Pi. Nano by USB to the Pi: one cable for battery and distance. Pull D0 off while uploading.

**Program:** `firmware/nano_logger`, `battery.py` (reads the cable), `luna.py`, `Straight` in `hazard_map.py` (the rule), two switches on the dashboard page Logic: *read and recorded*, and *checks the camera's craters*. Both are off.

**What to expect: little.** It sees one line straight ahead. On the runs of 1 January that line met 3 of the 13 craters that came up in the way; before the others the rover had turned away already. Waiting for the sensor
would mean driving up to every real crater too. So let it record first, and switch on the second one only when the run report shows that it is right.

The version with a servo and a XIAO is not used any more. It is in git (`7787684`); its parts are still in `cad/`. In the simulator it gave no clear gain either.
