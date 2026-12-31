# Zane v2 in short (31 December 2026)

## 1. How the program works

```
transmitter ─┐                                         ┌─ lidar (tall things, own position)
             ▼                                         ▼
  STM32: gyro, motors, ◄──── USB/serial ────► Pi: planner decides ~10 times a second ◄─ camera (craters, low rocks)
  tilt servo, lift + encoder                           ▲
                                                       └─ TF-Luna on a servo (new, off)
  laptop: dashboard sets every value, uploads, fetches the recording, writes the run report
```

| Part | What it does | Where |
|---|---|---|
| STM32 | Reads transmitter, gyro and lift encoder. Drives motors, tilt servo and lift. OFF / MANUAL / AUTO. Runs the dig and dump steps. Stops when the radio or the Pi is lost. | `firmware/stm32_esc` |
| Start and stop | AUTO switch starts the run, starts a crashed program again, goes on where it was | `auto_launcher.py`, `state.py` |
| Link to the STM32 | Sends speed and turns, dig and dump; gets angle, tilt and mode back | `stm_bridge.py`, `stm_link.py` |
| Where am I | Gyro for the direction, lidar and camera for the way driven, white boards against the error | `gyro_odom.py`, `cam_odom.py`, `arena.py` |
| What is in the way | Lidar: tall things. Camera with a depth network: craters and low rocks on a map | `world_memory.py`, `camera_hazards.py`, `hazard_map.py` |
| Planner | Route, dig and dump points, way round everything, fence at the glass, what to do when stuck | `forward_avoid.py`, `goal.py`, `escape.py`, `speed_plan.py` |
| Emergency brake | Stops before contact, whatever the planner wants | `collision_monitor_simple.yaml` |
| Battery | Reads the XIAO's USB cable: the data logger's values, and the TF-Luna's distances for the camera program | `battery.py`, `firmware/nano_logger` |
| Laptop | Page to set everything, run report | `bench/dashboard.py`, `bench/run_report.py` |

The dashboard page **Logic** has 13 switches, only for what is new or still being tried. The logic that is tested and works is always on.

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

## 3. TF-Luna on the servo

**Idea (yours):** the camera finds a crater. The TF-Luna confirms it, or takes it away when it saw flat sand there. It never makes a crater by itself. No gyro needed: each spot is compared with the sand
beside it in the same swing.

**Place:** below the camera, in the two holes of the camera mount. Lens 18.6 cm high, 20° down, 30° to each side, 0.3 s a swing. It meets flat sand about 43 cm before the bumper. Its top is 7 cm under the lidar's
beam and 5° below the camera's picture, so it is in the way of neither.

**Parts:** bracket, head, clamp; an SG90 with its straight two-armed horn; the XIAO without header pins; six M3 × 3 brass inserts; screws 2 × M3 × 16, 2 × M3 × 12, 2 × M3 × 10; 2 cable ties. Measure your servo first: case at most 23.5 × 12.9 mm.

![The XIAO behind the TF-Luna, with its wires](../cad/luna_xiao.png)

**Wire lengths:** TF-Luna to XIAO 120 mm: 60 mm loose from its plug to the cable tie (the swing needs at most 42), the rest behind the wall. Servo signal and the GND wire 120 mm.

**Wires:** TF-Luna 1 → XIAO 5V, 3 → D7, 4 → GND, the others open. Servo signal → D3, servo plus → its own 5 V (2 A), minus → GND of both. Data logger: Nano TX → 1 kΩ → XIAO D10, 2 kΩ from D10 to GND, GND → GND. XIAO by USB to the Pi: one cable for both. Full sheet: `docs/SENSOR_WIRING.pdf`.

**Program:** `firmware/tf_scan` (XIAO), `luna.py` (reads it), `Swept` in `hazard_map.py` (the rule), two switches on the dashboard page Logic: *read and recorded*, and *checks the camera's craters*. Both are off.

**What the simulator says** (24 runs of 10 minutes, the same arenas each time; simulated sand, no real sensor yet):

| | Rounds | Craters driven into |
|---|---|---|
| Camera alone | 111 | 17 |
| With the TF-Luna taking away false craters (this is in the program) | 106 | 15 |
| The same, and also adding what it saw deep (taken out again) | 108 | 25 |
| With a perfect sensor at this place | 116 | 13 |

15 or 17 is chance, so **no clear gain yet: keep the second switch off** until recordings on real sand show that it is right. Of 72 craters it took away, 49 were false marks, 14 its own digging spots, 1 empty
sand and 8 real craters. Adding craters made it worse because the way got too narrow. Even a perfect sensor here wins little: 9 of the 17 were on the map already, and 8 were hit when the planner found no way
and drove across.

**Into service:** 1. print and fit, 2. flash the XIAO, 3. page Sensors and values, *Test the TF-Luna*, 4. switch on *read and recorded*, drive some runs in the sun, fetch the bag, 5. only if the report shows that it is right about
real craters, switch on the second one.
