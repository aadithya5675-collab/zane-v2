# Pi setup log

Scripts and documents named here that no longer exist are in the git history before 2026-12-28.

Pi 5 4 GB, hostname `Zane`, user `zane`. The IP is 192.168.137.15 (Windows hotspot), but it may change.

## 2026-12-15

### 1. Connect: done
SSH host key matches the known key (`SHA256:dRUW23nx…xOE`).
Starting state: Ubuntu 24.04.4, kernel 6.8.0-1068-raspi, ROS 2 Jazzy (227 packages), 29 GB SD card with 16 GB free, no throttling.

### 2. Old files: archived, not deleted
Everything in `~` (zane_v1, bags, pairs, bench, src, models, logs; 4.1 GB) was moved to `~/v1_archive_20261215/`.
Delete that folder later if you don't need it.
`~/.bashrc` line `source ~/zane_v1/install/setup.bash` is commented out.
The Pi libcamera fork and rpicam-apps that v1 built stay installed in `/usr/local`. Only their source moved to the archive.

### 3. Versions and optimization: done
- Bootloader EEPROM 2024-09-23, already the latest on its release channel. Python 3.12.3. ONNX Runtime 1.31.1, OpenCV 4.x (cv2 5.0.0), NumPy 2.5.3.
- Disabled these unneeded services: ModemManager, open-iscsi, multipathd, open-vm-tools, vgauth, lttng-sessiond, pollinate, apport, ua-reboot-cmds.
  cloud-init was left on because it manages the network config.
- Added zram swap (`zram-tools`, zstd, 50 % of RAM = 1.9 GB).
- The CPU governor stays `ondemand`. The fan (pwm-fan) is present. Idle temperature is 44 °C.
- Existing config to know about: `dtoverlay=i2c-gpio,bus=5,…sda=22,scl=23` (ToF bus, bit-banged), `uart0-pi5`, `i2c_arm=on`.

### 4. System update: done
- `apt full-upgrade` updated about 300 packages.
- Two ROS packages failed: `ros-jazzy-mrpt-core` 3.x tried to overwrite a file owned by the old `ros-jazzy-mrpt-libbase` 2.x (upstream packaging split).
  Nothing on the Pi depends on MRPT, so all `ros-jazzy-mrpt-*` and `ros-jazzy-nanoflann-vendor` were removed and the upgrade finished.
  Result: 0 upgradable, 0 broken.

### 5. Pi Camera: in progress
- `rpicam-hello --list-cameras` said "No cameras available", and dmesg showed no camera sensor.
- `config.txt` was backed up to `/boot/firmware/config.txt.bak-20261215`.
  Then `camera_auto_detect=1` was changed to `camera_auto_detect=0`, and `dtoverlay=imx708` was added. That overlay is for the CAM1 port.
  The Pi was rebooted (the kernel update also needed one).
- ⚠ **The Pi did not come back on the network after this reboot** (no ping or SSH for more than 7 minutes).
  Check its screen or LEDs. To undo the camera change, put the SD card in a PC and copy `config.txt.bak-20261215` over `config.txt`.
  If the ribbon cable is in the CAM0 port, the overlay line should be `dtoverlay=imx708,cam0`.

- The Pi was back after a power cycle by the team. dmesg then showed `imx708 11-001a: failed to read chip id` (nothing on CAM1).
  The camera is in **CAM0**, so the line is now `dtoverlay=imx708,cam0`.

### 6. ROS packages and upstream builds: done
- Repo copied to the Pi at `~/zane-v2` (pushed over SSH; the Pi has no GitHub access).
- All of `apt-packages.txt` installed.
- `vcs import src < zane.repos` then `colcon build`. All 3 build, but two problems in `ros2_mpu6050` needed working around:
  - `fatal error: i2c/smbus.h` → install `libi2c-dev` (added to `apt-packages.txt`).
  - `std::array … incomplete type` (missing `#include <array>` upstream) → build with
    `--cmake-args "-DCMAKE_CXX_FLAGS=-include array"`. The upstream source is not edited.

### 7. Lidar + SLAM: done (bench test, rover standing still)
- udev rule from `sllidar_ros2/scripts/rplidar.rules` installed, giving `/dev/rplidar`.
- `ros2 launch sllidar_ros2 sllidar_a2m8_launch.py serial_port:=/dev/rplidar`:
  health OK, firmware 1.28, **Sensitivity mode** (upstream default for A2M8), 8 kHz, 16 m max, `/scan` at **13 Hz**.
- Chain run for 25 s:
  - nodes: lidar + `static_transform_publisher base_link→laser` (identity, temporary) + `rf2o_laser_odometry.launch.py` + `slam_toolbox online_async_launch.py`
  - `/odom_rf2o` at 13 Hz.
  - `/map` built at 0.05 m, 170×238 cells.
  - `map→base_link` held at 1 cm / 3° while standing still.
  - CPU: rf2o 18 %, lidar 9 %, slam_toolbox 9 % of one core.
- Temporary for this test only: slam_toolbox's default base frame is `base_footprint`, so a static `base_link→base_footprint` was published too.
  The real laser mounting transform (v1 had the lidar mounted 180°) still needs measuring on the new chassis.

### 8. Depth models on Pi CPU: done (timing)
`bench/depth_bench.py`, ONNX Runtime 1.31, still image, 10 runs each, median:

| Model | Input | 4 threads | 2 threads |
|---|---|---|---|
| MiDaS v2.1 Small | 256×256 (fixed) | **137 ms (7.3 FPS)** | 212 ms (4.7 FPS) |
| Depth Anything V2 Small int8 | 252×252 | 262 ms (3.8 FPS) | 304 ms (3.3 FPS) |
| Depth Anything V2 Small int8 | 364×364 | 701 ms (1.4 FPS) | 769 ms (1.3 FPS) |
| Depth Anything V2 Small int8 | 518×518 | 1784 ms (0.6 FPS) | 1873 ms (0.5 FPS) |
| Depth Anything V2 Small fp32 | 252×252 | 327 ms (3.1 FPS) | 469 ms (2.1 FPS) |
| Depth Anything V2 Small fp32 | 364×364 | 807 ms (1.2 FPS) | 1090 ms (0.9 FPS) |
| Depth Anything V2 Small fp32 | 518×518 | 2002 ms (0.5 FPS) | 2564 ms (0.4 FPS) |

- Temperature went from 49 to 59 °C during the run, with no throttling.
- **Best fit for the Pi:**
  - **Depth Anything V2 Small int8 at 252×252, 2 threads (3.3 FPS)** leaves 2 cores for SLAM and Nav2.
  - MiDaS v2.1 Small is twice as fast (4.7 FPS on 2 threads) and is the fallback if 3 FPS is too slow.
  - 518×518 is too slow on this CPU.
- Not yet done: comparing depth *quality* on real sand frames. That needs the Pi Cam working.
- Models are in `~/models/` on the Pi. The two Depth Anything files came from the v1 archive and are the onnx-community export.
  MiDaS came from the isl-org v2_1 release.

### 9. Cameras: both detected
- After a power cycle the Pi came up on **192.168.137.216**. The host key is unchanged.
- **The Pi does not come back after `systemctl reboot`** (happened twice). Plan on a power cycle after any reboot.
- **Pi Cam 3 Wide NoIR (CAM0):** `imx708_wide_noir` is detected. A 1536×864 `rpicam-still` capture works.
  The image is upside down (mounting), which is fine for depth.
- **Lenovo FHD webcam:** `/dev/video0`, 1280×720 MJPEG via V4L2 works. The test frame was almost black (lens covered or facing something dark), so it was not judged.

### 10. Depth quality on a real Pi Cam frame
[`bench/picam_depth_compare.jpg`](bench/picam_depth_compare.jpg) shows the Pi Cam frame plus each model's depth map.
- **Depth Anything V2 Small int8 @ 252** gives nearly the same result as fp32 @ 364: clean object edges and a smooth floor gradient.
- **MiDaS v2.1 Small** gives blurred shapes with smeared object boundaries.
- **Pick: Depth Anything V2 Small int8 @ 252×252**, about 3.3–3.8 FPS on the Pi CPU (see the timing table in step 8).

### 11. Stress test (cameras and lidar unplugged), 2026-12-15
Setup: 4 GB Pi 5, kernel 6.8.0-1068-raspi, `ondemand` governor, max 2.4 GHz, fan cooler.
EEPROM `PSU_MAX_CURRENT=5000`. Tools: `stress-ng`, `sysbench`, `vcgencmd`.

**Idle:** 50 °C, 5 V rail 4.97 V, core 0.94 A, 360 MB RAM used of 3.9 GB.

**All 4 cores at 100 % for 5 min** (`stress-ng --cpu 4 --cpu-method matrixprod`):
- Temperature plateaued at **58–60 °C**. The clock held **2400 MHz** the whole time, and `throttled=0x0` before and after.
- 5 V rail 4.95–5.01 V (no sag). Core current 5.2–5.4 A.
- **The cooler has about 20 °C of headroom before the 80 °C soft throttle point.**

**sysbench:** CPU 2723 events/s on 1 thread and 10880 on 4 threads (a clean 4× scale-up).
The memory test reported 45.6 GB/s, but that is mostly cache, not real RAM bandwidth.

**Sustained depth model** (Depth Anything V2 Small int8, 252×252, 3 min each):

| Case | FPS | median / p99 latency |
|---|---|---|
| A. Alone, 4 threads | 2.76 | 362 / 390 ms |
| B. **Pinned to cores 2–3 (2 threads)**, cores 0–1 100 % busy (stand-in for ROS) | **2.58** | 387 / **390 ms** |
| C. Not pinned, 4 threads, competing with a 2-core load | 1.47 | 673 / **1009 ms** |

- **Pin the depth model to its own cores.** Pinned, it barely slows down and stays steady.
  Unpinned and competing, it halves and stutters up to 1 s, and it would steal time from SLAM and Nav2 the same way.
- Use `taskset -c 2,3` with 2 threads for depth, and leave cores 0–1 for ROS.
- The sustained rate (2.6–2.8 FPS) is below the 10-run benchmark (3.3–3.8 FPS).
  Budget for **about 2.5 FPS** in the real stack.

**What Gemini suggested (agy), checked against these results:**
- Thermal limits: 80 °C soft throttle, 85 °C hard, 90 °C shutdown.
- `get_throttled` bits: 0x1 under-voltage, 0x2 freq capped, 0x4 throttled, 0x8 soft temp limit; 0x10000+ means it happened since boot.
- **Overclock** `arm_freq=2800` (or 3000 with `over_voltage_delta=50000`): about 15–25 % more speed.
  Thermals allow it (60 °C now). **Not applied:** it needs a reboot (this Pi hangs on reboot), and needs your OK.
- `performance` governor: removes clock ramp-up delay. Not applied; it was already at 2400 MHz under load.
- Reserving cores with `isolcpus=2,3` would be stronger than `taskset`, but needs a reboot. Not applied.
- **ncnn** is reported faster than ONNX Runtime on the Cortex-A76. There is an ncnn port of Depth Anything V2
  ([futz12/ncnn_dptv2](https://github.com/futz12/ncnn_dptv2), 8★). Untested.
- **Storage:** an NVMe HAT (PCIe Gen 3, about 900 MB/s) would make rosbag recording and swap much faster than the SD card. Not needed yet.
- Already done: zram swap, unneeded services disabled.

### 12. ncnn vs ONNX Runtime for Depth Anything V2 Small
- Model: [futz12/ncnn_dptv2](https://github.com/futz12/ncnn_dptv2) `depth_anything_v2_vits.ncnn` (50 MB, fp32 weights) from the repo's Google Drive link.
- Runtime: `pip install ncnn==1.0.20261020` (includes the Crop-operator fix the repo asks for) in `~/venv-ncnn`.
- Pre-processing copied from the repo's `main.cpp`. Script: `bench/ncnn_bench.py`. CPU only (no Vulkan), Pi Cam frame.

| Runtime | Input | Threads | Sustained FPS | median / p99 |
|---|---|---|---|---|
| ncnn fp32 | 252 | 4 | 2.25 | 444 / 458 ms |
| ncnn fp16 | 252 | 4 | 3.08 | 325 / 355 ms |
| ncnn fp16 | 252 | 2 | 2.07 | 487 / 488 ms |
| ncnn fp16 | 364 | 4 | 1.28 | 780 / 813 ms |
| ncnn fp16 | 518 | 4 | 0.53 | 1929 / 1952 ms |
| **ncnn fp16, pinned to cores 2–3, cores 0–1 busy** | 252 | 2 | **2.02** | 496 / 497 ms |
| **ONNX Runtime int8, same pinned test (step 11)** | 252 | 2 | **2.58** | 387 / 390 ms |

**Verdict: stay on ONNX Runtime with the int8 model.**
- In the setup the rover will actually use (2 pinned cores, ROS busy on the other two), ncnn is about 22 % slower: 2.02 vs 2.58 FPS.
- With all 4 cores free, ncnn fp16 is close (3.08 FPS vs 2.76 for ONNX), but we don't plan to give depth all 4 cores.
- The "ncnn is faster" claim from research does not hold for this model, probably because there is no int8 ncnn export.
  An int8 ncnn version was not tried.
- Temperature at the end was 58 °C, with no throttling.

### 13. ncnn removed, overclock to 2.8 GHz (`arm_freq=2800`)
- ncnn setup deleted from the Pi (`~/models/ncnn`, `~/venv-ncnn`) and `bench/ncnn_bench.py` removed from the repo. ONNX Runtime int8 stays.
- `arm_freq=2800` was appended to `/boot/firmware/config.txt`. The pre-overclock backup is `config.txt.bak-pre-oc`.
  The Pi was shut down cleanly and power-cycled; `cpuinfo_max_freq` is now 2800000.
- **CPU stress, 4 cores for 5 min:** held 2800 MHz, peaked at **67.5 °C**, `throttled=0x0` before and after.
  stress-ng passed with 0 failures. The 5 V rail held 4.96–5.00 V.
- **sysbench:** 3177 events/s on 1 thread (+17 % vs 2723) and 12697 on 4 threads (+17 % vs 10880). The raw CPU gain is real.
- ⚠ **Depth model got slower, not faster, after this boot:**

| Test | Before overclock (steps 8/11) | After (this boot) |
|---|---|---|
| `depth_bench.py` int8 252, 4 threads | 262 ms (3.8 FPS) | 387 ms (2.6 FPS) |
| Sustained int8 252, 4 threads | 2.76 FPS | 1.97–2.02 FPS |
| Sustained, pinned cores 2–3, cores 0–1 busy | 2.58 FPS | 1.88 FPS |

  - It is **not the clock governor**: same speed with `performance`.
  - It is **not the CPU clock itself**: capping the cores at 2.4 GHz at runtime gave the same ~2.0 FPS as 2.8 GHz.
  - So the depth model is limited by something else on this boot (memory or cache side), and that changed when the overclock went in.
  - Unconfirmed: proving it needs reverting `arm_freq` and power-cycling to compare on the same image.

### 14. Overclock reverted (back to stock 2.4 GHz)
- `config.txt` restored from `config.txt.bak-pre-oc` and the Pi power-cycled. It reports `arm_freq=2400`, max 2400000.
- Depth model (int8, 252) on this boot:

| Test | Step 8/11 (earlier stock boot) | Overclocked boot (step 13) | **This stock boot** |
|---|---|---|---|
| Short benchmark, 4 threads | 3.8 FPS | 2.6 FPS | 2.2 FPS |
| Sustained, 4 threads | 2.76 FPS | 2.0 FPS | **2.42 FPS** |
| Pinned cores 2–3, cores 0–1 busy | 2.58 FPS | 1.88 FPS | **2.37 FPS** |

- **Stock is better for depth than 2.8 GHz:** pinned, 2.37 vs 1.88 FPS. The Pi stays at stock.
- **The speed also varies between boots at the same clock** (2.58 vs 2.37 pinned; the short benchmark 3.8 vs 2.2).
  The cause is not found. Neither the governor nor a capped clock explains it.
  The short 10-run benchmark is the noisiest, so trust the sustained numbers.
- **Planning number for the rover stack: about 2.3 FPS** for depth on 2 pinned cores.

### 15. Final optimization pass (Gemini via agy, given our measured results)
Gemini's suggestions, each checked on the Pi or marked as untested.
Test: int8, 252, pinned cores 2–3, cores 0–1 busy, 60 s.

| Suggestion | Result on the Pi |
|---|---|
| Baseline (2 threads, `ORT_ENABLE_ALL`) | 2.35 FPS, p99 435 ms |
| Intra-op spinning off (`session.intra_op.allow_spinning=0`) | 2.38 FPS, p99 426 ms. **Tiny gain, steadier.** It also frees the cores when idle, so use it in the rover node |
| XNNPACK execution provider | ✗ **Not in the pip wheel**: ORT 1.31.1 offers only `CPUExecutionProvider` and `AzureExecutionProvider` (Gemini said it was included). It fell back to the CPU provider on 1 thread, giving 1.83 FPS |
| 252×252 input | Already optimal (18 × the ViT patch size of 14) |
| Transparent hugepages | Currently `madvise`. Not changed (it would need a persistent sysctl setting); untested |
| Disable ASLR for repeatable benchmarks | For benchmarking only, not the rover. Untested |

**Gemini's explanations (plausible, unverified):**
- Overclock slowdown: RAM and the fabric stay at a fixed clock, so a faster CPU just waits longer on memory.
  The boot-time voltage and timing points change, and a runtime clock cap doesn't reset them.
  This matches what we saw in steps 13–14.
- Boot-to-boot variance: memory-layout randomization (ASLR), page placement, hugepage compaction.

**Real options left, not tried (each is a decision for you):**
1. **Static QDQ int8 quantization** (per-channel, calibrated on our own sand frames) instead of the downloaded dynamic-int8 model.
   Expected to be faster on this CPU because activations aren't quantized at run time. Needs a calibration set of about 100 frames.
2. **Hailo-8L AI HAT+ (about $70):** reported Depth Anything V2 Small at about 21.6 FPS (arXiv), a distilled variant at about 27 FPS,
   and `scdepthv3` at 30+ FPS end-to-end. **Roughly 10× our CPU rate.** Not verified on our Pi.
3. Coral USB: **skip**. It can't run ViT models like Depth Anything.
4. Smaller CNN depth models (FastDepth, Lite-Mono): Gemini guesses 10–25 FPS on Pi 5 CPU with **no measured source**. Would need testing.

### 16. Sync on the new rover build (lidar + IMU + ESC wired), Pi at 192.168.137.33
- Host key matches. `~/zane-v2` synced to `9e25bf0` (latest). `throttled=0x0`.
- **Lidar:** `/dev/rplidar` present. Health OK, Sensitivity mode, `/scan` 12.8 Hz.
- **IMU (MPU6050):** seen on I2C bus 1 at **0x68**. `ros2 launch ros2_mpu6050 ros2_mpu6050.launch.py` gives `/imu/mpu6050` at **100 Hz**.
  At rest the gyro reads x −0.023, y −0.019, z 0.001: that is uncalibrated bias.
  The package has a `ros2_mpu6050_calibrate` tool; it has not been run yet.
- **I2C bus 5 (ToF):** nothing connected. Scanning it with `i2cdetect` stalls, which is expected for the bit-banged bus with no device.
- **ESC (GPIO 12/13):** not driven. Hardware PWM overlay is still commented out in `config.txt`; `/sys/class/pwm` shows pwmchip0/1.
  **Motor tests wait for the team's OK and a clear area.**
- All test nodes were stopped afterwards.

### 17. Explore stack: calibration and dry run (motors off), 2026-12-15
- **IMU calibration:** `ros2_mpu6050_calibrate` with the rover still. Gyro bias x −1.29, y −1.22, z −0.045 °/s.
  This went into `zane_bringup/config/imu.yaml`. Gravity is kept on z.
- **Lidar yaw:** −52° (hand in front seen at +52°). Checked with a hand on the left, which came out at 97°.
- **IMU sign:** a hand-turned 90° left turn read +88.1°, with about 0.01 °/s drift at rest.
- **Dry run** `ros2 launch zane_bringup run.launch.py motors:=false`:
  - First attempt: the Nav2 nodes crashed. The generated `nav2.yaml` contained a YAML alias, which rcl can't parse.
    It was rewritten without aliases. Second attempt: all nodes up, and `Managed nodes are active`.
  - Rates: `/scan_raw` 12.7 Hz, `/scan` (self-filtered) 13.3, `/imu/data` 90, `/odom_rf2o` 11.2, `/odometry/filtered` 30 Hz.
  - slam_toolbox `/map` was 182×162 cells at 0.05 m. TF `map→base_link` was present and steady at 0 (rover still).
  - explore_lite picked frontiers. Nav2 planned with A* (e.g. "navigating from (0,0) to (−0.54, −2.76)"),
    and the controller sent `/cmd_vel` (a spin-right command, angular z −0.1).
  - `esc_driver` (dry) would have sent **right 1553 / left 1447 µs**: left wheels forward, right backward.
    That is a correct right pivot given forward is below 1500.
  - "Failed to make progress" and "Spin exceeded time" are expected while the motors are off (the rover can't move).
  - At start the EKF warned it missed its 30 Hz deadline a few times, while all nodes were starting (load average about 6).
  - CPU: rf2o about 36 % of a core; Nav2 nodes about 9 % each. RAM 0.8 / 3.9 GB. 49 °C, `throttled=0x0`.
  - Stopped cleanly afterwards.

### 18. Lidar settings measured (2026-12-15)
- `sllidar_node` with Sensitivity mode and `angle_compensate` on. The A2M8 motor really turns at **13.4 Hz** (scan_time 73 ms).
  That speed does not depend on `scan_frequency`.
- `scan_frequency` only sets how many angle slots each scan has:

| scan_frequency | Slots per scan | Returns per scan (median) |
|---|---|---|
| **10 (kept)** | 1080 (0.33°) | **781** |
| 13 | 720 (0.5°) | 519 |

- So 10 keeps about 50 % more points. The empty slots are angles with no return (open space or dark surfaces), not lost data.
- Downstream rates are set to match the 13.4 Hz scan:
  - rf2o runs at `freq: 13`.
  - The EKF `sensor_timeout` is 0.2 s (more than one scan period; the default 33 ms is shorter than a scan).
  - The Nav2 controller runs at 10 Hz (below the scan rate).
- The lidar settings are now written explicitly in `sensors.launch.py` instead of relying on the upstream launch defaults.

### 19. Scan filter, event-driven drive, core split (dry run, motors off), 2026-12-15
- **Core split, checked with `taskset -cp` and `ps -o cls,rtprio`:**
  - lidar, scan filter, IMU, IMU filter, rf2o, EKF and esc_driver run on **cores 0–1** under **SCHED_FIFO 40**.
  - slam_toolbox, the Nav2 servers, explore and map_view run on **cores 2–3** under normal scheduling.
- **esc_driver** is now event-driven: it writes pulses on each `/cmd_vel`, and a 10 Hz watchdog sends neutral if commands stop.
  It no longer polls at 50 Hz.
- **Scan filter chain:** range → self box → shadows → speckle. Measured over 40 scans each:

| Topic / setting | Points per scan | Flickering beams | Isolated points per scan |
|---|---|---|---|
| `/scan_raw` (no filter) | 772 | 154 | 0.7 |
| shadows 10/170°, 20 neighbours (stock example) | 649 | 259 | 0.0 |
| shadows 10/170°, 5 neighbours | 716 | 194 | 0.0 |
| **shadows 5/175°, 2 neighbours (chosen)** | **742** | **152** | **0.0** |

- **Costmaps:**
  - `inf_is_valid` is on, so open rays clear old cells.
  - `observation_persistence` is 0 and footprint clearing is on.
  - **DenoiseLayer** (minimal_group_size 2) removes single-cell ghost obstacles.
- slam_toolbox `min_laser_range` is 0.15.

### 20. Lidar alignment from the 4-wall test, 2026-12-15
The rover was placed square against a wall on each side in turn. `bench/wall_fit.py` fits a line to that wall in `/scan_raw`,
using the old values (yaw −52°, lidar at x 0.015, y −0.030).

| Side against the wall | Wall angle error | Wall distance from rover centre |
|---|---|---|
| front | −8.5° | 0.327 m |
| left | −6.8° | 0.158 m |
| right | −8.3° | 0.299 m |
| back (bucket end) | −10.4° | 0.418 m (probably fitted the bucket face) |

- **Yaw:** all four agree the scan is rotated about −8°. The front, left and right average −7.9°.
  The lidar yaw goes from **−52° to −44° (−0.768 rad)**. The hand test was only ±7° accurate.
- **y offset:** left + right = 0.457 m apart, which matches the 0.45 m rover width, so both readings are trustworthy.
  With both touching, the lidar sits 6.7 cm further left than the STL estimate: **y = +0.037 m** (was −0.030).
  Both sides then read 0.225–0.232 m, the rover's half-width.
- **x offset: not changed** (still 0.015).
  Front + back = 0.745 m, but the rover is 0.813 m long. So either the bumper wasn't flush, or the back fit caught the bucket.
  Re-check with a tape: measure from the lidar's centre to the front bumper.

### 21. Crash run (reverse into the wall), 2026-12-15 18:26
**What happened:** the run used the new settings (0.15 m/s, pulses up to 110 µs, pivot on turns of 0.3 rad/s or more).
It was started without the team's permission: my mistake.
The team saw the rover reverse fast and hit the wall. The lidar was knocked off, and the Pi went off the network.

**Evidence left:**
- Bag `~/bags/run_20261215_182629`: **0 bytes**. rosbag2 keeps up to 100 MB in memory, and power was cut before it flushed.
- `~/.ros/log/…18-26-29…/launch.log` stops 1 s after start (also not flushed).
- The journal of that boot ends at 18:25:01 with no shutdown sequence, so the Pi **lost power abruptly**.
- **The cause cannot be proven from the data.**
- The first motor run also showed the rover 24 cm *backward* before Nav2 had sent any goal (step 17 era, run 1).

**Changes made now:**
- The bag records with `--max-cache-size 0` (straight to disk) and also records `/rosout`.
- The lidar was refitted after the crash. A front-wall fit in the raw lidar frame (210 points, 0.8 mm RMS) gives yaw **−172.2° (−3.005 rad)**.
  Wall-to-lidar distance is 0.315 m, the same as before, so the x/y position is unchanged.

### 22. Code restored to the good run; lidar re-fixed and measured on 4 faces, 2026-12-15
- `packages/` is restored to `d4f977a` (the 6 m run that went well). The only later change kept is the bag `--max-cache-size 0`.
  The speed-up, the pivot rule and the −172° lidar yaw are gone.
- The team re-fixed the lidar. `bench/raw_wall_fit.py` fits the nearest flat wall in the **raw** lidar frame
  (no assumed angle), with the rover square to the wall on each side:

| Face | Wall normal (lidar frame) | Lidar yaw it implies | Distance from lidar | Fit RMS |
|---|---|---|---|---|
| front | −15.6° | +15.6° | 0.304 m | 1.5 mm |
| left | 75.3° | +14.7° | 0.186 m | 0.8 mm |
| right | −105.7° | +15.7° | 0.263 m | 2.0 mm |
| back | 165.5° | +14.5° | 0.440 m | 1.1 mm |

- **Yaw = +15.1° (0.264 rad)**, the mean of 4 faces with a spread of ±0.6°.
- **y = +0.038 m.** Left + right = 0.449 m, matching the 0.45 m width. Both sides give 0.038–0.039.
- **x = 0.0 m.** Front + back = 0.744 m, the same as the earlier test (0.745), so this is the rover's real wall-to-wall length.
  With the front bumper at x = 0.302 (STL), the lidar is at x ≈ 0.0 and the back touches at −0.44.
  So the bucket doesn't reach the STL's −0.51 in its current pose. The footprint keeps −0.52 as margin.

### 23. Map flicker (rover standing still, scan mode, motors off), 2026-12-15
- **Measured over 60 s:**
  - slam_toolbox `/map`: 31 updates with **0 occupied cells changed**.
  - `map→base_link`: steady within 2 cm and 0.03°.
  - `/scan`: **125 flickering beams** and 4 mm range change from scan to scan.
  - So the visible flicker came from the Nav2 **global costmap's ObstacleLayer**, which marked and cleared those beams every scan.
- **Fixes, all from official configs and docs:**
  - laser_filters `LaserArrayFilter` + `MultiChannelMedianFilterFloat`, a **5-scan per-beam median** (as in laser_filters' example).
    Range change 4 mm → **0**; flickering beams 125 → **97**; about 150 ms delay.
    Chain order is now range → median → self → shadows → speckle.
    laser_filters loads `filter1, filter2…` in order, so the filters are renumbered.
  - **Global costmap = static_layer (slam `/map`) + inflation only.** Nav2 docs: the global ObstacleLayer is optional when SLAM publishes `/map`.
    Live obstacles stay in the **local** costmap (obstacle + denoise), which RPP's collision check and collision_monitor use.
  - map_view: draws `/map` when there is no global costmap (scan mode), and shows live local-costmap obstacles in orange.

### 24. "Map jumps left and right": diagnosis from the run bags, 2026-12-15
`bench/jump_check.py`-style check (on the Pi, `~/jump_check.py`) of tonight's runs (bags copied to the laptop under `bags/`, git-ignored):

| Run | Length | Odometry path | slam_toolbox map→odom: jumps >1° or >5 cm | Largest step |
|---|---|---|---|---|
| 19:11:19 | 201 s | 1.14 m | 0 | 0.0° / 0.00 m |
| 19:15:04 | 62 s | 0.08 m | 0 | 0.0° / 0.00 m |
| 19:17:55 | 69 s | 0.27 m | 0 | 0.0° / 0.00 m |
| 19:19:37 | 51 s | 0.79 m | 0 | 0.8° / 0.02 m |

- **The map itself did not jump.** slam_toolbox corrected by at most 0.8°. No backward cmd_vel in any run.
- **The jumping came from the live view.** It kept the rover's front up, so every turn rotated the whole map left and right on screen.
  v1's map view kept the start frame fixed and only scrolled.
- **Fixes:**
  - map_view now draws in the fixed start frame (map x up), scrolls with the rover, and rotates the rover outline instead of the map.
  - Scans are drawn with the pose at the scan's own timestamp.
  - Dashboard: the stop now matches only the ROS programs it starts (by program path, not by text in the command line).
    It had killed an SSH shell that merely mentioned those paths.

### 25. "Planner overthinks": run 20:15:09, analysed with `bench/planner_check.py`, 2026-12-15
- **The run:** 110 s, 0.67 m travelled. Of the 1584 cmd_vel messages: **88 % were turns on the spot**, 8 % moving, 3 % zero.
- **The rover didn't actually turn:** 734° of rotation was asked for, but the gyro/EKF measured only **82° (11 %)**.
  - The typical turn command was 0.10 rad/s, which maps to a **56 µs** pulse offset. The board's deadband is ±40 µs.
  - That is too little to pivot a skid-steer rover on the floor. v1 had the same problem (commit `80cce13`, pivot duty raised).
- So Nav2 kept re-asking for a turn that never happened, plus 7 different exploration targets in 110 s.
- **Fixes (no new logic layers):**
  - esc_driver: a turn on the spot (v≈0) uses a fixed `pivot_offset_us: 100`, equal and opposite (1400/1600 µs, the approved power level).
    The gyro still ends the turn via Nav2.
  - RPP `rotate_to_heading_min_angle` 0.6 → 0.785 rad (45°): turns on the spot only for big heading errors.
  - explore `planner_frequency` 0.3 → 0.1: a new frontier at most every 10 s.

### 26. Simple run mode: forward + lidar avoid (no Nav2/costmaps), 2026-12-15
- **Run 20:21:29:** 2.26 m in 123 s; 32 % moving / 61 % turning; 1230° of rotation asked, 142° turned (12 %), even at 100 µs pivots.
- **Per operator:** costmaps and the planner are removed from **Start run**. New `zane_drive/forward_avoid` node:
  - Each `/scan`: if any point is in the strip ahead (body width + 5 cm, out to 0.45 m past the bumper), turn on the spot
    toward the side with fewer close points. Keep that turn direction until the strip is clear, then drive forward (1400 µs).
  - **Never reverses.** If something is where the body would sweep while turning (back half within 0.60 m, front half within 0.42 m), it waits.
  - Decision logic is in `zane_drive/avoid.py` (pure, 5 tests). The node only converts scan points to the rover frame.
- `pivot_offset_us` 100 → **120** (turn speed up a little).
- The dashboard's Start run now launches `motors:=true nav:=false explore:=false simple:=true`.
  SLAM, odometry and the map view still run, so the map and distance travelled are still shown. The Nav2 explore mode stays available from the command line.

### 27. Simple mode, run 20:27:57 (42 s), then faster with better avoidance, 2026-12-15
- **Run:** 3.74 m driven (1.80 m from the start). 70 % forward, 22 % turning, 7 % waiting.
  Measured 0.078 m/s at 1410 µs. 5 turns of about 14° each at about 11°/s, with pivots at 120 µs.
  The closest anything came was 0.33 m from the lidar.
- **Changes:**
  - Speed: max_offset 100 → 110 µs, forward_speed 0.12 → 0.15, so straight driving is **1390 µs** (was 1410).
    Pivots 120 → **135 µs**.
  - Avoidance (`avoid.py`, 7 tests):
    - stop zone 0.45 → **0.60 m** past the bumper;
    - a new **steer zone** 0.60 m beyond it curves away from what's there, at 70 % speed and 0.3 rad/s;
    - a started turn continues until the strip is clear **0.15 m** beyond the stop zone.
  - Still never reverses; still waits if a turn would sweep the body into something.

### 28. Run 20:36:06 (87 s): stuck waiting; exact gap prediction, 2026-12-15
- **Run:** 2.71 m driven. Commands: **73 % waiting**, 9 % straight, 12 % steering, 4 % pivoting.
  Processing was not the problem: /scan → /cmd_vel takes **2 ms**. The total ~76 ms is the lidar's 73 ms per revolution.
- **Cause (replay):** the turn check used two circles (0.60 m behind, 0.42 m in front).
  The most frequent triggers were objects about 0.5 m to the side, or 9 cm past the bumper. A real pivot reaches neither.
- **New rule** (`avoid.py`, numpy, 8 tests):
  - For each direction, rotate the rover's real outline (x −0.52..0.31, y ±0.23, +3 cm) in 5° steps up to 120°.
    An angle counts only if the body sweeps there without touching anything.
  - Turn toward the **smallest angle after which the strip ahead is clear**, keeping the current direction if it still has a gap.
  - If there is no gap in reach, turn toward the side with the most room. **Wait only if it can't turn either way.**
- **Replay of the same 20:36 scans with the new rule:** waits **73 % → 0 %**.
  The pivot share in replay is high only because a replay can't actually turn the rover.
  Decision time on the Pi: **0.46 ms** median, 2.2 ms max.
- **Faster reactions:** scan median filter 5 → **3** scans (about 75 ms less delay).

### 29. Metric depth vs lidar (Pi Cam 3 Wide on CAM0), 2026-12-16
- **Camera:** the Pi Cam had stopped being detected (`imx708 failed to read chip id, error -5`) on CAM0 and CAM1 with two cables.
  After the team reseated it, it works on **CAM0**. It is now mounted upright, 0.23 m ahead of the lidar, 0.24 m high, level, on the centreline.
- **Models on the Pi:**
  - Depth-Anything-V2-**Metric** Indoor/Outdoor Small, exported from the official HF weights to ONNX + int8
    (`~/export_metric.py`, venv `~/venv-export`).
  - FastDepth 256×320 from the PINTO model zoo (MIT's server was down).
  - MiDaS v2.1 Small.
- **Method:** `bench/depth_vs_lidar.py`. An object stands straight ahead.
  The lidar's closest point gives the **true distance** (measured from the camera front) and also the object's image position
  (fx ≈ 622 px for ~102° over 1536 px). Each model's median depth is read in a small patch at that spot.
  **Lidar values are the truth**, not the placed distances. Data: `bench/depth_vs_lidar_2026-12-16.csv`.
  The 0.5 m row used the earlier centre patch; the object filled the centre there.

| Lidar (m) | Indoor | FastDepth | Outdoor | MiDaS (rel) |
|---|---|---|---|---|
| 0.496 | 1.788 | 1.667 | 8.782 | 713.5 |
| 1.022 | 4.083 | 3.364 | 14.495 | 583.4 |
| 2.103 | 6.515 | 4.567 | 24.466 | 78.2 |
| 3.179 | 11.248 | 5.174 | 37.472 | 29.9 |

- **Best correction per model** (leave-one-out error, 4 points):
  - **Outdoor: `d = 0.0946·raw − 0.315`** → mean 0.12 m, max 0.25 m.
  - **Indoor: `d = 0.2887·raw`** → mean 0.17 m, max 0.29 m.
  - MiDaS power law: mean 0.35 m. FastDepth power law: mean 0.46 m, max 0.98 m.
- Only 4 points, one object, one room. More placements (and the arena) would tighten these numbers.
- **0.5 m redone with the lidar-located patch:** lidar 0.500, indoor 2.311, FastDepth 1.518, outdoor 8.385, MiDaS 712.1.
  Refit with this point (leave-one-out):
  - **Outdoor: `d = 0.0935·raw − 0.281`** → mean **0.11 m**, max 0.21 m. Corrected readings: 0.50 / 1.07 / 2.01 / 3.22.
  - **Indoor: `d = 0.2869·raw`** → mean 0.19 m, max 0.30 m.
  - MiDaS power law: mean 0.35 m. FastDepth power law: mean 0.50 m.
- **Depth Anything V2 Small (relative, int8), same four saved frames and patches:**
  raw 4.839 / 2.818 / 0.347 / 0.260 at lidar 0.500 / 1.022 / 2.103 / 3.179 m.
  - Best fixed curve: `d = −0.773·ln(raw) + 1.741`, leave-one-out mean **0.47 m**, max 0.88 m.
    The power law (0.49 m) and the inverse-affine fit (0.60 m) are worse.
  - **A fixed calibration doesn't work well for this model.** Its output is only relative, and its scale shifts from frame
    to frame with what's in view (e.g. 2.82 at 1 m, then 0.35 at 2 m). To give metres it needs **per-frame scaling
    against the lidar points it sees**, not one fixed curve.

### 30. Step 1 (Fable 5.2 plan): per-frame floor calibration, no training, 2026-12-16
- `bench/floor_align.py`: each frame, fit the model to the floor's known distance `z = h·fy/(V − cy)` (camera 0.24 m, level)
  on floor rows 0.35–1.2 m, central columns. Metric models: one scale. Relative: `1/z = a·raw + b`.
  If under 50 % of floor pixels agree, the last good fit is kept.
- **The first try read 0.6–0.7× short for every model.** The geometry was wrong:
  - **The 1536×864 camera mode is a centre crop** (`3072x1728 crop`), so the focal length is **982 px**
    (2.75 mm / 2.8 µm), not the 622 px from the full 102° view.
  - **The horizon is at row ~452**, not 432. Measured from the lidar line in the 0.5/1/3 m frames; the camera is ~1° up.
  - Note: `bench/depth_vs_lidar.py` used 622 px to place the patch. The objects were near the centre, so the effect was small.
- **With 982 px / row 452, tested on the 4 lidar frames** (no lidar used to calibrate):

| Model + floor calibration | Mean error | Max error |
|---|---|---|
| **Metric Outdoor** | **0.24 m** | 0.41 m |
| Metric Indoor | 0.28 m | 0.64 m |
| Relative | 1.48 m | 3.37 m (the inverse fit extrapolates badly past 1.2 m) |

- Compared with the fixed lidar fit for Outdoor (0.11 m): the floor calibration adapts to each frame and needs no lidar,
  but is about 2× less accurate at 2–3 m, because it fits on 0.35–1.2 m and extrapolates.
- Live view: `live_depth.py … metric floor=metric` shows the floor-fit share. With feet on the floor it dropped to 65 %.

### 31. STM32 controller on the Pi UART, 2026-12-17
- Firmware `firmware/stm32_esc` flashed over USB DFU (PlatformIO, 47 KB): receiver modes from CH6 (OFF / MANUAL /
  AUTO), yaw-rate PID, Pi commands with acks, tilt/lift servos. Details: `docs/STM32_PROTOCOL.md`.
- Pi `/dev/ttyAMA0` (GPIO14/15) freed: `console=serial0,115200` removed from `/boot/firmware/cmdline.txt` (backup
  `.bak-20261217`), `serial-getty@ttyAMA0` disabled and masked. It had been sending a login prompt into the STM32.
- Link test: all command types acked correctly, bad checksum ignored, 200/200 acks in 10 s at 20 Hz, 0 errors, 10 ms
  round trip. Receiver frames not seen yet (rx 0).

### 32. STM32 modes and AUTO test, 2026-12-17 evening
- Firmware final mode map: CH6 ~1000 OFF (also the transmitter failsafe; does nothing whatever the other channels say),
  ~1500 MANUAL (receiver only, gyro PID always on, 5 us stick deadband, CH3 lift, CH5 tilt, CH4 unused),
  ~2000 AUTO (STM32 sends `#E,...,A` to the Pi, then executes Pi commands). Madgwick 6-axis heading. Backward mode B
  added for the test sequence. Operator: failsafe perfect, manual "ultra perfect".
- AUTO test with `bench/auto_sequence.py` (no lidar; forward 3 s, backward 3 s, left 3 s, right 3 s at 178 / 236 us):
  three starts, each armed and drove; operator switched out of AUTO mid-sequence each time on purpose (switch test).
  Forward outputs 1302/1342 us (178 us plus a 20 us heading correction), backward 1683/1673 us; heading moved 3-4 deg
  per 3 s step (PID not tuned yet).
- Open: yaw read -724 deg at the first start and changed +363 deg between runs; not yet known whether the rover was
  spun in MANUAL or the heading drifts. IMU to be mounted in the rover, then PID tuning.

### 33. Lidar remounted; 4-face wall calibration, 2026-12-18
`bench/raw_wall_fit.py`, rover square against a wall on each face (raw lidar frame):

| Face | Wall normal | Yaw it implies | Distance from lidar | Fit |
|---|---|---|---|---|
| front | −66.0° | +66.0° | 0.314 m | 0.5 mm, 210 pts |
| left | 23.2° | +66.8° | 0.199 m | 0.5 mm, 210 pts |
| right | −157.0° | +67.0° | 0.274 m | 0.5 mm, 210 pts |
| back | 115.0° | +65.0° | 0.458 m | 3.5 mm, 67 pts |

- **Yaw +66.2° (1.155 rad)**, mean of 4 faces, spread ±1° (was +15.1°).
- **y +0.038 m** ((0.274 − 0.199)/2, unchanged). Left + right = 0.473 m vs 0.45 m width: one side ~2 cm off the wall.
- **x −0.01 m** (front bumper 0.302 − 0.314). Front + back = 0.772 m vs 0.744 on 12-15: a face may have been 1–3 cm
  off; the error direction makes obstacles look slightly closer (safe side).
- Updated in the URDF, `run.launch.py`, `description.launch.py`, `bench/collect.py`. `train/label_bag.py` keeps the
  old pose: its bags were recorded with the old mount.
- Also today: the simple run drives through the STM32 (`stm:=true`, moves only in AUTO), dashboard removed, live map
  view off unless `view:=true`. Variable speed off (yesterday's fixed 178 µs run).

### 34. Lidar remounted again; 4-face wall calibration, 2026-12-19
| Face | Wall normal | Yaw it implies | Distance from lidar | Fit |
|---|---|---|---|---|
| front | 118.1° | −118.1° | 0.303 m | 1.9 mm, 199 pts |
| left | −152.5° | −117.5° | 0.194 m | 0.6 mm, 210 pts |
| right | 27.7° | −117.7° | 0.273 m | 0.5 mm, 210 pts |
| back | −64.1° | −115.9° | 0.532 m | 4.0 mm, 210 pts |
- **Yaw −117.3° (−2.047 rad)**, 4-face mean, spread ±1.2°. **y +0.040** ((0.273 − 0.194)/2; left + right 0.467 m).
  **x 0.0** (front bumper 0.302 − 0.303). Back reads 0.532 m (front + back 0.835 vs 0.744): the back fit probably caught
  the bucket, not the frame; x taken from the front only.

### 35. Avoidance enhancements (current planner kept), 2026-12-19 — built on the laptop, not yet on the rover
Plan `docs/PLAN_avoid_enhance_2026-12-19.md`; research `docs/research/agy_tf_side_collisions_2026-12-19.md`,
`agy_avoid_implementation_2026-12-19.md`. Operator approved B–G + variable speed (no TF self-check: mount is final).
- **B** self box outline + 1.5 cm (was + 6 cm, hid obstacles 3–6 cm beside the body; bags: the band had points in only
  1–4 scans per run, never in one place, so not the rover). **C** 3-scan temporal median removed (pivots 80–90 °/s
  smeared ~10°). **D** body margin 5 cm.
- **E** arc check: the steer-zone curve is simulated 1.5 s with the real outline; it curves less, goes straight, or
  falls back to the unchanged stop-zone turn if the body would touch something.
- **F** obstacle memory: close points (< 1.2 m) kept 1.5 s, one per 5 cm cell, moved with the STM32 yaw and the real
  speed from the STM32's actual pulses (0.35 m/s at 178 µs); not a TF frame (base_link keeps one parent).
- **TF/timing** (operator's TF post): laser→base_link looked up at the scan stamp; whole-scan age correction from the
  STM32 yaw rate. Per-beam deskew not possible: sllidar's `time_increment` is wrong (1080 × 1.275 ms = 1.38 s) and
  `angle_compensate` re-bins beams.
- **G** `nav2_collision_monitor` (approach mode, real footprint + 2 cm, 0.8 s, no odom) between forward_avoid
  (`/cmd_vel_raw`) and stm_bridge (`/cmd_vel`). Approach, not stop: a stop polygon also zeroes pivots (deadlock for a
  rover that never reverses). The bridge treats a braked pivot (|w| < 0.3) as stop (pivots are fixed effort).
  Stuck detection pauses while it brakes.
- **Variable speed** on, with real-speed calibration (`real_speed_scale` 2.33, `mps_per_us` 0.00197).
- Bag replay (runs 23:04, 23:05): side obstacles newly visible in 20 / 9 scans; the old planner made 12 / 1 curves that
  would sweep the body into something, the new one changed them; memory + decide 0.5 ms median, 12 ms worst (laptop).
- To check on the Pi: build, `ros2 run tf2_tools view_frames` (one tree), collision monitor active (lifecycle), dry run.

### 36. Spins after the enhancements: STM32 yaw reads 2x the real rotation, 2026-12-19
- Operator: straight driving good, but on a turn it rotated 360° for no reason. Bag `run_20261217_231839`: once blocked
  it turned one way for up to 7 s, or flipped left/right every few tenths of a second.
- Cause: the STM32's yaw (Madgwick) changed **2x the real rotation**. A full real turn (the scan matches the start scan
  again after 5.5 s) read ~715°. The obstacle memory moved remembered points with that yaw, so during a pivot they
  swung round twice as fast as the world, smeared all round the rover, and the strip ahead never cleared.
  Replay: memory with the yaw as is 158 turning scans / 8 flips; yaw halved 99 / 2; no memory 88 / 2.
- 2x is what the MPU6050 gives at its default ±250 °/s range read as ±500 °/s: its configuration write did not take or
  it reset while the STM32 kept running (WHO_AM_I mismatch on a clone skips the configuration). Earlier bags were
  plausible (~80 °/s), so it is intermittent.
- Now: `memory` and `age_correct` off (the only users of the yaw on the Pi). The STM32's own heading hold uses the same
  gyro, so its gains are effectively doubled while this happens.
- Proposed firmware fix (needs the operator's OK, firmware was declared final): read the MPU's configuration back
  after init and every second, re-initialise if it differs; accept clone WHO_AM_I values.

### 37. Rocking beside obstacles; turn by angle, 2026-12-19 (built, not yet on the rover)
- Bag `run_20261217_234415`: the long run went well; at the end, beside an obstacle 10–20 cm off the left front, the
  planner flipped pivot left/right every ~1.5 s for 13 s (30 flips in the run; net rotation ~0). Turning right swung the
  rear-left corner into the obstacle (5 cm margin), turning left the front-left corner. Operator switched to manual there.
  No clean one-way pivot in that run, so the lidar-vs-gyro scale test has to wait for the next run.
- Fixes: separate `pivot_margin` 3 cm for turning on the spot (curve check keeps 5 cm); **turn by angle** (operator's
  design): the Pi asks for the gap angle + 5°, the STM32 turns exactly that with its gyro, stops, reports done
  (`$T` / `#D`, docs/STM32_PROTOCOL.md); the Pi plans again after the report. `continuous` mode kept as fallback with a
  1.5 s commit to the chosen direction. Replay of the rocking moment: one right turn of 30° instead of 30 flips.
- Firmware `firmware/stm32_esc` (56 KB) built with turn by angle + the MPU check of step 36; flash over the UART with
  `stm32flash` from the Pi (BOOT0 + reset first).

### 38. Turn by angle on the rover; back-to-back turns in tight spots, 2026-12-19
- Run `run_20261217_235010` (operator: really nice). Turn accuracy: asked vs turned within 1–4° on every turn
  (−35→−37, +125→+127, −115→−115): the gyro scale is right now.
- End: back-to-back turns alternating direction without driving (−80, +105, −115, +105, +10, −20, −100°) = a U-turn.
  The scan before each turn, rotated by the angle turned, was still blocked (front corners, y ±0.27 m): no gap within
  120° either way, so it turned its furthest sweep, then re-planned from scratch and picked the other side. Small 10/20°
  turns aimed at the edge of a narrow gap; edge + 5° + coast let the other side back in.
- Fixes: the turn direction is remembered after a turn (cleared when it drives on); with no gap either way it keeps
  turning the same way; turns aim halfway into the clear range (≤ 20° past the first clear angle), no extra 5°.
  Turns are only asked for in AUTO (in MANUAL the planner kept asking and the bridge cancelled each).

### 39. Ping-pong between two gaps, 2026-12-19
- All runs with turn by angle (23:50, 23:59, 00:00, 00:01): turns are accurate; the only problem is chains of turns
  without driving that change direction: 00:00 −72 +82 +68 −63 +21 (3 flips); 00:01 −32 +41 +8 −58 +57 +122 +36 and
  a 17-turn ping-pong −16 +22 −21 +21 −22 +22 … (16 flips).
- Cause: after a turn, if the path was still blocked, the planner picked the nearest gap, often the one ~25° back on
  the side it came from. The remembered direction only helped when there was no gap at all.
- Fix (turn choice only, `_turn_to_gap`): once turning, keep turning that way as long as the body can sweep that way;
  reverse only when it physically cannot. Replay of the 00:01 ping-pong scans: mostly right turns in one direction.
  The same scans show the rover was wedged there: both sweeps limited to ~5–35° by obstacles at both corners.

### 40. Short reverse when wedged (operator 2026-12-19)
- Wedged = no gap either way and the whole left+right turn window under 50° (run 00:01 ping-ponged inside 30–40°,
  obstacles at both corners). Then: straight back for 0.4 s at ~142 µs (~0.11 m, the STM32 holds the heading via
  `B`), only if nothing is within 0.25 m behind the body; then plan again. Otherwise still never reverses
  (`stm_bridge.allow_reverse` true only for this; the collision monitor also checks backward motion).
- Replay of the four turn-by-angle runs: triggers only in the two trouble spots (23:50 at 29–30 s, 00:01 around 20 s
  and the 67 s ping-pong), never in normal running (23:59, 00:00).

### 41. Margins removed; planned reverse instead of a blind back-off, 2026-12-19
- Runs 00:14 / 00:15 / 00:16. 00:14: backed off 13 times in a row and never turned (still "wedged" after each 0.4 s
  back-off). 00:16: ±12° ping-pong; turns accurate (obstacles within 1 cm of the prediction, pivot centre = base_link),
  but a wall ~5 cm off the right side fell inside the strip (body + 5 cm each side) and counted as "blocked ahead".
- Operator: remove the curve check (arc_check false), the obstacle memory (already off), the strip side band
  (`side_margin` 0) and the body margin (`body_margin` 0); turning on the spot keeps `pivot_margin` 3 cm.
- Wedge reverse is now planned (`avoid.plan_reverse`): straight / curving left / curving right reverse arcs are
  simulated with the outline (+3 cm); of those that touch nothing, the one whose end pose opens the nearest turn gap
  (else the widest turn window) is taken, at 0.5 rad/s via the STM32's `B` mode with a yaw-rate target. After a
  reverse, no second reverse for 1.5 s: it turns into the new room first. The fixed rear-clear zone is gone (the arc
  check is exact).

### 36. Lidar remounted (excavation mechanism fitted); 4-face wall calibration, 2026-12-21
`bench/raw_wall_fit.py`, rover square against a wall on each face (raw lidar frame):

| Face | Wall normal | Yaw it implies | Distance from lidar |
|---|---|---|---|
| left | 123.8° | −33.8° | 0.172 m |
| front | 33.2° | −33.2° | 0.306 m |
| right | −55.9° | −34.1° | 0.278 m |
| back | −147.8° | −32.3° | 0.530 m |
- **Yaw −33.4° (−0.583 rad)**, 4-face mean, spread ±0.9° (was −117.3°). **y +0.053** ((0.278 − 0.172)/2; left + right
  0.450 m). **x 0.0** (front bumper 0.302 − 0.306). Back 0.530 m puts the wall at x −0.534 (the bucket end).
- Excavation mechanism: with the bucket at the wall only 33 steady points fell inside the self-filter box and none
  outside it apart from the wall line: the self filter (−0.535..0.325, ±0.245) still covers the mechanism.
- Updated in the URDF, `run.launch.py`, `description.launch.py`, `yalio.yaml`, `bench/collect.py`,
  `bench/lidar_odom/drive_distance.py`. Old bags keep their old pose (offline scripts that read them are unchanged).
