# Zane v2

Software of an autonomous rover for a sand arena. It drives from the start to the digging zone, goes round rocks and craters, digs, carries the sand
to the dump point, tips it out, drives back, and repeats until it is switched off. No wheel encoders, no GPS, no remote control while it runs.

![The rover from the top, from the side and in 3D, as first drawn](docs/rover_views.png)

## How it works

```
transmitter ─┐                                         ┌─ lidar (tall things, own position)
             ▼                                         ▼
  STM32: gyro, motors, ◄──────── serial ────────► Pi 5: planner decides ~10 times a second ◄─ camera (craters, low rocks)
  tilt servo, lift + encoder                           ▲
                                                       └─ Arduino Nano: battery logger, by USB
  laptop: dashboard sets every value, copies the program, fetches the recording, writes the run report
```

| Question | Answer | Code |
|---|---|---|
| Where am I? | Gyro for the direction. Lidar and camera for the way driven. | `gyro_odom.py`, `cam_odom.py` |
| What is in the way? | Lidar for tall things. Camera and a depth network for craters and low rocks. Both go on a map that stays from round to round. | `world_memory.py`, `camera_hazards.py`, `hazard_map.py` |
| Where do I go? | A list of points. At each: dig, dump or pass. The planner finds a way round everything on the map and knows ways out when it is stuck. | `forward_avoid.py`, `goal.py`, `escape.py`, `speed_plan.py` |
| Will I hit something? | Nav2's collision monitor brakes before contact, whatever the planner wants. | `collision_monitor_simple.yaml` |
| Who moves the motors? | The STM32. It keeps the direction with the gyro, runs the dig and dump steps, and stops when the radio or the Pi goes quiet. | `firmware/stm32_esc` |
| Who starts and stops it? | A switch on the transmitter: OFF, MANUAL, AUTO. A program that crashes is started again and goes on where it was. | `auto_launcher.py`, `state.py` |

More on each part, and on what is in the program but switched off: [docs/BRIEF.md](docs/BRIEF.md).

## What is where

| Folder | What |
|---|---|
| `packages/zane_drive` | The rover's programs (Python, ROS 2), their settings in `config/`, their tests in `test/` |
| `packages/zane_bringup` | Launch files, settings of the lidar filter and the collision monitor |
| `packages/zane_description` | Where the lidar sits on the rover |
| `firmware/stm32_esc` | STM32F401 program: receiver, gyro, motors, tilt, lift |
| `firmware/nano_logger` | Arduino Nano program: voltage, current and energy on a small display and over USB |
| `bench` | Dashboard, run report, simulator, checks on the rover, tests of these |
| `train` | Training and export of the depth network, needs an NVIDIA card |
| `cad` | Printed parts, with the scripts that draw them |
| `systemd` | The service that waits on the rover for the AUTO switch |
| `docs` | See below |

**Not in here:** recordings, training pictures and the trained network (`da3s_336x182_half_all12_mm.onnx`). Without the network the rover
drives with the lidar alone: modes 1 and 2 in [docs/ARENA_TESTS.md](docs/ARENA_TESTS.md).

## Hardware

Raspberry Pi 5 (4 GB), STM32F401 "Black Pill", RPLIDAR A2M8, Pi Camera 3 Wide NoIR, MPU6050 gyro, AS5600 encoder on the lift, two-channel motor driver,
FlySky receiver, 3S battery. Parts: [HARDWARE.md](HARDWARE.md). Wires: [docs/STM32_WIRING.md](docs/STM32_WIRING.md).

## Set up the Pi

Ubuntu 24.04 with [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html), user `zane`, this repository in `~/zane-v2`.

```bash
cd ~/zane-v2
sudo apt install $(cat apt-packages.txt)
pip install --break-system-packages onnxruntime           # the depth network
mkdir -p src && vcs import src < zane.repos               # the lidar's driver
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --base-paths src packages
sudo cp src/sllidar_ros2/scripts/rplidar.rules /etc/udev/rules.d/       # gives /dev/rplidar
sudo cp systemd/zane-run.service /etc/systemd/system/
sudo systemctl daemon-reload && sudo systemctl enable --now zane-run    # from here on the AUTO switch drives the rover
```

- **Serial port to the STM32:** in `/boot/firmware/cmdline.txt` remove `console=serial0,115200`, then `sudo systemctl mask serial-getty@ttyAMA0`.
  Otherwise the Pi sends its login prompt to the STM32.
- **Camera:** in `/boot/firmware/config.txt` set `camera_auto_detect=0` and `dtoverlay=imx708,cam0`. The program needs `rpicam-apps`.
- **Network:** put the `.onnx` file into `~/models/`.
- **Clock:** leave the Pi at 2.4 GHz. At 2.8 GHz the depth network ran slower.

**STM32:** `pio run -d firmware/stm32_esc -t upload` (hold BOOT0, press reset). **Nano:** `pio run -d firmware/nano_logger -t upload --upload-port <port>`.

## Use it

On the laptop (Windows; Python with `pyserial`, PlatformIO, and WSL with `g++` for the firmware checks):

```bash
python bench/dashboard.py        # http://127.0.0.1:8790
```

1. Enter the Pi's address. It must accept your SSH key.
2. **Run:** drag the points on the map, choose what the rover does there. **Dig and dump:** poses and steps of the bucket. **Logic:** switches for what is still being tried.
3. **Set values** checks everything, copies program and values to the Pi, and flashes the STM32 if needed. It never drives.
4. Transmitter to **AUTO**: the rover starts after about 10 s. Out of AUTO: it stops.
5. **Runs → Fetch bag** copies the recording and writes a map and a short report.

> **Safety.** `zane-run` active means armed: the AUTO switch alone starts the motors. Clear the arena, keep the transmitter in your hand, and set its failsafe to OFF.

The order of tests before the first drive is in [docs/ARENA_TESTS.md](docs/ARENA_TESTS.md).

## Simulator

It runs the real planner and the real position program in a simulated arena, faster than real time. In a shell with ROS 2:

```bash
source /opt/ros/jazzy/setup.bash
python3 bench/arena_sim.py --runs 8 --route '7.2,0,E90;0,-2.85,D-112;0,0' now:file=arena
```

Good for comparing two settings. The sand, the obstacles and the camera in it are models: what wins there still has to be driven.

## Tests

```bash
cd packages/zane_drive && python3 -m pytest -q test                     # with ROS 2; planner, map, position, restarts
python bench/test_dashboard.py                                          # laptop
g++ -std=c++17 -I firmware/stm32_esc/test/stub -o /tmp/tm firmware/stm32_esc/test/test_main.cpp && /tmp/tm
g++ -std=c++17 -I firmware/nano_logger/test/stub -o /tmp/nl firmware/nano_logger/test/test_logger.cpp && /tmp/nl
```

`bench/test_run_report.py` and `bench/test_camera.py` need recordings or the trained network, which are not in here.

## Documents

| | |
|---|---|
| [BRIEF.md](docs/BRIEF.md) | The program in short, and what is off |
| [ARENA_TESTS.md](docs/ARENA_TESTS.md) | Tests in the arena, step by step, and what each run taught |
| [CAMERA_TUNING.md](docs/CAMERA_TUNING.md) | The depth network, its limits, its settings |
| [STM32_PROTOCOL.md](docs/STM32_PROTOCOL.md) | Modes, channels, messages between Pi and STM32 |
| [STM32_WIRING.md](docs/STM32_WIRING.md), [SENSOR_WIRING.pdf](docs/SENSOR_WIRING.pdf) | Wires |
| [ARUCO_A4.pdf](docs/ARUCO_A4.pdf) | Tags for the optional boards, to print |
| [cad/README.md](cad/README.md) | Printed parts |

## What it cannot do

- **Midday sun** blinds the lidar: it gets almost no echo. The rover then goes on with the camera and its own count.
- Stones under about 7 cm are often missed. Shallow or far craters too.
- It looks forward only. Nothing watches the back while it digs.
- Position drifts from round to round, because nothing measures the wheels. Boards with tags can correct it (optional, off).

## Uses

[sllidar_ros2](https://github.com/Slamtec/sllidar_ros2), [laser_filters](https://github.com/ros-perception/laser_filters), [Nav2](https://github.com/ros-navigation/navigation2) (collision monitor),
[Depth Anything 3](https://github.com/ByteDance-Seed/Depth-Anything-3) (fine-tuned), [ONNX Runtime](https://onnxruntime.ai).
