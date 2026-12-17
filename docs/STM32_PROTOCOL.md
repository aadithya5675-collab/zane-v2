# STM32 drive worker: protocol and bring-up (2026-12-17)

The Pi plans and sends every command; the STM32 only drives the ESC, reads the MPU6050 and keeps the rover on the
heading or turn rate the Pi asked for (PID). Code: `firmware/stm32_esc/src/main.cpp` (STM32),
`packages/zane_drive/zane_drive/stm_bridge.py` + `stm_link.py` (Pi), `speed_plan.py` (Pi speed planner).
Research: `docs/research/agy_stm32_pid_protocol_speed_2026-12-17.md`.

## Wiring (docs/STM32_WIRING.md)
ESC right PB4, left PB5 (TIM3, 50 Hz); MPU6050 SCL PB6, SDA PB7 (3.3 V, AD0 open = 0x68);
STM32 PA9 TX → Pi pin 10 (RX), PA10 RX ← Pi pin 8 (TX), common GND. ESC red (BEC) wire to neither board.
Pi pins 32/33 no longer drive the ESC (`drive:=gpio` stays as the fallback).

## Frames (ASCII, `*XX` = XOR of the characters between the start char and `*`, 2 hex digits)
Pi → STM32, 20 Hz (also the keep-alive):

| Frame | Meaning |
|---|---|
| `$C,<seq>,S,0,0*XX` | stop (neutral). After a failsafe only this re-arms. |
| `$C,<seq>,H,<effort_us>,<heading_mrad>*XX` | drive forward at `effort_us`, hold heading (STM32 yaw frame) |
| `$C,<seq>,R,<effort_us>,<rate_mrad_s>*XX` | drive forward, turn at this yaw rate (+ = left) |
| `$C,<seq>,P,<pivot_us>,<±1000>*XX` | turn on the spot, + = left, open loop at `pivot_us` |
| `$K,<kp_head>,<kff_rate>,<kp_rate>,<ki_rate>,<i_max>,<w_max>*XX` | PID gains (sent at bridge start from `config/stm.yaml`) |
| `$Z*XX` | yaw := 0 |

STM32 → Pi:

| Frame | Rate | Fields |
|---|---|---|
| `#I,<ms>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<yaw>*XX` | 50 Hz | gyro mrad/s (bias removed), accel mm/s², yaw mrad |
| `#S,<ms>,<seq>,<mode>,<right_us>,<left_us>,<flags>*XX` | 10 Hz | flags: 1 failsafe, 2 gyro calibrated, 4 I2C error, 8 steering saturated |

Load: ~3.5 KB/s of 11.5 KB/s.

## STM32 behaviour
- Power-up: pulses at 1500 µs before anything else; 3 s gyro bias calibration at standstill (doubles as ESC arming);
  starts failed-safe and waits for a stop frame.
- 200 Hz loop: MPU6050 (±500 °/s, ±2 g, 44 Hz DLPF, internal clock), yaw integration; bias tracked slowly while
  stopped (yaw frozen then).
- H/R: cascade, heading P → yaw-rate feed-forward + PI. Steering correction is limited to the forward effort, so in
  H/R no wheel ever runs backward; the integrator stops while saturated. P: open loop.
- Failsafe: no valid `$C` for 300 ms → neutral. I2C error → bus recovery (9 clocks) and re-init. Independent
  watchdog 0.5 s. Pulse clamp ±300 µs.

## Pi behaviour
- `run.launch.py stm:=true`: `stm_bridge` replaces `esc_driver` and the Pi's MPU6050 driver; `/imu/mpu6050` comes from
  the STM32 (same topic and frame), so the complementary filter, EKF and rf2o are unchanged.
- Straight driving: the bridge locks the STM32 yaw when the rover starts going straight and sends it as the heading
  to hold. Curving: the yaw rate from the planner. `motors:=false`: only stop frames, IMU still flows.
- Speed: `forward_avoid` + `speed_plan.SpeedPlanner` (`variable_speed: true` in `config/forward_avoid.yaml`):
  start from the last run's free speed (`~/.zane/last_speed.json`), +10 µs/s while the way is free up to 230 µs,
  linear slow-down from 1.6 m to 110 µs at the 0.6 m stop zone, stuck (no lidar motion for 1.5 s while driving,
  lidar not sun-blind, nothing within 0.6 m) → +30 µs steps, 3 at most (≤ 290 µs), then stop 2 s and start again.
  Never reverses.

## Bring-up, in order (each [motors] step needs the operator's explicit "run motors")
1. Flash with the ST-Link, ESC signal wires unplugged: `cd firmware/stm32_esc && pio run -t upload`.
2. Pi UART: `dtparam=uart0=on` in `/boot/firmware/config.txt`, reboot, `ls -l /dev/ttyAMA0`, user in `dialout`,
   no getty on it. `python3 -c "import serial"`.
3. Link check, ESC battery off: read `/dev/ttyAMA0` → `#I`/`#S` lines arrive, checksums good, flags show
   calibrated. Turn the rover by hand left → yaw rises (if it falls: `GYRO_Z_SIGN = -1` and reflash: the PID needs
   the right sign or it steers the wrong way).
4. [motors] Wheels off the ground: ESC on, reset the STM32 a few times → wheels never twitch.
   `ros2 launch zane_bringup drive.launch.py drive:=stm motors:=true` + `/cmd_vel` forward 2 s → all forward;
   rotate the chassis by hand while "driving" → wheels correct the other way.
   Kill `stm_bridge` (`kill -9`) while driving → stop within 0.3 s.
5. [motors] Floor, 1 s forward like the first Pi test, then straight 3 m (heading hold), then the simple run with
   `stm:=true`. Tune `kp_head`/`kp_rate` if it snakes (lower) or drifts (raise `ki_rate`).
