# STM32 controller: modes, protocol and bring-up (2026-12-17)

Firmware: `firmware/stm32_esc/src/main.cpp` (based on the operator's race-bot code: receiver → ESC with gyro yaw
correction). Pi side: `packages/zane_drive/zane_drive/stm_bridge.py` + `stm_link.py`.

## Who commands what
The **transmitter is the commander**: CH6 (3-position switch) on the FlySky receiver picks the mode on the STM32.
Which channel does what, reversed or not, the dead bands and what each place of the switch means are set in the dashboard, page Live (2026-12-29); the table shows them as set at first.

| CH6 | Mode | Drive | Tilt / lift servos | Pi commands |
|---|---|---|---|---|
| ~1000 (also failsafe) | OFF | nothing, whatever the other channels say: ESC neutral | released (no pulses) | refused (NOTAUTO) |
| ~1500 | MANUAL | receiver only: CH2 throttle, CH1 steer, gyro PID always on, 5 µs stick deadband | CH5 tilt (position); **CH3 sets the lift's position** (2027-01-01): down = `LIFT_LOW`, middle = half way, up = `LIFT_TOP`; the arm is held until the stick is moved, and stands without the encoder. With `LIFT_FREE` (page: "CH3 stops at the ends" unticked): above the middle arms up, below down, middle = stop, no ends, works once the stick has been in the middle; CH4 unused | refused (NOTAUTO) |
| ~2000 | AUTO | the STM32 sends `#E,<ms>,A` at once, then the Pi drives, executed with the yaw PID | from the Pi | executed, acked OK |

Receiver frames lost for 100 ms, or CH6 out of range → OFF. OFF is immediate; MANUAL needs the switch steady 25 ms,
AUTO 50 ms. Entering AUTO: drive waits for a stop frame from the Pi; tilt and lift stay where MANUAL left them, the encoder holds the lift there (from OFF: where it stands) (a lift beyond its ends goes back to the nearer one).
Pi silent for 300 ms in AUTO → drive neutral (servos held, so a lifted load does not drop) until the Pi sends a stop.
**Set the transmitter failsafe** (FS-i6: System setup → Failsafe) with CH6 at OFF: the FS-iA6B keeps sending its last
channels when the transmitter is lost, so only the failsafe makes a lost link read as OFF.
The channels are in `src/sequences.h` (`CH_*`), which the dashboard makes. A key for dig or dump runs that routine in MANUAL while it is up and stops it when it is down.

## Pins (operator's wiring, state of 2026-12-28)
i-BUS → PA3 (USART2 RX). Pi GPIO14 TX → PA10, GPIO15 RX ← PA9 (USART1, 115200). MPU6050 SCL PB6 / SDA PB7, AD0 GND (0x68).
ESC signals PB1 and PB9 (PB0 died 2026-12-25; which side each drives: `write_esc`), tilt servo PB4, lift signal PB5 (50 Hz). Lift encoder AS5600 on the MPU's I2C wires (0x36). STM32 5 V from the buck; common ground.

## Frames (ASCII, `*XX` = XOR of the characters between the start char and `*`)
Pi → STM32 (bridge sends drive frames at 20 Hz; they are also the keep-alive):

| Frame | Meaning |
|---|---|
| `$C,<seq>,S,0,0*XX` | stop |
| `$C,<seq>,D,<effort_us>,<rate_mrad_s>*XX` | forward at effort_us (pulse offset), yaw rate (+ left); 0 = hold heading |
| `$C,<seq>,P,<effort_us>,<±1000>*XX` | turn on the spot at effort_us, + = left |
| `$V,<seq>,<tilt_us>,<lift>*XX` | tilt pulse 500–2500 µs, lift as the encoder's value (see `$X`), 0 = release; after a Pi failsafe refused until a stop came |
| `$K,<seq>,<kp_head>,<kff>,<kp>,<ki>,<i_max>,<w_max>*XX` | yaw PID gains (sent by the bridge at start) |
| `$T,<seq>,<id>,<effort_us>,<angle_mrad>*XX` | turn on the spot by angle (+ left) at effort_us; the STM32 measures it with its gyro, stops a little early for the coast, reports `#D`. Repeat the same id as keep-alive; a repeat after it finished re-sends the report; any `$C` cancels it |
| `$Z,<seq>*XX` | gyro reset, in every mode: the direction in `#S` counts from 0 again and the bias is measured anew at the next second standing still. BUSY while the Pi drives. Also done at every change to AUTO. The yaw in `#M` counts on, the Pi goes by it |
| `$X,<seq>,<id>,<E\|D>*XX` | bucket routine run on the STM32; its steps are in `src/sequences.h`, made by `bench/dashboard.py`. The poses and steps are set there (`bench/dashboard.json`). Lift: the encoder's own value (operator 2026-12-30, no degrees) less `LIFT_ZERO` (the place chosen as 0) and turned round by `LIFT_DIR` -1 (arm up = more), 4096 to a turn, counted on past 0 and 4095 (-1 is one before 0), never driven outside `LIFT_LOW` to `LIFT_TOP`, the lowest and highest of the steps; within `LIFT_DEADBAND` (20) of its goal the motor stands; a goal of 0 is sent as 1; at power-on the lift must stand within half a turn of the middle of that. Repeat the same id as keep-alive; `$C`/`$T` cancel it; `$V` is refused (BUSY) while it runs |

STM32 → Pi:

| Frame | When | Fields |
|---|---|---|
| `#A,<seq>,<result>*XX` | every command | OK, NOTAUTO (switch not in AUTO), FAILSAFE (send a stop first), BUSY (not now), BAD (invalid) |
| `#D,<id>,<result>,<turned_mrad>*XX` | when a turn ends (3 times) | OK (reached; angle measured 0.3 s after stopping, coast included), TIMEOUT (slower than 0.3 rad/s: stuck), ABORT (cancelled, mode change, Pi silent) |
| `#X,<id>,<result>,<tilt_us>,<lift>*XX` | when a bucket routine ends (3 times) | OK, ABORT (cancelled, mode change, Pi silent) or JUMP (finished without the lift: its encoder jumped and was still wrong at the end); servos held there |
| `#M,<ms>,<mode>,<rx>,<fs>,<right>,<left>,<tilt>,<lift>,<yaw_mrad>,<flags>*XX` | 10 Hz + on mode change | mode O/M/A, rx 1 = receiver ok, fs 1 = Pi failsafe, outputs in µs, lift as in `$V`, flags 1 gyro calibrated, 2 I2C error, 4 steering saturated, 8 last reset by watchdog |

`#T,<ms>,<nose_mrad>,<side_mrad>*XX` 50 Hz: nose up, left side up (on the Pi: `/stm/tilt`, rad; for the distance sensors).
`#R,<ms>,<ch1..ch14>*XX` 10 Hz: receiver channels (0 = lost). `#E,<ms>,<O|M|A>*XX`: sent 3 times on every mode change.
`#S,ms=..,mode=..,yaw=..,turn=..,nose=..,side=..,most=..,tilt=..,tiltdeg=..,lift=..,goal=..,raw=..,magnet=..,motor=..,jumps=..,stuck=..,right=..,left=..,rx=..,pi=..,enc_err=..,mpu_err=..,resets=..,bias=..,zero=..,dir=..*XX`
once a second (2026-12-29): everything the board measures or commands, in degrees and us, the lift as the encoder's value. `#L` 10 Hz: lift encoder, see the head of `main.cpp`. Corrupt frames are ignored without an ack.
Every line goes to the dashboard's page Live (`/dev/shm/zane_stm.log` on the Pi, kept in memory only) and, while a run is on, into its bag (`/stm/serial`, `/stm/channels`).

**Encoder jump** (2026-12-29, `src/lift.h`): two readings 10 ms apart that differ by more than 228 counts (91 while the lift stands; `JUMP` in the dashboard) are the encoder, not the lift. The motor gets only the stop signal (1500) at once.
It goes on when the reading has jumped back for 50 ms. A dig or dump goes on meanwhile: its other steps (tilt, driving) run without the lift, it ends with JUMP, and the route goes on (operator 2026-12-30). In MANUAL the stick still moves the lift.

## Heading: Madgwick filter (operator 2026-12-17)
Madgwick 6-axis IMU update in the firmware, β = 0.033, real measured dt, started level from the accelerometer, gyro
bias removed on all axes (3 s at power-up, then tracked while parked, when the filter is fed zero rotation so the
heading holds). The heading hold uses the filter's yaw (unwrapped); the rate loop uses the yaw rate about the vertical,
so both stay right on slopes. 6-axis cannot correct yaw drift: bias removal matters. PID gains: tune after the IMU is
mounted in the rover.

## Firmware safety
Outputs neutral/released before anything else; 3 s gyro calibration at standstill (doubles as ESC arming, retried if
moved); 200 Hz loop; i-BUS checksum + gap resync + range checks; MPU WHO_AM_I check, I2C timeout 10 ms + bus
recovery; 0.5 s watchdog; ESC clamp ±300 µs; in AUTO drive no wheel ever runs backward (steering limited to the effort).

## Pi setup done 2026-12-17
`/dev/ttyAMA0` (GPIO14/15, `dtoverlay=uart0-pi5`): serial console removed from `/boot/firmware/cmdline.txt` (backup
`cmdline.txt.bak-20261217`) and `serial-getty@ttyAMA0` masked; it had been sending a login prompt to the STM32.

## Link test results 2026-12-17 (rover off, switch at OFF)
- Every command type answered correctly (NOTAUTO in OFF, OK for gains, BAD for invalid ones); a bad checksum ignored.
- 10 s at 20 commands/s: 200/200 acked, 105 status lines, 0 checksum errors, round trip 10 ms.
- Receiver: no i-BUS frames yet (`rx 0`).

## Next, in order (motor steps need the operator's explicit "run motors")
1. Receiver: transmitter on → status shows `rx 1`; flip CH6 → mode O / M / A follows. Set the transmitter failsafe.
2. Gyro sign: turn the rover left by hand → status yaw rises (if it falls: `GYRO_Z_SIGN = -1`, reflash).
3. [motors] Wheels up, MANUAL: sticks drive the right way (forward stick = forward, right stick = right turn);
   rotate the chassis by hand → wheels correct against it. Tilt follows CH5; CH3 up = arms at the top, middle = half way, down = arms at the bottom.
4. [motors] Wheels up, AUTO with `ros2 launch zane_bringup drive.launch.py drive:=stm motors:=true` and a `/cmd_vel`;
   kill the bridge → stop within 0.3 s; flip to MANUAL/OFF mid-run → Pi refused at once.
5. [motors] Floor: 1 s forward, straight 3 m (heading hold), then a run on AUTO.

## Turn by angle (operator 2026-12-19)
The Pi asks for an angle, the STM32 turns it with its gyro, stops by itself and reports what it really turned.
Pi: `forward_avoid` (`turn_mode: angle`) asks for the gap angle + 5° in the stop zone (`/turn_cmd`), waits for
`/turn_done`, then plans again; `stm_bridge` sends the `$T` frame at 20 Hz (keep-alive) and ignores `/cmd_vel`
meanwhile. Firmware: stop when the remaining angle ≤ turn rate × 0.06 s (`TURN_LEAD_S`), settle 0.3 s, report;
timeout if slower than 0.3 rad/s. Needs the gyro scale right (gyro check).
