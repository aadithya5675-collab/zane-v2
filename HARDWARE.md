# Hardware

Raspberry Pi 5 (4 GB) is the main controller; everything below connects to it.
Pin numbers are physical header pins.

| Part | Connection | Pins |
|---|---|---|
| [RPLIDAR A2M8](https://robu.in/product/rp-lidar-a2m8-360-degrees-laser-range-finder-12-meter-range/) | USB | — |
| [MPU6050 gyro/accel](https://robu.in/product/mpu-6050-gyro-sensor-2-accelerometer/) | on the STM32 since 2026-12-16 ([wiring](docs/STM32_WIRING.md)) | — |
| Two [VL53L0X ToF](https://robu.in/product/unsoldered-gyvl53l0xv2-laser-ranging-tof-sensor-module-serial-pwm/), **planned, not connected** | I2C bus 1 | both: 3 SDA, 5 SCL, 3.3 V from 1 / 17, GND 9 / 14; XSHUT left 11, right 13 |
| One TF-Luna ToF, **planned, not connected** | UART2, `/dev/ttyAMA2` (`dtoverlay=uart2-pi5`, on the Pi since 2026-12-29) | its 1 → 2 (5 V), 2 → 7, 3 → 29, 4 → 30 (GND), 5 and 6 open; no protection against swapped power |
| [Lenovo FHD 1080p webcam](https://www.lenovo.com/in/en/p/accessories-and-software/webcams-and-video/webcams-and-video_webcams/4xc1b34802) | USB | — |
| [Pi Camera 3 Wide NoIR](https://robu.in/product/raspberry-pi-camera-3-noir-wide/) | CSI ribbon | — |
| [ElectroCraze 20D-BD v2](https://www.technobotix.in/products/c2b1c06ae4/1781252000021226071) ch 1 (2 right motors) | servo PWM | 32 signal, 34 GND |
| ElectroCraze 20D-BD v2 ch 2 (2 left motors) | servo PWM | 33 signal, 34 GND |
| Lift servo (custom, see below) | IBT-2 (BTS7960) driver | 12 signal (other IBT-2 pins: open question) |
| [Tilt servo, 60 kg·cm metal gear](https://robu.in/product/ultra-torque-quarter-scale-60kgcm-metal-gear-servo-motor/) | PWM | 35 signal |
| Battery | LiPo 3S 3500 mAh | — |

ToF test, reads only: `python3 ~/zane-v2/bench/tof_check.py`. No program on the rover uses them yet.

## Drive controller: ElectroCraze 20D-BD v2

From the [brochure](https://www.technobotix.in/ElectroCraze_20D-BD_v2_Brochure.pdf), read 2026-12-15:

- One board, two brushed channels: 20 A continuous / 24 A peak per channel, with current limiting.
- Input 12–24 V (3S–6S). **A 3S pack sags below 12 V under load**, so expect possible cut-outs near empty. Test this.
- Standard servo input. Throttle centre is 1460–1540 µs, with a 40 µs deadband. Signal-loss protection stops the motors.
- **Mode switch must be in the middle (Normal):** cables 1 and 2 drive channels 1 and 2 independently. Restart after changing it.
  Leave cable 3 (invert) unconnected.
- BEC is 6 V / 300 mA. **Do not connect its red wire to the Pi.** Ground must still be shared.
- There are no forward/reverse/brake settings to program, and no LVC is documented.
- **Direction (floor test, 2026-12-15):** both channels at **1600 µs drove all wheels in reverse**,
  so on this wiring **forward is below 1500 µs and reverse is above**, the same inversion as the old rover.
  Both sides reversed together, so left and right are not mirrored.
  The test used `lgpio.tx_servo` on gpiochip4, GPIO 12/13, 50 Hz: 1 s at 1500 µs, 2 s at 1600, then back to 1500 and the signal off.

## Drive motors

Taken from a dismantled [kids' 6 V ride-on jeep](https://nextgentoys.in/products/kids-electric-ride-on-car-with-remote-control-6v-dual-battery-led-lights-3-7-years-blue-cross-country-jeep).
Four motors, two per side, each side on one ESC (skid steer).

## Lift servo (DC motor converted to servo)

- Started as a [Stemedu digital steering servo](https://www.amazon.in/Stemedu-Digital-Steering-Upgraded-Crawler/dp/B0DK6TJ8DF).
  Its DC motor and potentiometer were removed; its two motor terminals now go to an
  **IBT-2 (BTS7960) motor driver**, which drives a 100 RPM DC motor.
- The motor turns a 14-tooth gear, which drives a 72-tooth gear (5.14 : 1). The output shaft
  winds a cable spool that pulls the lift.
- A 10 kΩ potentiometer on the gear train reads position. It turns only about 2–2.5 rotations
  over the travel, and isn't accurate.
- Precision is not the goal. The lift only needs to pull and return home. The software records
  the pot reading at each end of the travel and drives until it crosses a threshold. It never
  tries to hold an exact angle.

## Open questions

- Which ADC reads the lift potentiometer (the Pi has no analog input)?
- The IBT-2 has RPWM, LPWM, R_EN and L_EN inputs. Pin 12 is one of them; which pins are the others?

## Rover geometry (from `ROVER(Assembly).stl`, 2026-12-15)

Read from the CAD export (units are mm, model axes). The rendered views are in [docs/rover_views.png](docs/rover_views.png).
The STL itself is not committed (1.6 MB); it lives with the CAD.

- **Overall:** 450 wide (X) × 813 long (Y, including the bucket arm) × 311 tall (Z). That fits the 1.5 × 0.75 × 1 m envelope.
- **Wheels:** 4 wheels, about **250 mm diameter**, 83 mm wide. Centres at X ±183.5, Y ±200.
  → **Track 367 mm** (wheel centre to centre), **wheelbase 400 mm**. Ground is at Z = −200.
- **Bucket:** on an arm at the **+Y end**: Y 351–511, 200 mm wide. Its bottom is about 108 mm above ground in this pose.
- **Lidar:** the round part on the deck near X ≈ −30, Y ≈ −15. Its top is about 296 mm above ground.
  Rough; measure the real scan-plane height and the offset from the rover centre before writing the URDF.
- **Driving front is the −Y end.** The bucket is at the **back** (+Y), the same as the old rover (team, 2026-12-15).
  In robot axes (x forward), forward = model −Y.

## Pi Camera mount (2026-12-16)
- Camera Module 3 Wide NoIR on CAM0, in a yellow 3D-printed holder on the front edge of the deck, facing forward.
- **Front of the camera is 0.23 m ahead of the lidar centre** (team measurement). Lidar centre is at x 0.0, y +0.038
  (4-face wall test), so the camera front sits at about x +0.23 in base_link.
- **Height:** lens centre **0.24 m** above the floor (team measurement). **Tilt: 0°** (level).
- **Sideways:** at the exact centre of the metal plate (rover centreline, y = 0). The lidar is at y = +0.038
  (4-face wall test), so the camera is **3.8 cm right of the lidar centre**.
- **Camera pose in base_link:** x **+0.23**, y **0.00**, z **0.24**, roll/pitch/yaw 0 (looking straight ahead).
  Relative to the lidar centre: 0.23 m ahead, 0.038 m to the right.
