# Hardware

Every wire with its pin: [docs/STM32_WIRING.md](docs/STM32_WIRING.md), from "Wiring as built" on.

| Part | Where it is connected |
|---|---|
| Raspberry Pi 5, 4 GB | main computer, Ubuntu 24.04 |
| STM32F401CCU6 "Black Pill" | Pi, serial port (`/dev/ttyAMA0`) |
| [RPLIDAR A2M8](https://robu.in/product/rp-lidar-a2m8-360-degrees-laser-range-finder-12-meter-range/) | Pi, USB (`/dev/rplidar`) |
| [Pi Camera 3 Wide NoIR](https://robu.in/product/raspberry-pi-camera-3-noir-wide/) | Pi, CAM0 |
| [MPU6050](https://robu.in/product/mpu-6050-gyro-sensor-2-accelerometer/), gyro | STM32, I2C |
| AS5600, encoder on the lift's drum | STM32, the same I2C wires |
| FlySky receiver, i-BUS | STM32 |
| [ElectroCraze 20D-BD v2](https://www.technobotix.in/products/c2b1c06ae4/1781252000021226071), motor driver, two channels | STM32, one signal for each side |
| [Tilt servo, 60 kg·cm](https://robu.in/product/ultra-torque-quarter-scale-60kgcm-metal-gear-servo-motor/) | STM32 |
| Lift: DC motor behind a driver with a servo signal | STM32, one signal |
| Arduino Nano with INA226 and a 100 A / 75 mV shunt, display | Pi, USB. Logs voltage, current, energy |
| TF-Luna, distance sensor | Nano. Being tried, switched off |
| Battery | LiPo 3S 3500 mAh, behind an E-stop |

## Motor driver: ElectroCraze 20D-BD v2

From the [brochure](https://www.technobotix.in/ElectroCraze_20D-BD_v2_Brochure.pdf), read 2026-12-15:

- One board, two brushed channels: 20 A continuous / 24 A peak per channel, with current limiting.
- Input 12–24 V (3S–6S). **A 3S pack sags below 12 V under load**, so expect possible cut-outs near empty. Test this.
- Standard servo input. Throttle centre is 1460–1540 µs, with a 40 µs deadband. Signal-loss protection stops the motors.
- **Mode switch must be in the middle (Normal):** cables 1 and 2 drive channels 1 and 2 independently. Restart after changing it.
  Leave cable 3 (invert) unconnected.
- BEC is 6 V / 300 mA. **Do not connect its red wire.** Ground must still be shared.
- There are no forward/reverse/brake settings to program, and no LVC is documented.
- Forward is above 1500 µs on both sides (wired so since 2026-12-26).

## Drive motors

Taken from a dismantled [kids' 6 V ride-on jeep](https://nextgentoys.in/products/kids-electric-ride-on-car-with-remote-control-6v-dual-battery-led-lights-3-7-years-blue-cross-country-jeep).
Four motors, two per side, each side on one ESC (skid steer).

## Lift

A DC motor winds a rope on a 25 mm drum and pulls the arms up. The AS5600 on the drum's shaft tells the STM32 where the arms are. The whole travel is less than one turn.
The STM32 drives to an encoder value and holds it there (`firmware/stm32_esc/src/lift.h`). Poses are set in the dashboard.

## Sizes

- Front of the tyres 32 cm ahead of the middle between the wheels, end of the bucket 45 cm behind it, 45 cm wide. The bucket is at the **back**.
- Lidar plane 28 cm above the ground, level. Its direction on the rover is measured against a wall (`lidar_yaw`, dashboard, page Sensors).
- Camera lens 22.5 cm above the ground and 22.5 cm ahead of the middle, 9.6° down ([cad/README.md](cad/README.md)).
