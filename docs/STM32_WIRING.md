# STM32F401CCU6 (Black Pill) wiring — Pi 5 ↔ STM32 split

Board: [robu.in STM32F401CCU6 minimum system board](https://robu.in/product/stm32f401ccu6-minimum-system-board-microcomputer-stm32-arm-core-board/)
(WeAct-style Black Pill: 256 KB flash, 64 KB RAM, 84 MHz, 25 MHz crystal).
Datasheets: [STM32F401CC](https://www.st.com/en/microcontrollers-microprocessors/stm32f401cc.html),
[RM0368 reference manual](https://www.st.com/resource/en/reference_manual/rm0368-stm32f401xbc-and-stm32f401xde-advanced-armbased-32bit-mcus-stmicroelectronics.pdf),
[MPU-6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf),
[BTS7960 (IBT-2)](https://www.infineon.com/dgdl/Infineon-BTS7960-DS-v01_00-en.pdf).
Researched with Gemini (agy) 2026-12-16; the two datasheet URLs marked unverified by Gemini are the MPU and BTS7960 ones.

## Who does what
- **STM32:** drive ESC (2 ch), lift (servo signal), tilt servo, MPU6050; runs excavate/dump; stops everything if the Pi goes quiet.
- **Pi 5:** lidar, camera, map, obstacles, craters, path; talks to the STM32 over UART with **micro-ROS**.

## Pins that are already taken on the Black Pill — do not use
PC13 (LED), PA0 (KEY button), PA11/PA12 (USB), PA13/PA14 (SWD), PH0/PH1 (25 MHz crystal), PC14/PC15 (32 kHz crystal), BOOT0.

## Pin map (first plan; the pins in use: "Wiring as built" at the end)

| Function | STM32 pin | Peripheral | Goes to | Notes |
|---|---|---|---|---|
| **UART TX → Pi** | **PA9** | USART1_TX | Pi **pin 10** (GPIO15, RXD) | micro-ROS serial transport |
| **UART RX ← Pi** | **PA10** | USART1_RX | Pi **pin 8** (GPIO14, TXD) | TX/RX crossed over |
| **GND** | G | — | Pi **pin 6** (GND) | common ground is required |
| ESC right (ch 1) | **PB4** | TIM3_CH1, 50 Hz | ElectroCraze servo cable 1 signal | forward is below 1500 µs (floor test) |
| ESC left (ch 2) | **PB5** | TIM3_CH2, 50 Hz | ElectroCraze servo cable 2 signal | ESC red (6 V BEC) wire **not** connected |
| Tilt servo | **PB0** | TIM3_CH3, 50 Hz | 60 kg·cm servo signal | 500–2500 µs over 270° |
| Lift (servo signal) | **PB1** | TIM3_CH4, 50 Hz | lift's servo-board signal input | one signal pin, like the tilt; the lift's own board closes the loop on its pot |
| MPU6050 SCL | **PB6** | I2C1_SCL | GY-521 SCL | 400 kHz; module has its own pull-ups |
| MPU6050 SDA | **PB7** | I2C1_SDA | GY-521 SDA | address 0x68 (AD0 left unconnected: the module pulls it low) |
| MPU6050 INT (optional) | PB8 | GPIO in | GY-521 INT | wired, not used by the code |
| Battery voltage (optional) | PA4 | ADC1_IN4 | divider from battery | e.g. 10 k / 2.2 k for 3S |
| Status LED | PC13 | on board | — | heartbeat / link state |

All four 50 Hz servo-type signals (2 ESC, tilt, lift) share TIM3 (CH1–CH4), one timer at one rate;
USART1 and I2C1 use their default Arduino pins. (Operator 2026-12-16: the lift is driven by one servo signal like the tilt,
not by STM32 PWM to the IBT-2 + pot.)

## Power
- **STM32:** 5 V into the Black Pill's **5V** pin (its regulator makes 3.3 V), from a 5 V BEC after the E-stop,
  or from the Pi's 5 V pin (2/4) if the Pi has its own supply. GND to the common ground.
- **MPU6050 (GY-521):** VCC from the STM32's **3V3** pin (the module also accepts 5 V), GND common.
- **Lift:** its board's power as wired today; only its signal comes from PB1, GND common.
- **Tilt servo:** its own 6–8.4 V UBEC (stall 4–6.5 A), signal from PB0, GND common.
- **ESC:** signals are 3.3 V — already proven: the floor tests drove this ESC from the Pi's 3.3 V GPIO.

## Pi side
- UART: the header UART on GPIO14/15 (`enable_uart=1` is already in `config.txt`); make sure no serial login console
  runs on it. micro-ROS agent: `ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyAMA0 -b 115200`
  (device name to be confirmed on the Pi).
- GPIO 12/13 (old ESC pins) and the MPU on the Pi's I2C bus are freed.

## micro-ROS on this chip — to confirm first
- The official `micro_ros_platformio` board list has no F401 (its STM32 boards are Portenta H7 and Olimex E407).
  The F401 has 64 KB RAM, the same as a Teensy 3.1, which micro-ROS supports with `colcon_lowmem.meta`.
- So step 1 is a build-only test: a micro-ROS node with the planned topics, built for the F401 with the low-memory
  config, checking it fits in 256 KB flash / 64 KB RAM. If it does not fit, the official alternative is
  `micro_ros_stm32cubemx_utils` (STM32CubeIDE + FreeRTOS), which supports any STM32.


## Wiring as built (operator, 2026-12-17) — supersedes the pin table above where they differ
| From | To |
|---|---|
| Pi GPIO14 TX (pin 8) | STM32 PA10 |
| Pi GPIO15 RX (pin 10) | STM32 PA9 |
| Pi GND | STM32 GND |
| MPU6050 VCC / GND / SCL / SDA / AD0 | 3V3 / GND / PB6 / PB7 / GND (0x68) |
| FlySky i-BUS | PA3 (USART2 RX); receiver VCC from the 5 V buck |
| Left ESC signal / right ESC signal (forward = above 1500 µs, 2026-12-26) | PB9 / PB1 (TIM4 CH4 / TIM3 CH4); PB0 died 2026-12-25 |
| Tilt servo signal / lift signal | PB4 / PB5 (TIM3 CH1 / CH2; swapped 2026-12-25), tilt power from the servo BEC; lift = servo-type signal, 1500 us stop, run to the AS5600's value (src/lift.h) |
| STM32 5V / GND | 5 V buck OUT+ / OUT- |
All grounds common. Modes and protocol: docs/STM32_PROTOCOL.md.

## Data logger (2026-12-31, not connected yet, through the XIAO since that evening: one USB cable to the Pi; program: `firmware/nano_logger/nano_logger.ino`, read by `battery.py`; printable sheet: `docs/SENSOR_WIRING.pdf`)
Shunt: **100 A / 75 mV** (0.00075 Ω, operator, 31 December), a block of its own in the battery line. The INA226 board only measures the voltage across it. **The small resistor on that board (R100 or R010) has to come off.**

| From | To |
|---|---|
| Battery + | one **big bolt** of the shunt (thick), and the Nano's **VIN** (thin, 12.6 V at most) |
| other **big bolt** of the shunt | E-stop switch, then the rest of the rover (thick) |
| small screw of the shunt, battery side | INA226 **IN+** (thin, as short as possible) |
| small screw of the shunt, rover side | INA226 **IN−** (thin, as short as possible) |
| INA226 **VBUS** (or VBS) | the screw of IN− (thin) |
| Battery − | Nano **GND** (thin), and the rover as before |
| INA226 and OLED: VCC / GND / SDA / SCL | Nano 5V / GND / A4 / A5; A0 and A1 of the INA226 to GND (0x40) |
| Button (may stay out) | Nano D2 and GND: held 1 s = energy and time to 0 |
| Nano **TX (D1)** | 1 kΩ, then XIAO **D10**; from D10 2 kΩ to GND. **Never without them: TX has 5 V, the XIAO stands 3.3** |
| Nano GND | XIAO GND |
| Nano USB | free on the rover (upload only). Without a XIAO on the Pi: any USB-A port of the Pi, then it is read there |

- It reads up to 109 A in steps of 3 mA; below 33 mA it shows 0.
- Resistor left on the INA226 board: it draws current through the thin wires, and they lose part of the voltage. With 0.05 Ω of wires and contacts R100 reads a third too low, R010 a sixth of the truth. Nothing burns.
- **No thick battery wire to IN+ or IN−.**
- The shunt is one constant, `SHUNT_OHMS`, at the top of the sketch (no button or key changes it).
- Test: the mAh the charger puts back after a run against the mAh of the logger.
- Rulebook page 4: a bought ("COTS") logger between the battery and the kill switch (else 30 points less), high up and easy to see, records the energy. This one records energy, but is self-built: ask the judges whether it counts.
- A Nano with a CP2102 USB chip would take the lidar's name `/dev/rplidar`: use one with a CH340, FT232 or 16U2.
- Pi off and logger on: the Pi's light must stay dark, else the Nano feeds it through the USB cable.
- Test on a PC: `g++ -std=c++17 -I firmware/nano_logger/test/stub -o /tmp/nl firmware/nano_logger/test/test_logger.cpp && /tmp/nl`

## TF-Luna on a servo, with a Seeed XIAO ESP32 (2026-12-31, for a first test; the rover does not use it yet)
| From | To |
|---|---|
| TF-Luna 1 (+5 V) / 3 (TXD) / 4 (GND) | XIAO 5V / D7 / GND; 2, 5 and 6 open |
| Servo signal | XIAO D3 |
| Servo + / - | a 5 V supply of its own, 2 A or more; its - also to XIAO GND |
| Data logger | XIAO D10 and GND, see above |
| XIAO USB-C | laptop or Pi. On the Pi `battery.py` reads the port and hands the distances on (`/luna_raw`) |

Program `firmware/tf_scan/tf_scan.ino`, test `bench/scan_check.py`. Lens 19 cm above the ground, 20 degrees down, below the camera, 30 degrees to each side.

## Distance sensors on the Pi (2026-12-29, not connected and not planned any more; test: `bench/tof_check.py`)
| Sensor, wire | Pi pin |
|---|---|
| TF-Luna 1 (+5 V) / 2 (RXD) / 3 (TXD) / 4 (GND) | 2 (5 V) / 7 (GPIO4) / 29 (GPIO5) / 30 (GND); 5 and 6 open; `dtoverlay=uart2-pi5` -> `/dev/ttyAMA2` |
| both VL53L0X VIN / GND / SDA / SCL | 1 (3.3 V, never 5 V) / 9 (GND) / 3 (GPIO2) / 5 (GPIO3); `dtparam=i2c_arm=on` |
| VL53L0X XSHUT left / right | 11 (GPIO17) / 13 (GPIO27); GPIO1 open |
