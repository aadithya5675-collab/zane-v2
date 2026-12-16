# STM32F401CCU6 (Black Pill) wiring — Pi 5 ↔ STM32 split

Board: [robu.in STM32F401CCU6 minimum system board](https://robu.in/product/stm32f401ccu6-minimum-system-board-microcomputer-stm32-arm-core-board/)
(WeAct-style Black Pill: 256 KB flash, 64 KB RAM, 84 MHz, 25 MHz crystal).
Datasheets: [STM32F401CC](https://www.st.com/en/microcontrollers-microprocessors/stm32f401cc.html),
[RM0368 reference manual](https://www.st.com/resource/en/reference_manual/rm0368-stm32f401xbc-and-stm32f401xde-advanced-armbased-32bit-mcus-stmicroelectronics.pdf),
[MPU-6050](https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Datasheet1.pdf),
[BTS7960 (IBT-2)](https://www.infineon.com/dgdl/Infineon-BTS7960-DS-v01_00-en.pdf).
Researched with Gemini (agy) 2026-12-16; the two datasheet URLs marked unverified by Gemini are the MPU and BTS7960 ones.

## Who does what
- **STM32:** drive ESC (2 ch), lift (IBT-2 + pot), tilt servo, MPU6050; runs excavate/dump; stops everything if the Pi goes quiet.
- **Pi 5:** lidar, camera, map, obstacles, craters, path; talks to the STM32 over UART with **micro-ROS**.

## Pins that are already taken on the Black Pill — do not use
PC13 (LED), PA0 (KEY button), PA11/PA12 (USB), PA13/PA14 (SWD), PH0/PH1 (25 MHz crystal), PC14/PC15 (32 kHz crystal), BOOT0.

## Pin map

| Function | STM32 pin | Peripheral | Goes to | Notes |
|---|---|---|---|---|
| **UART TX → Pi** | **PA9** | USART1_TX | Pi **pin 10** (GPIO15, RXD) | micro-ROS serial transport |
| **UART RX ← Pi** | **PA10** | USART1_RX | Pi **pin 8** (GPIO14, TXD) | TX/RX crossed over |
| **GND** | G | — | Pi **pin 6** (GND) | common ground is required |
| ESC right (ch 1) | **PB4** | TIM3_CH1, 50 Hz | ElectroCraze servo cable 1 signal | forward is below 1500 µs (floor test) |
| ESC left (ch 2) | **PB5** | TIM3_CH2, 50 Hz | ElectroCraze servo cable 2 signal | ESC red (6 V BEC) wire **not** connected |
| Tilt servo | **PB0** | TIM3_CH3, 50 Hz | 60 kg·cm servo signal | 500–2500 µs over 270° |
| Lift IBT-2 RPWM | **PA15** | TIM2_CH1, ~20 kHz | IBT-2 RPWM | one direction |
| Lift IBT-2 LPWM | **PB3** | TIM2_CH2, ~20 kHz | IBT-2 LPWM | other direction |
| Lift IBT-2 R_EN + L_EN | **PB12** | GPIO out | IBT-2 R_EN and L_EN (tied) | low = lift motor off |
| Lift potentiometer | **PA1** | ADC1_IN1 (12-bit) | pot wiper | pot ends to STM32 3.3 V and GND |
| MPU6050 SCL | **PB6** | I2C1_SCL | GY-521 SCL | 400 kHz; module has its own pull-ups |
| MPU6050 SDA | **PB7** | I2C1_SDA | GY-521 SDA | address 0x68 (AD0 to GND) |
| MPU6050 INT (optional) | PB8 | GPIO in | GY-521 INT | data-ready, not needed at first |
| Battery voltage (optional) | PA4 | ADC1_IN4 | divider from battery | e.g. 10 k / 2.2 k for 3S |
| Status LED | PC13 | on board | — | heartbeat / link state |

All three 50 Hz servo-type signals share TIM3, so they run off one timer at the same rate; the lift's fast PWM
has TIM2 to itself; USART1 and I2C1 use their default Arduino pins.

## Power
- **STM32:** 5 V into the Black Pill's **5V** pin (its regulator makes 3.3 V), from a 5 V BEC after the E-stop,
  or from the Pi's 5 V pin (2/4) if the Pi has its own supply. GND to the common ground.
- **MPU6050 (GY-521):** VCC from the STM32's **3V3** pin (the module also accepts 5 V), GND common.
- **Lift pot:** ends to STM32 **3V3** and **GND**, never 5 V (ADC max 3.3 V).
- **IBT-2:** logic VCC 5 V, motor power from the battery (after E-stop). Its inputs go through a 74HC244 at 5 V, whose
  high threshold is ~3.5 V; 3.3 V usually works but is below spec — if the lift misbehaves, add a 3.3→5 V level shifter.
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
