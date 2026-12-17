Below is a concrete, hardware-specific engineering reference for your **STM32F401CCU6 Black Pill** (`ststm32` / `Arduino_Core_STM32` / `blackpill_f401cc`) skid-steer rover.

---

## 1. FlySky i-BUS Protocol, Non-Blocking Parser & Receiver Failsafe

### Frame Format & Timing
* **Serial parameters:** `115200` baud, `8N1`, uninverted `3.3 V` TTL (idle `HIGH`).
* **Total frame length:** **32 bytes** ([bmellink/IBusBM](https://github.com/bmellink/IBusBM/blob/master/src/IBusBM.cpp), [Betaflight `src/main/rx/ibus.c`](https://github.com/betaflight/betaflight/blob/master/src/main/rx/ibus.c), [iNav `src/main/rx/ibus.c`](https://github.com/iNavFlight/inav)).
  * **Byte 0:** `0x20` (total length = 32 bytes).
  * **Byte 1:** `0x40` (command code = servo/channel data).
  * **Bytes 2–29:** **14 channels**, each `uint16_t` **little-endian** (`lowByte | (highByte << 8)`), values nominally `1000–2000 µs` (`0x03E8`–`0x07D0`). Unused channels on a 6-ch (`FS-iA6B`) or 10-ch (`FS-iA10B`) receiver typically default to `1500` (`0x05DC`).
  * **Bytes 30–31:** `uint16_t` **little-endian checksum**:
    $$\text{checksum} = \text{0xFFFF} - \sum_{i=0}^{29} \text{byte}[i]$$
    (Equivalently, $\left(\sum_{i=0}^{29} \text{byte}[i]\right) + \text{rxChecksum} == \text{0xFFFF}$).
* **Frame period:** **~7.0–7.7 ms** (~130–143 Hz; transmitted every second `3.85 ms` AFHDS-2A RF packet). At `115200` 8N1, 32 bytes take `~2.78 ms` on the wire, leaving a **~4.2–4.9 ms inter-frame idle gap**.

### Robust Non-Blocking Parser State Machine (with Resync)
Call `pollIbus()` every `loop()` pass; never block waiting for 32 bytes:
1. **Inter-byte gap reset:** Before reading each incoming byte, check `uint32_t nowUs = micros()`. If `idx > 0 && (nowUs - lastByteUs) > 1500` (Betaflight uses `IBUS_FRAME_GAP = 500 µs` in ISR; `1500 µs` is safe when polling in `loop()`), set `idx = 0`. Because the normal inter-frame gap is `>4 ms`, this guarantees alignment to the next frame boundary.
2. **State `idx == 0` (`WAIT_LEN`):** Only accept `b == 0x20`; store `buf[0] = b`, `idx = 1`.
3. **State `idx == 1` (`WAIT_CMD`):** Check `b == 0x40`. If `b == 0x40`, `buf[1] = b`, `idx = 2`. If not: if `b == 0x20`, stay at `idx = 1` (overlap resync); otherwise reset `idx = 0`.
4. **State `idx == 2..31` (`READ_BODY`):** Store `buf[idx++] = b`.
5. **Frame completion (`idx == 32`):** Compute `sum = 0xFFFF - sum(buf[0..29])`.
   * **If checksum matches:** Extract all channels, verify reasonable bounds (e.g., `800 <= ch <= 2200` for active channels), update `lastValidIbusMs = millis()`, set `idx = 0`.
   * **If checksum fails:** Increment error counter and reset `idx = 0` (optionally scan `buf[1..31]` for `0x20, 0x40`, though the `1500 µs` gap check already resyncs cleanly on the next packet `≤7.7 ms` later).

### FS-iA6B Behavior on Signal Loss & FS-i6 Configuration
* **Critical gotcha:** Unlike some receivers (e.g., FS-A8S) that stop sending frames on RF loss, the **FS-iA6B keeps streaming valid 32-byte i-BUS frames (`0x20 0x40` + valid checksum)** when the transmitter turns off or goes out of range. Without transmitter failsafe configured, it holds the last received positions, so **a frame-arrival timeout alone will NOT catch RF signal loss**.
* **Configuring FS-i6 failsafe so CH6 forces `OFF`:**
  1. Put `SwC` (or whichever 3-pos switch is mapped to **CH6**) into the **`OFF` (~1000 µs)** position and center your drive/steering sticks (`~1500 µs`).
  2. On FS-i6: **Menu → System setup → Failsafe**.
  3. Enable failsafe (`ON`) on **CH6** (saving `~1000 µs`), and also enable failsafe (`ON`) on your throttle/steering stick channels at neutral (`1500 µs`) so even hardware PWM outputs go neutral. Press and hold **CANCEL** to save.
  4. *(Optional distinction trick)*: Similar to Betaflight's "invalid pulse" method, you can temporarily push CH6's lower endpoint slightly past 100% / subtrim down when saving failsafe so RF loss outputs e.g. `~950 µs` while normal switch `OFF` outputs `~1000 µs`, then restore endpoints—allowing firmware to log RF failsafe separately while still treating `<1250 µs` as `OFF`.
* **Recommended receiver-loss timeout:** **`75–100 ms`** (`~10–13` missed frames) on `lastValidIbusMs` for unplugged wire / dead receiver power, paired with **CH6 `< 1250 µs` (or out-of-range `<800` / `>2200`) → `OFF`** for RF link loss.

---

## 2. Mode Switch Robustness (`CH6` 3-Position Switch)

### Thresholds with Hysteresis
With nominal `1000` (`OFF`), `1500` (`MANUAL`), `2000` (`AUTONOMY`), use `50 µs` hysteresis bands around `1250` and `1750`:
* **Immediate `OFF`:** `ch6 < 800 || ch6 > 2200 || rxTimeout`
* **`OFF`:** `ch6 < 1250`
* **`MANUAL`:** `1300 <= ch6 <= 1700`
* **`AUTONOMY`:** `ch6 > 1750`
* Inside `1250..1300` or `1700..1750`: hold previous mode (unless `rxTimeout` forces `OFF`).

### Asymmetric Debounce (in valid i-BUS frames, `~7.7 ms`/frame)
* **Any mode → `OFF`:** **1 valid frame** (immediate—never delay safety cutoff).
* **`AUTONOMY` / `OFF` → `MANUAL`:** **2–3 consecutive valid frames** (`~15–23 ms`) for crisp human override without single-frame glitching.
* **`OFF` / `MANUAL` → `AUTONOMY`:** **5 consecutive valid frames** (`~38 ms`). Remember: flipping a 3-pos switch from `1000` to `2000` passes briefly through `1500` (`MANUAL`); 5-frame entry debounce prevents bouncing, and entering `AUTONOMY` should still wait for the Pi stop precondition below.

### Transitions & Safety Interlocks
* **Any mode → `OFF`:** Immediate. Set ESCs (`PB0`, `PB1`) to `1500 µs` neutral, clear drive targets, reset PID, and de-energize servos (see below).
* **`AUTONOMY` → `MANUAL`:** Immediate (after 2–3 frame debounce). Drop Pi command authority immediately, ignore/reject incoming Pi motion commands (ack with `MODE_REJECTED` / `CURRENT_MODE = MANUAL`), zero any residual Pi velocity command, reset PID, and hand control to RX sticks.
* **`OFF` → `AUTONOMY` (and `MANUAL` → `AUTONOMY`):**
  1. Require active Pi heartbeat (valid CRC frame received within last `200–300 ms`).
  2. Enter an intermediate `AUTO_WAIT_SAFE` sub-state with ESCs at **`1500 µs` neutral** until the Pi sends a fresh **explicit `STOP` / zero-command frame** (`speed == 0 && yawRate == 0`, or explicit `ARM_AUTO`) **after** seeing STM32 telemetry report `AUTONOMY` (or `AUTO_WAIT_SAFE`)—this prevents stale queued Pi commands from lurching the rover on switch flip.
* **PID integrator & derivative reset:** On **every** mode transition (`OFF ↔ MANUAL ↔ AUTONOMY`), reset `yawPid.integral = 0`, `yawPid.prevGyro = gyroZ_dps`, and any ramp/slew limiters. Also reset/decay `integral` if the rover is stationary (`|fwd| < 0.05 && |steer| < dz`).

### Servo Handling (`PB4` Tilt, `PB5` Lift — Custom DC-Motor + Pot Board)
* **On → `OFF`:** Set `PB4` and `PB5` PWM compare values to **`0 µs` (0% duty, steady LOW)**. Standard RC servos and well-behaved DC-motor+pot servo boards detect pulse timeout (`~40–100 ms` with no rising edge) and disable their H-bridge outputs (freewheel/brake off), eliminating stall current and motor hunting while off. *(Verify your custom board's firmware does indeed tri-state the H-bridge when pulses stop rather than latching the last target or faulting!)*
* **On `MANUAL ↔ AUTONOMY`:** **HOLD the last commanded `tiltUs` and `liftUs`** (bumpless transfer). Do **not** output `0 µs` or snap to `1500 µs` during `MANUAL ↔ AUTONOMY`, or a lifted/tilted mechanism will drop or slam to center while switching modes.

---

## 3. Skid-Steer Manual Mixing with Gyro Yaw-Rate PID

### Stick Conditioning (Deadzone + Expo)
Normalize RX forward (`fwdCh`) and steering (`turnCh`) from `[1000, 2000]` to `[-1.0, +1.0]`:
```cpp
float normalizeStick(uint16_t us, uint16_t deadzoneUs = 35, float expo = 0.35f) {
  float x = constrain(((float)us - 1500.0f) / 500.0f, -1.0f, 1.0f);
  float dz = (float)deadzoneUs / 500.0f;
  if (fabsf(x) <= dz) return 0.0f;
  float mag = (fabsf(x) - dz) / (1.0f - dz);
  float s = (x >= 0.0f) ? mag : -mag;
  return (1.0f - expo) * s + expo * s * s * s;
}
```
* Recommended: `deadzoneUs = 30–40 µs`, `expo = 0.30–0.40` on steering (and `0.15–0.25` on throttle).

### Gyro Yaw-Rate PID + Steering-Priority Saturation + Reverse
1. **Target & measurement:**
   * `targetYawDps = steer * MAX_YAW_RATE_DPS` (start around `150–200 °/s`).
   * Calibrate MPU6050 Z-gyro bias at boot (~500 samples while stationary; abort/retry if variance is high). Use MPU6050 DLPF (`CONFIG = 0x03`, ~42 Hz) so motor vibration doesn't alias into the PID.
   * **Reverse in manual:** Keep `fwd ∈ [-1, +1]`. Because `targetYawDps` is a physical angular velocity (`°/s`), **do not flip steering sign when reversing**—physical gyro feedback matches stick direction consistently even when driving backward or pivoting in place.
2. **Speed-scaled `Kp` (race-bot / Betaflight TPA pattern):**
   * At high forward speed, tire/track dynamics and actuation latency amplify yaw oscillation ("speed wobble"). Race-bot / TPA control attenuates `Kp` linearly above a throttle breakpoint (e.g., `attenStart = 0.30`, `kAtten = 0.35–0.50`):
     ```cpp
     float speedAbove = fmaxf(0.0f, fabsf(fwd) - 0.30f) / 0.70f;
     float kpEff = Kp_base * (1.0f - 0.40f * speedAbove); // 100% -> 60% Kp at full throttle
     ```
   * Compute PID with **derivative-on-measurement** (`dMeas = (gyroZ_lpf - prevGyroZ_lpf) / dt`) to avoid derivative kick on sharp stick inputs, plus anti-windup clamp `|I_term| <= 0.15f`:
     ```cpp
     float err = targetYawDps - gyroZ_dps;
     float turnCmd = Kff * targetYawDps + kpEff * err + integral - Kd * dMeas;
     ```
3. **Steering-priority saturation:**
   Guarantees full yaw authority even at `fwd = ±1.0` by trimming forward speed rather than clipping differential torque:
   ```cpp
   float turnClamped = constrain(turnCmd, -1.0f, 1.0f);
   float maxFwd      = 1.0f - fabsf(turnClamped);
   float fwdClamped  = constrain(fwd, -maxFwd, maxFwd);
   float leftCmd     = fwdClamped + turnClamped;   // verify L/R signs on bench!
   float rightCmd    = fwdClamped - turnClamped;
   ```
4. **ESC `±40 µs` deadband compensation:**
   Without compensation, `|cmd| < 0.08` produces zero motor torque and causes PID deadband hunting. Map outside a tiny zero threshold (`0.01`) directly past the ESC deadband:
   ```cpp
   uint16_t cmdToEscUs(float u) {
     if (fabsf(u) < 0.01f) return 1500;
     const float db = 36.0f; // slightly below physical ±40 us edge to prevent buzzing
     float mag = db + fabsf(u) * (500.0f - db);
     return (uint16_t)lroundf(constrain(1500.0f + (u > 0 ? mag : -mag), 1000.0f, 2000.0f));
   }
   ```
* **Starting gains (`200 Hz` loop, `MAX_YAW_RATE_DPS = 180`):** `Kff = 0.0040` (`~0.72` at full stick), `Kp_base = 0.0025`, `Ki = 0.0010` (only active when moving or turning), `Kd = 0.00008`. Tune `Kp_base` first with `Ki = Kd = Kff*0.7` until brisk response without high-speed oscillation, then add `Kd` and small `Ki`.

---

## 4. `Arduino_Core_STM32` (`ststm32`) Specifics

### `HardwareTimer` on `TIM3` (4-Ch, 50 Hz, µs Control, Safe `0` Duty)
* Pin mapping on `STM32F401CC`: `PB4 = TIM3_CH1` (Tilt), `PB5 = TIM3_CH2` (Lift), `PB0 = TIM3_CH3` (Right ESC), `PB1 = TIM3_CH4` (Left ESC).
* **Do not use `setPWM()`** for runtime updates (`setPWM()` only accepts `0–100%` duty, which has `200 µs` resolution at `50 Hz`). Instead use `setOverflow(..., MICROSEC_FORMAT)` + `setCaptureCompare(..., MICROSEC_COMPARE_FORMAT)` ([HardwareTimer Wiki](https://github.com/stm32duino/Arduino_Core_STM32/wiki/HardwareTimer-library)):
  ```cpp
  HardwareTimer *tim3 = new HardwareTimer(TIM3);

  void initOutputsSafe() {
    tim3->setOverflow(20000, MICROSEC_FORMAT); // 50 Hz shared period
    tim3->setMode(1, TIMER_OUTPUT_COMPARE_PWM1, PB4); // Tilt
    tim3->setMode(2, TIMER_OUTPUT_COMPARE_PWM1, PB5); // Lift
    tim3->setMode(3, TIMER_OUTPUT_COMPARE_PWM1, PB0); // Right ESC
    tim3->setMode(4, TIMER_OUTPUT_COMPARE_PWM1, PB1); // Left ESC

    // Set safe compare values BEFORE starting the timer
    tim3->setCaptureCompare(1, 0,    MICROSEC_COMPARE_FORMAT);
    tim3->setCaptureCompare(2, 0,    MICROSEC_COMPARE_FORMAT);
    tim3->setCaptureCompare(3, 1500, MICROSEC_COMPARE_FORMAT);
    tim3->setCaptureCompare(4, 1500, MICROSEC_COMPARE_FORMAT);
    tim3->resume();
  }
  ```
* **Turning pulses OFF safely:** Use `tim3->setCaptureCompare(ch, 0, MICROSEC_COMPARE_FORMAT)`. In `TIMER_OUTPUT_COMPARE_PWM1`, output is `HIGH` while `CNT < CCRx`; at `CCRx == 0`, the pin stays actively driven **`LOW` (0 V, 0% duty)**, and preload updates synchronously at the period boundary without glitching an active pulse. Avoid `pauseChannel()` for `OFF`, because disabling `CCxE` can cut an active pulse mid-`HIGH` or leave the pin floating.

### `HardwareSerial` Instances & `SERIAL_RX_BUFFER_SIZE`
* In `Arduino_Core_STM32`, `BLACKPILL_F401CC` (`variants/Generic_F401Cx`) sets `SERIAL_UART_INSTANCE = 1` (`PA10`/`PA9`).
* Declare both ports explicitly with `PinName`s (using `NC` for TX on `USART2` so `PA2` stays free):
  ```cpp
  HardwareSerial PiSerial(PA10, PA9);  // USART1: RX=PA10, TX=PA9
  HardwareSerial IbusSerial(PA3, NC);  // USART2: RX-only on PA3, TX=NC
  ```
  *(Note: if USB CDC is NOT enabled, `Serial` in the core may also bind to `USART1`; either enable USB CDC (`-DPIO_FRAMEWORK_ARDUINO_ENABLE_CDC -DUSBCON`) so `Serial` is USB and `Serial1` / `PiSerial` is `USART1`, or use the core's `Serial1` directly if `-DENABLE_HWSERIAL1` is active—avoid instantiating two `HardwareSerial` objects on `USART1` simultaneously.)*
* **Buffer size:** Default `SERIAL_RX_BUFFER_SIZE` in `Arduino_Core_STM32` `HardwareSerial.h` is **64 bytes** (only two 32-byte i-BUS frames). Override in `platformio.ini`:
  ```ini
  build_flags =
    -DSERIAL_RX_BUFFER_SIZE=256
    -DSERIAL_TX_BUFFER_SIZE=256
  ```

### `IWatchdog` & DFU Interaction
* Include `<IWatchdog.h>`: `IWatchdog.begin(500000)` (`500 ms`, max `IWDG_TIMEOUT_MAX` is `~32.7 s` at 32 kHz LSI). Call `IWatchdog.reload()` **only** at the bottom of a healthy `loop()`. Check `IWatchdog.isReset()` at startup for telemetry.
* **DFU interaction:** Once started, **STM32 IWDG cannot be stopped by software** except by a hardware reset (ST `RM0368`).
  * **Hardware DFU (`BOOT0=1` + `NRST` reset):** Resets the chip cleanly; because option bit `WDG_SW` defaults to software-start, IWDG is **disabled** in DFU mode—no issue.
  * **Software jump to `0x1FFF0000`:** Will fail in an infinite reset loop if `IWatchdog.begin()` was already called! If you ever add a "reboot to DFU" command from the Pi, write a magic flag to `RTC->BKP0R` and call `NVIC_SystemReset()`, then jump to `0x1FFF0000` at the top of `setup()` **before** `IWatchdog.begin()`.

### Avoiding Blocking `Wire` Calls & I2C Bus Recovery
* **Important:** Unlike AVR/ESP32, `stm32duino/Arduino_Core_STM32` **`TwoWire` (`Wire.h`) does NOT implement `Wire.setWireTimeout()` or `WIRE_HAS_TIMEOUT`**.
* Under the hood, `libraries/Wire/src/utility/twi.c` passes `I2C_TIMEOUT_TICK` (default `100 ms` in `twi.h`) to `HAL_I2C_Master_Transmit` / `Receive` and returns `4` (`I2C_TIMEOUT`) from `endTransmission()`. You can shorten `I2C_TIMEOUT_TICK` via `-DI2C_TIMEOUT_TICK=10` in `build_flags` (verify exact macro name in your installed core's `twi.h`) so a hung bus doesn't trip a `500 ms` IWDG.
* **Runtime I2C recovery (9-clock clear):** `Wire.begin()` calls `TwoWire::recoverBus()` at startup, but at runtime if `endTransmission() != 0` or `requestFrom() != expected`:
  1. `Wire.end();`
  2. Set `PB6` (`SCL`) and `PB7` (`SDA`) to `OUTPUT_OPEN_DRAIN`, `HIGH`.
  3. Toggle `PB6` LOW/HIGH `9–16` times (`delayMicroseconds(5)` half-period) until `digitalRead(PB7) == HIGH`, then emit a `STOP` (`SDA LOW → SCL HIGH → SDA HIGH`).
  4. `Wire.begin(); Wire.setClock(400000);` and re-init the MPU6050 (`PWR_MGMT_1`, DLPF, gyro scale).

---

## 5. PlatformIO DFU Upload on Windows (`blackpill_f401cc`)

### `platformio.ini` & Entry Sequence
```ini
[env:blackpill_f401cc]
platform = ststm32
board = blackpill_f401cc
framework = arduino
upload_protocol = dfu
build_flags =
  -DSERIAL_RX_BUFFER_SIZE=256
  -DSERIAL_TX_BUFFER_SIZE=256
  -DI2C_TIMEOUT_TICK=10
```
* **Enter DFU:** Plug USB-C (use a USB-A to USB-C data cable—some Black Pill clones lack `5.1 kΩ` CC resistors needed for C-to-C cables), hold **`BOOT0`**, tap **`NRST`**, wait `0.5 s`, release **`BOOT0`**.
* **Driver setup (Zadig):** Open [Zadig](https://zadig.akeo.ie/) → **Options → List All Devices** → select **`STM32 BOOTLOADER`** (`VID 0483`, `PID DF11`) → install **`WinUSB`** (click *Replace Driver*). Avoid `libusb-win32`, `libusbK`, and ST's legacy `STTub30` driver. ([ImpulseRC Driver Fixer](https://impulserc.com/pages/downloads) also automates this.)

### Common Windows Failures
* **`LIBUSB_ERROR_NOT_SUPPORTED`:** `STM32 BOOTLOADER` is bound to `STTub30` (from old DfuSe/CubeProgrammer) or `libusb-win32` instead of `WinUSB`. Fix with Zadig → `WinUSB` (if stuck, uninstall old device + *"Delete the driver software"* in Device Manager with *Show hidden devices* enabled, then re-run Zadig).
* **`No DFU capable USB device available`:** Board wasn't reset with `BOOT0` held HIGH, charge-only USB cable, missing `WinUSB` driver, **or another peripheral captured the bootloader** (below).

### Can a Connected Pi on `PA10` Block DFU?
* **Yes — documented in ST `AN2606` (STM32 system memory boot mode, STM32F401xB/C):**
  * Upon `BOOT0=1` reset, the F401 ROM bootloader scans **USART1 (`PA9/PA10`)**, **USART2 (`PA2/PA3`)**, **I2C1 (`PB6/PB7`)**, SPI, and **USB OTG FS DFU (`PA11/PA12`)** in a round-robin detection loop. **The first interface that sees valid activation traffic locks the bootloader and disables all other interfaces (including USB DFU).**
  * If the Raspberry Pi sends boot messages, `getty`, telemetry, or line noise on `GPIO14 TX -> PA10` (especially `0x7F` auto-baud sync), **USART1 can hijack the bootloader and block USB DFU**.
  * **Secondary note on `PA3` (`USART2_RX`):** If the FlySky receiver is powered during DFU entry and a channel value happens to contain `0x7F` (`1151 µs = 0x047F` or `1919 µs = 0x077F`), `USART2` can likewise lock out USB DFU!
  * **Practical rule:** Keep the rover 5 V buck powered down (so both Pi UART and FlySky RX are unpowered/quiet) or unplug the Pi/RX headers when flashing via USB DFU.

---

## 6. Raspberry Pi 5 UART Setup (Ubuntu 24.04)

On the Pi 5 (`RP1` southbridge), the primary Linux serial console lives on the dedicated 3-pin debug connector (`/dev/ttyAMA10`), and Bluetooth no longer occupies `ttyAMA0`, so you do **not** need `dtoverlay=disable-bt` or `enable_uart=1`.

1. **Enable `/dev/ttyAMA0` on GPIO14 (TX, Pin 8) / GPIO15 (RX, Pin 10):**
   Edit `/boot/firmware/config.txt` under `[all]`:
   ```ini
   [all]
   dtparam=uart0=on
   ```
   *(Equivalently `dtoverlay=uart0-pi5`. Do **not** use `dtparam=uart0_console`, which attaches the Linux console to GPIO14/15.)*
2. **Ensure no console or systemd service occupies `ttyAMA0`:**
   * Inspect `/boot/firmware/cmdline.txt` and ensure `console=serial0,115200` or `console=ttyAMA0,115200` is **not** present (leave `root=...` and `console=tty1` intact).
   * Disable `serial-getty` and `ModemManager` (if installed):
     ```bash
     sudo systemctl disable --now serial-getty@ttyAMA0.service
     sudo systemctl mask serial-getty@ttyAMA0.service
     sudo systemctl disable --now ModemManager 2>/dev/null || true
     ```
   * Grant permissions and reboot:
     ```bash
     sudo usermod -aG dialout $USER
     sudo reboot
     ```
   * Verify after reboot: `ls -l /dev/ttyAMA0` and `dmesg | grep -i ttyAMA`.

3. **Quick Loopback & Link Diagnostic Procedure:**
   1. **Pi local loopback (STM32 disconnected):** Jumper **Pin 8 (GPIO14 TX)** to **Pin 10 (GPIO15 RX)**. Run:
      ```bash
      stty -F /dev/ttyAMA0 115200 cs8 -cstopb -parenb raw -echo
      cat /dev/ttyAMA0 &
      printf "PI_LOOPBACK_OK\n" > /dev/ttyAMA0
      ```
      Kill background `cat` (`kill %1`) once echoed.
   2. **Wiring & voltage check:** Common `GND` connected; Pi `GPIO14 TX → STM32 PA10 (USART1_RX)`, Pi `GPIO15 RX ← STM32 PA9 (USART1_TX)`. Both are `3.3 V` logic (never drive Pi 5 GPIO above `3.3 V`).
   3. **STM32 link test:** Run a framed `PING`/`ACK` test at `115200` 8N1 for ~10 s (e.g., 100 Hz) and verify zero CRC/framing errors and clean round-trip latency before enabling actuator motion.

---

## 7. Top Robustness Rules for This Firmware

1. **Strict failsafe priority:** `RX frame timeout (75–100 ms) OR CH6 out-of-range` > `CH6 == OFF` > `IWDG / Brownout / Fault` > `CH6 == MANUAL` > `CH6 == AUTONOMY (with active Pi heartbeat & post-transition STOP handshake)`.
2. **Power-up neutral before peripheral init:** Configure `TIM3` safe values (`1500 µs` ESCs, `0 µs` servos) **before** `tim3->resume()`, before MPU6050 calibration, and before reading UARTs. Add `10 kΩ` pull-downs on ESC signal lines if your ESCs misbehave while MCU pins are Hi-Z during reset.
3. **Enable STM32 Brownout Reset (`BOR_LEV = Level 3, 2.7–3.6 V`):** By default `BOR` can be `OFF` (`1.62–2.1 V` POR/PDR)! A motor stall dipping your 5 V buck below ~3.5 V can drop the Black Pill's 3.3 V LDO into `1.8–2.5 V`, freezing the CPU with outputs latched. Set **`OB_BOR_LEVEL3` (`2.7 V`)** in option bytes (via STM32CubeProgrammer or `HAL_FLASHEx_OBProgram`), and add `470–1000 µF` low-ESR bulk capacitance + separate/Schottky-isolated logic buck if motors share the battery.
4. **Hardware `IWatchdog` discipline:** Set `IWatchdog.begin(500000)` (`500 ms`) after setup and call `IWatchdog.reload()` **only** at the end of a healthy, non-blocking `loop()`. Never reload inside ISRs or blocking retry loops.
5. **Zero-blocking `loop()`:** No `delay()` in `loop()`. Use fixed-rate `micros()` scheduling (`100–200 Hz` PID/control), non-blocking byte parsers with inter-byte timeouts (`1.5 ms` i-BUS, `20–50 ms` Pi frame), and bounded `I2C` (`I2C_TIMEOUT_TICK = 10` ms + 9-clock recovery).
6. **EMI & noise hardening on long ESC/servo wires:**
   * Twist `signal + GND` pairs for `PB0/PB1/PB4/PB5` and `PA3`; keep motor high-current return paths **separate** from MCU/IMU/RX logic ground (star ground at battery/PDB).
   * Place **`100–330 Ω` series resistors** at `PB0/PB1/PB4/PB5` near the STM32 to damp ringing and protect GPIO drivers; add `100 nF` ceramic + `100–470 µF` electrolytic decoupling directly at the custom DC-motor+pot servo boards and `100 nF` across brushed motor leads.
   * Keep `I2C1` (`PB6/PB7`) wires short with `2.2–4.7 kΩ` pull-ups to `3.3 V`, routed away from motor cables.
7. **Pi protocol framing & clamping:** Always wrap Pi commands with sync bytes, sequence number, and **CRC-8/CRC-16**; clamp `speed`, `yawRate`, `tilt`, and `lift` inside the STM32 regardless of what the Pi sends; drop to neutral ESCs on `200–300 ms` Pi heartbeat loss.
8. **MPU6050 fault handling:** Validate `WHO_AM_I == 0x68` at boot, reject gyro bias calibration if the chassis moves during startup, and detect frozen/I2C-failed gyro reads—if the IMU fails mid-run, fall back safely (never feed garbage/NaN into the yaw PID).
