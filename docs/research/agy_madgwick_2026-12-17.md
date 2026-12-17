Here is a concise technical breakdown for your STM32F401 + MPU-6050 + 200 Hz skid-steer rover setup.

---

### 1. `arduino-libraries/MadgwickAHRS`: Suitability, Bugs & Alternatives

**Repo:** [`arduino-libraries/MadgwickAHRS`](https://github.com/arduino-libraries/MadgwickAHRS) (`v1.2.0`)  
**Verdict:** Works on STM32F401, but **suboptimal out of the box** for a vibrating rover without modifying the library.

**Known issues / limitations in `arduino-libraries/MadgwickAHRS`:**
* **Hardcoded private `beta`:** `MadgwickAHRS.cpp` defines `#define betaDef 0.1f` and stores `beta` as `private` with **no `setBeta()` API**. You cannot lower `beta` or use a startup high-`beta` convergence ramp without editing the header/source.
* **No per-call `dt`:** `begin(sampleFreq)` precomputes `invSampleFreq = 1.0f / sampleFreq` (default `sampleFreqDef = 512.0f`). Any I2C timing jitter or dropped sample scales yaw integration proportionally (e.g., 190 Hz actual vs `begin(200)` causes a **5% heading scale error**).
* **`invSqrt` & precision:** Madgwick's original C code (`long i = *(long*)&y;`) breaks strict-aliasing (`-Wstrict-aliasing`) and 64-bit `long` builds. `arduino-libraries/MadgwickAHRS` changed it to a `union { float f; uint32_t i; }` (still ~0.175% approximation error with 1 Newton-Raphson step). On an STM32F401 (Cortex-M4F single-precision FPU, hardware `VSQRT.F32`), `1.0f / sqrtf(x)` is exact and comparably fast.
* **`getYaw()` range & startup offset:** `computeAngles()` computes `atan2f(...)` in $[-\pi, \pi]$, and `getYaw()` returns `yaw * 57.29578f + 180.0f` (**`0..360°`**). Because the constructor sets `q = (1, 0, 0, 0)`, **initial `getYaw()` is `180.0°`**, not `0°`. Also, `begin()` does **not** reset `q0..q3`.
* **No acceleration rejection:** `updateIMU` only skips normalization if `ax == ay == az == 0.0f`; high-$g$ sand bumps and motor vibration pass straight into tilt correction.

**Alternatives (ranked for your rover):**
1. **[`xioTechnologies/Fusion`](https://github.com/xioTechnologies/Fusion)** *(Recommended)* — Madgwick's modern C99 replacement library (zero dependencies; include via `lib_deps = https://github.com/xioTechnologies/Fusion.git` or copy `Fusion/*.c,h` into `lib/`):
   * Explicit `deltaTime` argument: `FusionAhrsUpdateNoMagnetometer(&ahrs, gyro, accel, dt)`
   * Built-in **`accelerationRejection`** (default **`10.0f` deg**), **startup gain ramp** (`10.0f` down to `gain` over **`3 s`**), **`FusionOffset`** runtime stationary gyro bias tracker, **`FusionAxesSwap`**, and **`FusionAhrsSetHeading`**.
   * `FusionQuaternionToEuler()` returns **`-180..+180°`** (starts at `0°`).
2. **[Madgwick's original 2010 C code](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/)** — Only useful if you want ~60 lines of C to hack directly (replace `invSqrt` with `1.0f / sqrtf(x)` and pass `dt`).
3. **[`PaulStoffregen/MadgwickAHRS`](https://github.com/PaulStoffregen/MadgwickAHRS)** / **[`Reefwing-Software/Reefwing-AHRS`](https://github.com/Reefwing-Software/Reefwing-AHRS)** — Arduino-style wrappers (`Reefwing-AHRS` also includes Mahony and Complementary filters).

---

### 2. Recommended `beta` (at 200 Hz) & Yaw Leakage Under Acceleration

* **6-DOF physics:** Gravity is vertical, so the accelerometer only observes **roll and pitch**. Yaw is purely **tilt-compensated gyro integration**—6-DOF cannot correct yaw drift.
* **Recommended gain:**
  * In **Madgwick (2010)**, $\beta = \sqrt{3/4}\,\tilde{\omega}_\beta$ is in **$\text{rad/s}$** and is independent of sample rate (the update scales the correction step by $\Delta t$). Madgwick's 2010 paper recommends **$\beta = 0.033$** for 6-DOF IMU (vs `0.1f` in `MadgwickAHRS`). For a vibrating brushed-motor rover on sand, use **$\beta = 0.02\text{–}0.033$** (lower to `0.015–0.02` if motor/sand vibration corrupts roll/pitch).
  * In **`xioTechnologies/Fusion`**, `settings.gain` is a complementary filter gain (not $\beta$), defaulting to **`0.5f`**. For a vibrating rover, use **`gain = 0.2f–0.5f`** with **`accelerationRejection = 10.0f`°** and **`recoveryTriggerPeriod = 5 * 200`** (`1000` samples = 5 s).
* **Does accel correction leak into yaw under linear acceleration?**
  * **When perfectly flat ($q_1 = q_2 = 0$):** In Madgwick's 6-DOF gradient step, $s_3 = 4 q_1^2 q_3 - 2 q_1 a_x + 4 q_2^2 q_3 - 2 q_2 a_y = 0$ identically—so horizontal acceleration does not directly alter $q_3$.
  * **When pitched/rolled or during dynamic maneuvers ($q_1, q_2 \neq 0$):** **Yes.** Forward/lateral linear acceleration ($a_x, a_y$) tilts the estimated gravity vector via $s_1, s_2$, making $q_1, q_2$ non-zero. Once $q_1$ or $q_2 \neq 0$ (from sand slopes or accel-induced tilt error), both $s_3 \neq 0$ and the false tilt projection of $\omega_x, \omega_y$ inject spurious yaw drift during turning + braking/accelerating. Keeping $\beta$ low (`0.02–0.033`) or using Fusion's `accelerationRejection` directly suppresses this.

---

### 3. Gyro Bias Handling & Zero-Velocity Detection

The MPU-6050 datasheet ([Section 6.1](https://www.sparkfun.com/datasheets/Sensors/MPU6050/PS-MPU-6050A-00v3.4.pdf)) lists Initial Zero-Rate Output (ZRO) tolerance as **$\pm 20^\circ/\text{s}$** and ZRO variation over temperature ($-40\text{ to }+85^\circ\text{C}$) as **$\pm 20^\circ/\text{s}$**; even $0.5^\circ/\text{s}$ residual bias drifts **$30^\circ/\text{min}$**.

* **Startup calibration:** Keep the rover completely stationary for **1–2 s** (`200–400` samples at 200 Hz). Compute the mean of each gyro axis `(bx, by, bz)`. Reject and retry if peak-to-peak gyro spread exceeds $\sim 1.5\text{–}2.0^\circ/\text{s}$ or $|\|\mathbf{a}\| - 1.0\,g| > 0.1\,g$. Subtract `(bx, by, bz)` before every filter call.
* **Runtime stationary bias tracking:**
  * `FusionOffset` (`FusionOffset.c`) waits **`TIMEOUT = 5` s** while all gyro axes stay below **`THRESHOLD = 3.0f` °/s**, then tracks residual/thermal drift with a **`0.02f` Hz** low-pass filter ($\tau \approx 8\text{ s}$).
  * **Rover-specific gating:** Because a skid-steer rover can turn slowly ($<3^\circ/\text{s}$) or vibrate with brushed motors running, **only enable stationary bias updates when motor commands are zero** (`pwm_L == 0 && pwm_R == 0` and encoder speed = 0 if fitted) **and** IMU stationary criteria hold:
    1. $\max(|g_x|, |g_y|, |g_z|) < 1.5\text{–}3.0^\circ/\text{s}$ (bias-subtracted)
    2. $|\|\mathbf{a}\| - 1.0\,g| < 0.05\text{–}0.10\,g$
    3. Sustained for $\ge 1\text{–}2\text{ s}$ (EMA update $\alpha \approx 0.002\text{–}0.005$ at 200 Hz, or let `FusionOffset` run only while stationary flag is true). Freeze yaw output during confirmed stops if zero-drift hold while parked is desired.

---

### 4. Cascaded PID Signals, Wrap-Around & Unwrapping

Use a **cascaded loop**: `Outer Heading (P or PD) -> target_yaw_rate -> Inner Rate (PI/PID) -> motor differential`.

* **Inner rate loop (`gyro_z` vs Earth-frame yaw rate):**
  * **Do not differentiate `getYaw()`**—differentiating introduces noise, quantization spikes, and wrap glitches.
  * On slopes $< 15^\circ$, bias-corrected body `gyro_z` (sign-matched to Earth +Z up) is within $<3.5\%$ of true Earth yaw rate ($\cos 15^\circ = 0.966$) and has zero accel-noise leakage and minimal delay (**4.8 ms** from MPU-6050 DLPF).
  * On steeper sand dunes ($>15^\circ$), use **tilt-compensated Earth-frame yaw rate** directly from the filter's roll ($\phi$), pitch ($\theta$), and bias-corrected body gyro (or rotate $\boldsymbol{\omega}_{\text{body}}$ by $\mathbf{q}$ into Earth frame and take the Z component—no trig singularities):
    $$\dot{\psi}_{\text{earth}} = \frac{\sin\phi}{\cos\theta}\,\omega_y + \frac{\cos\phi}{\cos\theta}\,\omega_z$$
* **Wrap-around (`0..360` or `-180..180`):**
  * **Shortest-angle heading error** (works identically for `0..360` or `-180..180`):
    ```c
    float err = fmodf(target_deg - yaw_deg + 540.0f, 360.0f) - 180.0f; // [-180, +180)
    ```
  * **Continuous unwrapping** (if you need multi-turn targets or smooth history):
    ```c
    float delta = fmodf(yaw_deg - prev_yaw_deg + 540.0f, 360.0f) - 180.0f;
    unwrapped_yaw_deg += delta;
    prev_yaw_deg = yaw_deg;
    ```

---

### 5. Initialisation & Key Pitfalls

* **Start from accel tilt:**
  * `MadgwickAHRS` starts at identity `q = (1,0,0,0)`. If the rover boots on a $20^\circ$ sand slope at $\beta = 0.033$, tilt takes several seconds to converge and leaks into initial yaw.
  * **Fix:** `Fusion` automatically ramps gain from `10.0f` to steady-state over `3 s` and exposes `FusionAhrsSetHeading(&ahrs, 0.0f)`. If using `MadgwickAHRS`, either initialize `q` from startup averaged accel (`roll0 = atan2f(ay, az)`, `pitch0 = atan2f(-ax, sqrtf(ay*ay + az*az))`, `yaw0 = 0`) or run ~300 zero-gyro iterations on the startup accel vector at `beta = 1.0f` before dropping to `0.033`.
* **Pitfalls:**
  1. **Sample timing:** Set MPU-6050 `SMPLRT_DIV = 4` (`1000 Hz / (1 + 4) = 200 Hz`) and drive reads from the MPU-6050 `INT` pin (or an exact 5 ms STM32 hardware timer) + measure actual `dt` with `micros()` / `DWT->CYCCNT` for `Fusion`.
  2. **Units & scale factors:**
     * `MadgwickAHRS::updateIMU` and `FusionAhrsUpdateNoMagnetometer` both take **deg/s** and **$g$** (note: Madgwick's *original* C code takes **rad/s**—check your source!).
     * MPU-6050 at `±500 dps` (`FS_SEL = 1`, Reg `0x1B`): divide raw `int16_t` by **`65.5` LSB/(°/s)**.
     * MPU-6050 at `±2 g` (`AFS_SEL = 0`, Reg `0x1C`): divide raw `int16_t` by **`16384.0` LSB/g**. Watch for clipping on rough sand impacts—if raw accel hits $\pm 32767$, switch to `±4 g` (`AFS_SEL = 1`, **`8192.0` LSB/g**).
  3. **Axis alignment (flat vs upside-down):** Always keep a **right-handed** frame (e.g., NWU: `+X` forward, `+Y` left, `+Z` up; CCW from above = `+gz`, static flat accel = `(0, 0, +1 g)`). If mounted upside-down (flipped $180^\circ$ around X), negate **both** `y` and `z` on **both** gyro and accel (`x' = x, y' = -y, z' = -z`)—never negate only `gz`, which creates a left-handed frame. In `Fusion`, use `FusionAxesSwap()`.
  4. **MPU-6050 DLPF (`DLPF_CFG = 3`):** Sets accel BW = **44 Hz** (delay **4.9 ms**), gyro BW = **42 Hz** (delay **4.8 ms**), internal $F_s = 1\text{ kHz}$—well suited to prevent aliasing into a 200 Hz loop while keeping phase lag small.

---

### Recommended Concrete Setup

1. **IMU Config (MPU-6050):** `DLPF_CFG = 3` (44/42 Hz, 1 kHz internal), `SMPLRT_DIV = 4` (200 Hz exact), `FS_SEL = 1` ($\pm 500\text{ dps}$, `65.5 LSB/(°/s)`), `AFS_SEL = 0` ($\pm 2 g$, `16384 LSB/g` — bump to $\pm 4 g$ if clipping on sand jumps), `I2C` 400 kHz with DMA/timeout recovery, soft foam/silicone mount if frame resonance saturates accel.
2. **Filter Library:** Use **[`xioTechnologies/Fusion`](https://github.com/xioTechnologies/Fusion)** (`FusionAhrsUpdateNoMagnetometer` + `FusionOffsetUpdate`):
   * `convention = FusionConventionNwu` (+X fwd, +Y left, +Z up; map mounting via `FusionAxesSwap`)
   * `gain = 0.3f` (tune `0.2–0.5f`), `gyroscopeRange = 500.0f`, `accelerationRejection = 10.0f`, `recoveryTriggerPeriod = 5 * 200`
   * Pass measured `dt` (`~0.005 s`) from `micros()` / DWT.
   * *(If locked into `arduino-libraries/MadgwickAHRS`, edit it to expose `setBeta(0.025f)`–`0.033f`, use `1.0f / sqrtf(x)`, pass `dt`, and initialize `q` from startup accel.)*
3. **Bias & ZUPT:** Boot-average 300 stationary samples (1.5 s) for initial `(bx, by, bz)`; run `FusionOffsetUpdate` **only** when `motor_L == 0 && motor_R == 0` and $|\omega| < 2.0^\circ/\text{s}$.
4. **Control Loop (200 Hz):**
   * **Outer heading PID/P:** `err = fmodf(target_deg - euler.angle.yaw + 540.0f, 360.0f) - 180.0f` $\rightarrow$ `rate_sp`.
   * **Inner rate PI(D):** feedback = `gyro_z` (if slopes $<15^\circ$) or quaternion-rotated Earth Z angular rate $\omega_{\text{earth},z}$ (if steeper dunes).
