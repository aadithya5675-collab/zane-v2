### System Baseline & Physical Constraints

* **Geometry & Kinematics:** $L = 0.86\text{ m}$, $b = 0.37\text{ m}$ ($L/b = 2.32$). A skid-steer chassis this long and narrow experiences large lateral tire scrub on loose M-sand: per Mandow et al. (*"Experimental Kinematics for Wheeled Skid-Steer Mobile Robots"*, IROS 2007), effective track width expands to $b_{\text{eff}} = \chi b$ ($\chi \approx 1.3\text{–}2.0 \Rightarrow b_{\text{eff}} \approx 0.48\text{–}0.74\text{ m}$), and static breakaway torque in a zero-speed pivot exceeds cruise rolling torque (matching your $\Delta u_{\text{pivot}} = 236\,\mu\text{s}$ vs. $\Delta u_{\text{cruise}} = 178\,\mu\text{s}$).
* **Swept Turning Radius:** $\sqrt{(L/2)^2 + (b/2)^2} = \sqrt{0.43^2 + 0.185^2} \approx 0.468\text{ m}$ from chassis center.
* **Actuator Space:** $125\text{ mm}$ wheels at $500\text{ RPM}$ give theoretical no-load $v_{\max,0} = \frac{500}{60}\pi(0.125) \approx 3.27\text{ m/s}$. ESC deadband is $\pm 40\,\mu\text{s}$ around $1500\,\mu\text{s}$ ($[1460, 1540]\,\mu\text{s}$), leaving $M_{\max} = 460\,\mu\text{s}$ of active effort per direction ($1000\text{–}2000\,\mu\text{s}$). Cruise offset $178\,\mu\text{s}$ corresponds to $138\,\mu\text{s}$ effective effort; pivot offset $236\,\mu\text{s}$ corresponds to $196\,\mu\text{s}$ effective effort.

---

## 1. STM32 Side: Open-Loop Skid-Steer Yaw & Heading Control

### 1.1 Control Architecture: Cascaded PID vs. Single Heading PID
**Recommendation: Cascaded controller (Outer Heading P $\to$ Inner Yaw-Rate PID + Feed-Forward).**

* **Why not a single heading PID:** Yaw rate $\omega_z$ is measured directly by the MEMS gyro with $< 5\text{ ms}$ lag, whereas heading $\psi = \int \omega_z\,dt$ adds $90^\circ$ phase lag. A single heading PID forces derivative action $D$ on integrated gyro data (which is noisy when differentiated or fights setpoint steps) and cannot cleanly cap angular velocity during large heading errors.
* **Why cascaded wins here:** It matches both [ArduPilot `AR_AttitudeControl`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/APM_Control/AR_AttitudeControl.cpp) (`ATC_STR_ANG_P` $\to$ `ATC_STR_RAT_P/I/D/FF`) and [PX4 `rover_differential`](https://docs.px4.io/main/en/frames_rover/differential.md) (`RD_YAW_P` $\to$ `RD_YAW_RATE_P/I`), and lets the Pi switch seamlessly between **heading-hold mode** and **yaw-rate/pivot mode** without mode bumps:
  * **Heading-Hold Mode:**
    $$e_\psi = \text{wrap}_{[-\pi,\pi]}(\psi_{\text{ref}} - \psi), \qquad \omega_{\text{ref}} = \text{clamp}\!\left(K_{p,\psi}\, e_\psi,\; -\omega_{\max},\; +\omega_{\max}\right)$$
  * **Yaw-Rate / Pivot Mode:** Bypass outer loop; $\omega_{\text{ref}} = \text{clamp}(\omega_{\text{cmd}}, -\omega_{\max}, +\omega_{\max})$, and continuously track $\psi_{\text{ref}} \leftarrow \psi$ so switching back to heading-hold is bumpless.
  * **Inner Yaw-Rate Loop** (ROS REP-103 convention: $+x$ forward, $+z$ up, $+\omega_z$ CCW/left turn):
    $$e_\omega = \omega_{\text{ref}} - \omega_z$$
    $$m_{\text{steer}} = K_{\text{ff},\omega}\,\omega_{\text{ref}} + K_{p,\omega}\,e_\omega + I_\omega - K_{d,\omega}\,\dot{\omega}_{z,\text{lpf}}$$
    Notice derivative is taken **on measurement** ($-\dot{\omega}_{z,\text{lpf}}$, filtered at $15\text{–}20\text{ Hz}$), avoiding derivative kick on step commands (as in [br3ttb/Arduino-PID-Library](https://github.com/br3ttb/Arduino-PID-Library) and [Improving the Beginner's PID](http://brettbeauregard.com/blog/2011/04/improving-the-beginners-pid-introduction/)). In practice on M-sand with a $50\text{ Hz}$ ESC, start with $K_{d,\omega} = 0$ and only add slight damping if needed.

### 1.2 Loop Rate & MPU6050 Configuration
* **Loop Rate:** Run I2C gyro read + integration + inner PID at **$200\text{ Hz}$ ($\Delta t = 5\text{ ms}$)** on STM32F401CCU6 ($84\text{ MHz}$ FPU), updating the `HardwareTimer` shadow compare register (`CCR`) at $200\text{ Hz}$ while the timer outputs **$50\text{ Hz}$** PWM. Hardware timer preload latches the latest `CCR` cleanly on every $20\text{ ms}$ boundary. Keep closed-loop yaw bandwidth at $1\text{–}3\text{ Hz}$ (well below the $50\text{ Hz}$ actuator Nyquist of $25\text{ Hz}$).
* **Raw Gyro vs. `i2cdevlib` DMP:** Use **raw register reads (`GYRO_ZOUT_H/L`, or 14-byte burst `0x3B..0x48`)** over $400\text{ kHz}$ I2C rather than [jrowberg/i2cdevlib](https://github.com/jrowberg/i2cdevlib) MotionApps DMP:
  * DMP uses a $1024\text{-byte}$ FIFO that overflows and desyncs if the MCU stalls briefly, offers no true yaw stability without a magnetometer (6-axis yaw still drifts), and embeds opaque zero-motion heuristics that fight slow turns.
  * Raw reads take $< 250\,\mu\text{s}$ at $400\text{ kHz}$ I2C and are 100% deterministic.
* **MPU6050 Register Settings (InvenSense RM-MPU-6000A):**
  * `PWR_MGMT_1` (`0x6B`): `0x03` (`CLKSEL = 3`, PLL with Z-axis gyro reference—much lower thermal drift than internal $8\text{ MHz}$ RC).
  * `CONFIG` (`0x1A`): `DLPF_CFG = 3` (**$42\text{ Hz}$ gyro BW, $4.8\text{ ms}$ delay**, $44\text{ Hz}$ accel BW, $1\text{ kHz}$ internal rate). If motor/gear vibration is severe, step down to `DLPF_CFG = 4` (**$20\text{ Hz}$ gyro BW, $8.3\text{ ms}$ delay**).
  * `SMPLRT_DIV` (`0x19`): `4` $\implies f_{\text{sample}} = \frac{1000}{1 + 4} = 200\text{ Hz}$ (or `9` for $100\text{ Hz}$).
  * `GYRO_CONFIG` (`0x1B`): `FS_SEL = 1` ($\pm 500\,^\circ/\text{s}$, **$65.5\text{ LSB}/(^\circ/\text{s})$**). Gives $4\times$ headroom over $\sim 120\,^\circ/\text{s}$ max rover spin while maintaining $0.015\,^\circ/\text{s}$ resolution.

### 1.3 Gyro Bias Calibration & Standstill Re-Zeroing
1. **Boot Bias Calibration (Standstill):** Discard first $100$ samples ($0.5\text{ s}$), collect $N = 600$ samples ($3.0\text{ s}$ at $200\text{ Hz}$). Compute mean $b_{z,0}$ and std $\sigma_z$. Only accept if $\sigma_z < 0.5\,^\circ/\text{s}$; otherwise retry (rover was bumped). Hold ESC at $1500\,\mu\text{s}$ throughout (doubles as ESC arming wait).
2. **Commanded-Stop Re-Zeroing (ZUPT):** Whenever $m_{\text{fwd,cmd}} = 0$ AND $\omega_{\text{cmd}} = 0$ for $> 0.5\text{ s}$ (coast-down complete) AND $|\omega_{z,\text{raw}} - b_z| < 1.5\,^\circ/\text{s}$:
   * Freeze yaw integration ($\psi$ does not drift while parked).
   * Slowly track thermal bias drift via EWMA:
     $$b_z \leftarrow (1 - \alpha)\,b_z + \alpha\,\omega_{z,\text{raw}}, \qquad \alpha = 0.005 \text{ at } 200\text{ Hz } (\tau \approx 1.0\text{ s})$$
3. **Noise Gate During Motion:** Apply a tiny zero-rate deadzone ($|\omega_z| < 0.15\,^\circ/\text{s} \to 0$) only for integration when stopped, not inside the active PID feedback path (deadzones inside feedback cause limit cycles).

### 1.4 Deadband/Stiction Handling & Anti-Windup
**Key Rule:** Apply the $\pm 40\,\mu\text{s}$ ESC deadband compensation **once per physical wheel channel at the final pulse output**, *not* separately to steering and throttle! If the rover is cruising at $1322\,\mu\text{s}$ ($178\,\mu\text{s}$ offset), both ESCs are already outside deadband; adding another $40\,\mu\text{s}$ to $m_{\text{steer}}$ would cause violent oscillation.

Work internally in **effective post-deadband effort** $m \in [-M_{\max}, +M_{\max}]$ ($\mu\text{s}$ beyond deadband, where $+m$ = forward, $-m$ = reverse, $M_{\max} = 460\,\mu\text{s}$ hardware limit or $360\,\mu\text{s}$ thermal cap):
$$\text{pulse}(m) = \begin{cases} 1500, & |m| < m_{\text{zero}} \;(e.g.\; 4\,\mu\text{s}) \\ 1500 - (40 + m), & m \ge m_{\text{zero}} \quad (\text{forward} < 1500) \\ 1500 + (40 + |m|), & m \le -m_{\text{zero}} \quad (\text{reverse} > 1500) \end{cases}$$

**Anti-Windup (ArduPilot / `br3ttb` pattern):**
1. Clamp integral state: $|I_\omega| \le I_{\max}$ (start with $I_{\max} = 120\,\mu\text{s}$).
2. **Conditional integration (clamping):** Do not integrate $e_\omega$ if the mixed steering/wheel output is saturated in the same direction as $e_\omega$ (specifically if $|m_{\text{steer}}| \ge M_{\max}$ or either wheel hits $\pm M_{\max}$ while $e_\omega$ pushes further into saturation).
3. Zero $I_\omega$ on disarm, `IDLE`/stop timeout, or mode switch.

### 1.5 Output Saturation Sharing (Forward vs. Differential Steering)
Following [ArduPilot `AP_MotorsUGV.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AR_Motors/AP_MotorsUGV.cpp) (`output_skid_steering` with `STR_THR_MIX` $\in [0.5, 1.0]$, steering priority):
1. Clamp steering first: $m_{\text{steer}} \leftarrow \text{clamp}(m_{\text{steer}}, -M_{\max}, +M_{\max})$.
2. Scale/clamp forward effort to the remaining headroom so neither wheel clips and differential torque is preserved:
   $$m_{\text{fwd,avail}} = M_{\max} - |m_{\text{steer}}|, \qquad m_{\text{fwd}}' = \text{clamp}(m_{\text{fwd}}, -m_{\text{fwd,avail}}, +m_{\text{fwd,avail}})$$
3. Mix (left turn $+\omega_z \implies$ right faster, left slower):
   $$m_L = m_{\text{fwd}}' - m_{\text{steer}}, \qquad m_R = m_{\text{fwd}}' + m_{\text{steer}}$$
4. **Crossing-Zero Protection (Optional):** In cruise, if $|m_{\text{steer}}| > |m_{\text{fwd}}'|$, the inner wheel reverses across $1500\,\mu\text{s}$. Ensure your brushed ESC is configured in **F/R (Crawler) instant-reverse mode**; if it is in F/B/R double-tap brake mode, crossing $1500\,\mu\text{s}$ stalls the inner wheel into brake instead of reverse!

### 1.6 Pivot Control with Stiction Kick
Because M-sand static breakaway friction exceeds sliding friction ($236\,\mu\text{s}$ vs. $178\,\mu\text{s}$), a standard linear ramp lags until integral winds up, then violently overshoots.
* **Logic** (active when $|m_{\text{fwd,cmd}}| < 10\,\mu\text{s}$ and $|\omega_{\text{ref}}| > 0.08\text{ rad/s}$):
  1. **Base Coulomb + Viscous Feed-Forward:**
     $$m_{\text{ff,piv}} = \text{sgn}(\omega_{\text{ref}})\cdot m_{\text{piv,min}} + K_{\text{ff,piv}}\,\omega_{\text{ref}}$$
     where $m_{\text{piv,min}} \approx 165\,\mu\text{s}$ effective ($205\,\mu\text{s}$ pulse offset) and $K_{\text{ff,piv}} \approx 30\,\mu\text{s}/(\text{rad/s})$ (so at $\sim 1.0\text{ rad/s}$, $m_{\text{ff,piv}} \approx 195\,\mu\text{s}$ effective $\leftrightarrow 235\,\mu\text{s}$ total offset).
  2. **Stiction Kick Pulse:** If $|\omega_{\text{ref}}| > 0.15\text{ rad/s}$ and measured $|\omega_z| < 0.08\text{ rad/s}$ ($\sim 4.6\,^\circ/\text{s}$) for $> 80\text{ ms}$, enter `KICK` for up to $T_{\text{kick}} = 200\text{ ms}$: add $+\text{sgn}(\omega_{\text{ref}})\cdot 60\,\mu\text{s}$ (total effective $\sim 255\,\mu\text{s}$, pulse offset $\sim 295\,\mu\text{s}$).
  3. **Early Exit:** Immediately drop the kick as soon as $|\omega_z| \ge 0.18\text{ rad/s}$ ($\sim 10\,^\circ/\text{s}$), letting $m_{\text{ff,piv}} + \text{PID}$ track cleanly. Enforce a $400\text{ ms}$ cooldown between kicks.

### 1.7 Starting Gains & Safe Tuning Procedure
**Starting Gains (Effective Effort $\mu\text{s}$ vs. $\text{rad}$ and $\text{rad/s}$):**
* $\omega_{\max} = 1.2\text{ rad/s}$ ($\sim 69\,^\circ/\text{s}$), $M_{\max} = 360\,\mu\text{s}$ (pulse $[1100, 1900]\,\mu\text{s}$ initially; raise to $420\,\mu\text{s}$ later).
* **Inner Yaw Rate:** $K_{\text{ff},\omega,\text{cruise}} = 75\,\mu\text{s}/(\text{rad/s})$, $K_{\text{ff,piv}} = 30\,\mu\text{s}/(\text{rad/s})$ (+ $m_{\text{piv,min}} = 165\,\mu\text{s}$), $K_{p,\omega} = 45\,\mu\text{s}/(\text{rad/s})$, $K_{i,\omega} = 25\,\mu\text{s}/(\text{rad/s}\cdot\text{s})$, $K_{d,\omega} = 0$, $I_{\max} = 120\,\mu\text{s}$.
* **Outer Heading:** $K_{p,\psi} = 2.0\text{ (rad/s)/rad}$ (matches ArduPilot `ATC_STR_ANG_P = 2.5` scaled slightly conservatively for $50\text{ Hz}$ ESC).

**4-Step Tuning Procedure:**
1. **Wheels-Up Bench Test:** Lift rover on blocks. Verify $+m_{\text{fwd}}$ drives all wheels forward ($<1500\,\mu\text{s}$), $+\omega_{\text{cmd}}$ spins right wheels forward / left wheels reverse, and rotating the chassis by hand in $+z$ (CCW) generates a restoring CW ($-m_{\text{steer}}$) pulse. Check zero-motion gyro noise ($\sigma < 0.3\,^\circ/\text{s}$) with motors spinning at cruise $1322\,\mu\text{s}$.
2. **Smooth Floor (Low Scrub):** Set $K_{i,\omega}=0, K_{p,\psi}=0$. Command step $\omega_{\text{cmd}} = 0.5\text{ rad/s}$ while rolling forward at $m_{\text{fwd}} = 120\,\mu\text{s}$. Tune $K_{\text{ff},\omega}$ so $\omega_z \approx \omega_{\text{cmd}}$ in steady state, then raise $K_{p,\omega}$ until fast tracking without $>15\%$ overshoot. Add $K_{i,\omega} \approx 0.4\text{–}0.6\,K_{p,\omega}$ to reject left/right motor mismatch.
3. **M-Sand Straight & Heading Hold:** Enable outer $K_{p,\psi} = 1.5\text{–}2.5$. Drive straight $5\text{ m}$ on M-sand; confirm no sinusoidal snake oscillation (if snaking, reduce $K_{p,\psi}$ or $K_{p,\omega}$).
4. **M-Sand Pivot & Stiction Kick:** Command $\omega_{\text{cmd}} = \pm 0.8\text{ rad/s}$ at $m_{\text{fwd}} = 0$. Adjust $m_{\text{piv,min}}$ ($150\text{–}200\,\mu\text{s}$) and kick pulse ($40\text{–}80\,\mu\text{s}$) until breakaway is crisp without spinning past $20^\circ$ overshoot.

**References:**
* [ArduPilot `AR_AttitudeControl.h` / `.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/APM_Control/AR_AttitudeControl.cpp) & [`AP_MotorsUGV.cpp`](https://github.com/ArduPilot/ardupilot/blob/master/libraries/AR_Motors/AP_MotorsUGV.cpp)
* [PX4 `rover_differential` Docs](https://docs.px4.io/main/en/frames_rover/differential.md) (`PX4/PX4-Autopilot` `src/modules/rover_differential`)
* [br3ttb `Arduino-PID-Library`](https://github.com/br3ttb/Arduino-PID-Library)
* [jrowberg `i2cdevlib` MPU6050](https://github.com/jrowberg/i2cdevlib)
* STM32F4 micro-ROS reference (for comparison if ever migrating off raw serial): [lFatality/stm32_micro_ros_setup](https://github.com/lFatality/stm32_micro_ros_setup), [soarbear/stm32f4-microROS](https://github.com/soarbear/stm32f4-microROS)

---

## 2. Pi $\leftrightarrow$ STM32 UART Protocol (115200 baud)

### 2.1 Tradeoff: ASCII + Checksum vs. Binary COBS + CRC16
At `115200` 8N1, raw wire capacity is **$11,520\text{ bytes/s}$**:
* **ASCII (`$CMD,...*XX\r\n` / `$TLM,...*XX\r\n`):** A 12-field telemetry line is $\sim 90\text{–}110\text{ bytes}$. At $100\text{ Hz}$ that alone consumes **$9,000\text{–}11,000\text{ B/s}$**, saturating the link when combined with $50\text{ Hz}$ commands and risking `snprintf`/`strtod` jitter and buffer overruns.
* **Binary COBS + CRC16 (Cheshire & Baker, *"Consistent Overhead Byte Stuffing"*, IEEE/ACM ToN 1999):** Eliminates `0x00` from the payload with worst-case overhead of $1\text{ byte per } 254\text{ bytes}$ ($1\text{ byte}$ for frames $< 254\text{ B}$), enabling deterministic `0x00`-delimited framing and zero-allocation parsing (see [min-protocol/min](https://github.com/min-protocol/min) or `PacketSerial`).
  * $50\text{ Hz}$ CMD ($18\text{ B}$ on wire) $= 900\text{ B/s}$ ($7.8\%$).
  * $100\text{ Hz}$ TLM ($36\text{ B}$ on wire) $= 3,600\text{ B/s}$ ($31.3\%$).
  * **Total = $4,500\text{ B/s}$ ($39.1\%$ of $115200$ baud)**—ample headroom.

### 2.2 Recommended Frame Layout (Little-Endian, Packed, CRC-16/CCITT-FALSE)
All packets before COBS encoding have `[Header + Payload + CRC16]`, then COBS-encode and append `0x00`. CRC-16/CCITT-FALSE: poly `0x1021`, init `0xFFFF`, no reflection, xorout `0x0000`, computed over `[ver..end of payload]`.

**1. Pi $\to$ STM32 Command Frame (`msg_type = 0x01`, $14\text{ B}$ raw $\to$ $18\text{ B}$ on wire @ $20\text{–}50\text{ Hz}$):**

| Offset | Size | Field | Type | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0` | 1 | `ver_type` | `uint8` | Upper nibble version (`0x1_`), lower nibble `0x1` (CMD) |
| `1` | 1 | `mode` | `uint8` | `0=STOP_IDLE`, `1=RATE` ($\omega_{\text{cmd}}$), `2=HEADING` ($\psi_{\text{ref}}$), `3=PIVOT` ($v=0$), `4=RAW_PULSE` (bench test) |
| `2` | 2 | `seq` | `uint16` | Monotonic Pi sequence counter |
| `4` | 1 | `flags` | `uint8` | Bit0: `arm`, Bit1: `rezero_yaw`, Bit2: `recal_bias`, Bit3: `stiction_kick_en` |
| `5` | 1 | `reserved` | `uint8` | `0` (for alignment) |
| `6` | 2 | `fwd_effort` | `int16` | Effective forward effort $\mu\text{s}$ ($[-460, +460]$, $>0$ forward) |
| `8` | 4 | `yaw_target` | `float32` | Target yaw rate ($\text{rad/s}$ in `RATE`/`PIVOT`) or heading ($\text{rad}$ in `HEADING`) |
| `12` | 2 | `crc16` | `uint16` | CRC-16/CCITT-FALSE over bytes `0..11` |

**2. STM32 $\to$ Pi Telemetry Frame (`msg_type = 0x02`, $32\text{ B}$ raw $\to$ $36\text{ B}$ on wire @ $50\text{–}100\text{ Hz}$):**

| Offset | Size | Field | Type | Description |
| :--- | :--- | :--- | :--- | :--- |
| `0` | 1 | `ver_type` | `uint8` | `0x12` |
| `1` | 1 | `flags` | `uint8` | Bit0: `armed`, Bit1: `cmd_timeout`, Bit2: `i2c_recovered`, Bit3: `gyro_cal_ok`, Bit4: `saturated`, Bit5: `kick_active`, Bit6: `iwdg_reset_seen` |
| `2` | 2 | `seq` | `uint16` | Monotonic STM32 sequence counter (resets to `0` on MCU reboot) |
| `4` | 2 | `last_cmd_seq` | `uint16` | Last valid Pi `seq` received |
| `6` | 2 | `cmd_age_ms` | `uint16` | `millis() - last_valid_cmd_ms` (capped at `65535`) |
| `8` | 4 | `t_stm32_ms` | `uint32` | STM32 `micros()` or `millis()` timestamp (recommend `uint32` micros for sub-ms `rf2o` sync, wraps ~71 min) |
| `12` | 4 | `yaw_rad` | `float32` | Integrated unwrapped yaw ($\text{rad}$) |
| `16` | 4 | `gyro_z_rads` | `float32` | Bias-corrected yaw rate ($\text{rad/s}$) |
| `20` | 2 | `accel_x_mg` | `int16` | Forward accel (mg) for pitch/bump/vibration RMS check |
| `22` | 2 | `accel_z_mg` | `int16` | Vertical accel (mg) |
| `24` | 2 | `gyro_z_raw` | `int16` | Raw Z ADC counts (diagnostics/vibration spectrum) |
| `26` | 2 | `pulse_left_us` | `uint16` | Applied left ESC pulse ($\mu\text{s}$, $[1000, 2000]$) |
| `28` | 2 | `pulse_right_us` | `uint16` | Applied right ESC pulse ($\mu\text{s}$, $[1000, 2000]$) |
| `30` | 2 | `crc16` | `uint16` | CRC-16/CCITT-FALSE over bytes `0..29` |

### 2.3 Failsafe Timeouts, Sequence Numbers & Time Sync
* **Failsafe Timeouts:**
  * **STM32:** If `cmd_age_ms > 250 ms` (5 missed frames at $20\text{ Hz}$ or 12 at $50\text{ Hz}$), immediately force `STOP_IDLE`, set `pulse_L = pulse_R = 1500 us`, zero $I_\omega$, and raise `cmd_timeout` flag.
  * **Pi:** If no valid TLM for $> 200\text{ ms}$, halt planner (`fwd_effort = 0`), log link loss, and re-arm only after TLM resumes cleanly.
* **Sequence Numbers:** Pi monitors `tlm.seq` gaps for packet loss and detects STM32 brownout/IWDG resets whenever `tlm.seq < prev_seq` (without wrap) or `iwdg_reset_seen` bit is set, triggering re-sync/stop.
* **Time Sync:** At $115200\text{ baud}$, a $36\text{ B}$ TLM packet takes $3.1\text{ ms}$ on the wire. On Pi receipt in ROS 2, compute raw offset sample $\Delta_k = (t_{\text{Pi,rx}} - 0.0031\text{ s}) - t_{\text{STM32,s}}$, and maintain a sliding-window minimum (or slow $\alpha = 0.01$ EWMA of the lowest-jitter samples) to suppress Linux scheduling spikes. This aligns IMU yaw with `rf2o_laser_odometry` timestamps to within $\sim 2\text{–}3\text{ ms}$.

---

## 3. Pi-Side Variable-Speed Reactive Planner (ROS 2 Jazzy)

The reactive avoider follows Sezer & Gökasan's *"Follow the Gap Method"* (2012; F1TENTH variant): apply a safety bubble of radius $R_{\text{bubble}} = \frac{b}{2} + \text{margin} = 0.185 + 0.12 = 0.305\text{ m}$ around the closest scan point (or $0.47\text{ m}$ when pivoting in tight clutter), select the widest/deepest valid gap, and compute target steering angle $\theta_{\text{gap}}$ $\to$ desired yaw rate $\omega_{\text{cmd}} = \text{clamp}(K_{\text{steer}}\,\theta_{\text{gap}}, -\omega_{\max}, +\omega_{\max})$.

### 3.1 (a) Free-Space Speed Ramp from Persisted Last-Run Speed
* Persist `u_cruise_last` (effective forward effort $\mu\text{s}$) atomically (`write tmp -> fsync -> os.replace`) to `~/.ros/rover_speed_state.yaml` every $3\text{ s}$ only during **healthy, unboosted free-space cruising** (never persist transient stuck-boost values!). Clamp loaded value to $[u_{\text{min\_run}}, u_{\text{cap}}] = [110, 260]\,\mu\text{s}$.
* **Free-space condition:** Effective corridor clearance $d_{\text{front}} > d_{\text{free}}$ ($2.2\text{ m}$), valid scan health, and $|\theta_{\text{gap}}| < 15^\circ$.
* **Ramp law** (at $20\text{–}50\text{ Hz}$ planner tick $\Delta t$):
  * On transition from stop to motion, soft-start over $0.35\text{ s}$ up to $u_{\text{cruise,last}}$ (prevents wheelspin trenching in sand).
  * Once at $u_{\text{cruise,last}}$, ramp upward at $r_{\text{up}} = 15\,\mu\text{s/s}$ while free space holds, up to $u_{\text{cap}}$ (e.g. $240\text{–}280\,\mu\text{s}$ effective, i.e. pulse offset $280\text{–}320\,\mu\text{s}$):
    $$u_{\text{target}}(t) = \min\!\left(u_{\text{cap}},\; u_{\text{target}}(t - \Delta t) + r_{\text{up}}\,\Delta t\right)$$

### 3.2 (b) Distance-Based Slowdown with Latency + Coast Stopping Distance
* **Total Pipeline Latency ($t_{\text{lat}}$):** RPLIDAR A2M8 scan period at $10\text{ Hz}$ ($100\text{ ms}$ worst-case scan age) + ROS/RF2O/planner ($20\text{ ms}$) + UART ($5\text{ ms}$) + 50 Hz ESC frame ($20\text{ ms}$) $\implies t_{\text{lat}} \approx 0.15\text{–}0.20\text{ s}$ (use **$t_{\text{lat}} = 0.20\text{ s}$**).
* **Stopping Distance Physics:** With conservative braking/coast deceleration on M-sand $a_{\text{dec}} = 1.0\text{ m/s}^2$ and safety standoff $d_{\text{stop,min}} = 0.45\text{ m}$ (from LiDAR to front bumper + margin):
  $$d_{\text{stop}}(v) = v\,t_{\text{lat}} + \frac{v^2}{2 a_{\text{dec}}} + d_{\text{stop,min}}$$
  Inverting $d_{\text{stop}}(v) \le d_{\text{corr}}$ (minimum range inside the swept forward corridor of half-width $0.28\text{ m}$ ahead of the LiDAR):
  $$v_{\text{safe}}(d_{\text{corr}}) = -a_{\text{dec}}\,t_{\text{lat}} + \sqrt{(a_{\text{dec}}\,t_{\text{lat}})^2 + 2 a_{\text{dec}}\,\max\!\left(0,\; d_{\text{corr}} - d_{\text{stop,min}}\right)}$$
* **Turn Curvature Scaling:** Reduce allowed speed during sharp gap turns:
  $$v_{\text{limit}} = v_{\text{safe}}(d_{\text{corr}}) \cdot \max\!\left(0.35,\; \cos^{1.5}(\theta_{\text{gap}})\right)$$
  Map $v_{\text{limit}}$ to max allowed ESC effort $u_{\text{safe}}$ via calibrated `(effort -> rf2o steady speed)` lookup (e.g. $u_{\text{safe}} = u_{\text{min\_move}} + k_{v2u}\,v_{\text{limit}}$) and clamp $u_{\text{cmd}} = \min(u_{\text{target}}, u_{\text{safe}})$. If $d_{\text{corr}} \le d_{\text{stop,min}}$, force $u_{\text{cmd}} = 0$ and switch to `PIVOT` toward the widest gap.

### 3.3 (c) STUCK Detection, Bounded Push-Harder, and Give-Up Rule
**Inputs Evaluated Over Sliding Window $W = 1.2\text{ s}$:**
1. **LiDAR Health Gate (Critical for RPLIDAR A2M8 in sun!):**
   * `scan_age < 0.25 s`
   * `valid_ray_ratio` (fraction of rays with finite range in $[0.15\text{ m}, 10\text{ m}]$) $\ge 0.50$
   * `rf2o_ok`: `rf2o_laser_odometry` ([Jaimez et al., ICRA 2016](https://github.com/MAPIRlab/rf2o_laser_odometry)) pose age $< 0.25\text{ s}$ and no absurd jump ($\|\Delta \mathbf{p}\| < 0.8\text{ m}$ per scan).
2. **Forward-Stuck Predicate** (all must hold over $W = 1.2\text{ s}$):
   * Commanded effort $u_{\text{cmd}} \ge 110\,\mu\text{s}$ effective, AND front corridor obstacle distance $d_{\text{corr}} > d_{\text{obst\_lockout}} = 0.60\text{ m}$ (**never push if an obstacle is directly in front**).
   * `rf2o` displacement $\|\mathbf{p}(t) - \mathbf{p}(t - W)\| < 0.04\text{ m}$ AND $|\hat{v}_{\text{rf2o}}| < 0.03\text{ m/s}$.
   * **Scan-to-scan cross-check:** Median change over valid forward-sector rays ($\pm 45^\circ$) $\text{median}_i |r_t(\theta_i) - r_{t-W}(\theta_i)| < 0.03\text{ m}$ (catches cases where `rf2o` stalls or glitches).
   * **IMU tilt guard:** Pitch/roll from `accel_x/z` $< 15^\circ$ (don't climb/tip onto a boulder).
3. **Pivot-Stuck Predicate** (when in `PIVOT` mode with $|\omega_{\text{cmd}}| > 0.3\text{ rad/s}$ for $W = 1.0\text{ s}$):
   * Ignore `rf2o` translation ($v \approx 0$ is expected); trigger if IMU $|\bar{\omega}_z| < 0.06\text{ rad/s}$ ($3.4\,^\circ/\text{s}$).

**Bounded Step Push-Harder & Give-Up State Machine:**
* **Step Escalation:** On stuck trigger, increment `stuck_step` ($1 \dots N_{\max}$, $N_{\max} = 3$):
  * Forward stuck: $u_{\text{boost}} = \min\!\left(u_{\text{boost,max}},\; u_{\text{base}} + \text{stuck\_step}\cdot \Delta u_{\text{step}}\right)$ with $\Delta u_{\text{step}} = 35\,\mu\text{s}$ and hard cap $u_{\text{boost,max}} = 300\,\mu\text{s}$ effective ($340\,\mu\text{s}$ total pulse offset). Hold each step for $T_{\text{push}} = 1.0\text{ s}$.
  * Pivot stuck: command STM32 `stiction_kick_en` or increase $|\omega_{\text{cmd}}|$ / differential boost by $+35\,\mu\text{s}$ up to $N_{\max}=3$ pulses.
* **Break-Free:** As soon as $\|\Delta \mathbf{p}_{\text{rf2o}}\| > 0.08\text{ m}$ (or $|\omega_z| > 0.25\text{ rad/s}$ for pivot), drop boost back to nominal `u_target` over $0.5\text{ s}$ and reset `stuck_step = 0` (do **not** overwrite `u_cruise_last` with the boost value).
* **Give-Up Rule:** If `stuck_step == 3` finishes $1.0\text{ s}$ with no motion (total stuck duration $\approx 4.2\text{ s}$):
  1. Immediately cut throttle ($u_{\text{cmd}} = 0$) for $0.5\text{ s}$ to protect brushed motors/ESC from thermal stall.
  2. Execute a bounded escape attempt: reverse at $-150\,\mu\text{s}$ effective for $0.7\text{ s}$ (only if rear LiDAR arc $> 0.6\text{ m}$), then pivot $45^\circ\text{–}90^\circ$ toward the widest side gap.
  3. If escape also fails (2nd give-up within $15\text{ s}$), latch `FAULT_STUCK` (neutral $1500\,\mu\text{s}$) and require operator reset.

**Edge Cases:**
* **Sun-blind RPLIDAR A2M8:** The Slamtec RPLIDAR A2M8 datasheet explicitly restricts outdoor operation to environments *without direct sunlight exposure*. Direct sun floods the triangulation sensor, dropping `valid_ray_ratio` and starving `rf2o` of scan gradients so `rf2o` reports $v \approx 0$—which would trick a naive stuck detector into flooring the throttle blind! **Mitigation:** Whenever `valid_ray_ratio < 0.50` for $> 0.4\text{ s}$, inhibit stuck-boost completely, drop to `LIDAR_DEGRADED` crawl speed ($u \le 120\,\mu\text{s}$) or stop, and rely on IMU gyro for straight-line hold until rays recover.
* **Not pushing into an obstacle:** Combine $d_{\text{corr}} > 0.60\text{ m}$ lockout with a *range-shrink check*: if the forward-arc minimum range *is* shrinking ($\Delta d_{\text{corr}} < -0.03\text{ m}$), the rover *is* moving toward an obstacle even if `rf2o` lags—immediately cancel boost.

---

## 4. Hardware & Firmware Pitfalls

1. **ESC Arming & Reverse Mode:**
   * Hobby brushed ESCs (e.g. Hobbywing QuicRun 1060/1080/860) require clean $1500 \pm 10\,\mu\text{s}$ for **$2.5\text{–}3.0\text{ s}$** at power-on before arming. Start the STM32 $50\text{ Hz}$ PWM at $1500\,\mu\text{s}$ *immediately* in `setup()` before gyro calibration so the $3\text{ s}$ calibration doubles as the ESC arming window.
   * **Double-Tap Brake Trap:** Verify ESC jumper/programming is set to **F/R (Crawler / Boat)**, *not* F/B/R (Forward/Brake/Reverse). In F/B/R mode, crossing $1500\,\mu\text{s}$ locks the wheels in brake instead of reversing.
2. **Zero-Jitter PWM & Timer Pin Conflict on Black Pill:**
   * Never use software bit-bang `Servo` (preempted by UART/I2C ISRs $\to$ jitter). Use [`HardwareTimer`](https://github.com/stm32duino/Arduino_Core_STM32/wiki/HardwareTimer-library) at $84\text{ MHz}$ APB1 timer clock: prescaler `84 - 1` ($1\text{ MHz}$ tick = $1\,\mu\text{s}$ resolution), `ARR = 20000 - 1` ($50.00\text{ Hz}$), `CCR` preload enabled.
   * **Pin Conflict Warning:** On STM32F401CCU6, **`PB6`/`PB7` are both `I2C1_SCL/SDA` and `TIM4_CH1/CH2`!** Put the two ESC PWMs on **`TIM3`** (`PA6` = `TIM3_CH1`, `PA7` = `TIM3_CH2`, or `PB0`/`PB1`) or **`TIM2`** (`PA0`/`PA1`).
3. **STM32 I2C Hang Recovery (`PB6`/`PB7`):**
   * If STM32 resets mid-I2C read (e.g., via watchdog), the MPU6050 can hold SDA low, locking the STM32F4 `I2C1` `BUSY` flag (known STM32F4 I2C errata).
   * **Fix (NXP UM10204 Sec. 3.1.16 + HAL reset):** Before `Wire.begin()` and whenever any I2C read times out ($> 5\text{ ms}$): switch `PB6`/`PB7` to `GPIO_MODE_OUTPUT_OD`, pulse SCL (`PB6`) up to $9\times$ until SDA (`PB7`) reads `HIGH`, generate a manual `STOP` condition, execute `__HAL_RCC_I2C1_FORCE_RESET()` / `RELEASE_RESET()`, and re-init I2C. Add external **$2.2\text{–}4.7\text{ k}\Omega$ pull-ups to $3.3\text{ V}$** (internal $\sim 40\text{ k}\Omega$ pull-ups are too weak for motor noise).
4. **Watchdog (`IWatchdog`):**
   * Enable [`IWatchdog.begin(500000)`](https://github.com/stm32duino/Arduino_Core_STM32/tree/main/libraries/IWatchdog) ($500\text{ ms}$ IWDG clocked by $\sim 32\text{ kHz}$ LSI) and call `IWatchdog.reload()` **only** at the bottom of a non-blocking main loop after confirming the $200\text{ Hz}$ tick and I2C health. Because `setup()` forces $1500\,\mu\text{s}$ immediately, an IWDG reset fails safe.
5. **MPU6050 Vibration Aliasing on Brushed Motors:**
   * OG555 brushed commutators + gearbox + wheel lugs excite $50\text{–}300\text{ Hz}$ noise. Never use `DLPF_CFG = 0` ($256\text{ Hz}$ BW) with a $100\text{–}200\text{ Hz}$ loop (aliases straight into yaw!). Use `DLPF_CFG = 3` ($42\text{ Hz}$) or `4` ($20\text{ Hz}$) at $1\text{ kHz}$ internal rate, mount the MPU6050 on foam/sorbothane near the CG, add $0.1\,\mu\text{F}$ ceramic caps across each motor's terminals (and motor case to terminals), and route I2C wires away from ESC/battery leads.
6. **Raspberry Pi 5 UART (`/dev/ttyAMA0`) & Logic Levels:**
   * On Pi 5, the RP1 I/O controller manages GPIO 14 (TX) / GPIO 15 (RX). Adding `dtparam=uart0=on` in `/boot/firmware/config.txt` enables **`/dev/ttyAMA0`** (the 3-pin JST debug header is `/dev/ttyAMA10`, and **`/dev/serial0` on Pi 5 points to `ttyAMA10`, NOT GPIO 14/15**!). Open `/dev/ttyAMA0` explicitly in ROS 2, ensure user is in `dialout`, and verify no `getty`/`ModemManager` binds to it.
   * **Logic Levels & Grounding:** Both Pi 5 GPIO and STM32F401CCU6 are **$3.3\text{ V}$** (Pi 5 GPIOs are **not $5\text{ V}$ tolerant**). Place $220\text{ }\Omega$ series resistors on TX/RX, **never** connect the ESC's $5\text{ V}$ BEC power wire to STM32 $3.3\text{ V}$ or Pi $5\text{ V}$, and use a star ground so brushed motor return currents don't lift the UART ground reference.

---

## 5. Recommended Concrete Design & Parameter Table

**End-to-End Architecture:**
* **STM32F401CCU6 ($200\text{ Hz}$ control / $50\text{ Hz}$ `TIM3` PWM):** Reads MPU6050 raw `GYRO_Z` + `ACCEL_X/Z` over $400\text{ kHz}$ `I2C1` (`PB6/PB7` with 9-clock recovery), integrates bias-compensated yaw, runs cascaded outer heading P + inner yaw-rate PID+FF + stiction kick + steering-priority saturation sharing + per-channel deadband mapping, feeds `IWatchdog`, enforces $250\text{ ms}$ UART command timeout, and streams $100\text{ Hz}$ COBS+CRC16 telemetry.
* **Pi 5 ROS 2 Jazzy ($20\text{–}50\text{ Hz}$ planner):** `rplidar_ros` ($10\text{–}13\text{ Hz}$) $\to$ `rf2o_laser_odometry` + Follow-The-Gap reactive avoider $\to$ variable speed ramp (persisted `u_cruise_last` + stopping-distance clamp + sun-blind/stuck-escalation state machine) $\to$ `/dev/ttyAMA0` COBS+CRC16 commands at $50\text{ Hz}$.

| Subsystem | Parameter | Recommended Value | Units | Rationale |
| :--- | :--- | :--- | :--- | :--- |
| **MPU6050** | `DLPF_CFG` (`0x1A`) | `3` ($42\text{ Hz}$ BW) | enum | Anti-aliases motor vibration ($4.8\text{ ms}$ delay); drop to `4` ($20\text{ Hz}$) if noisy |
| **MPU6050** | `SMPLRT_DIV` (`0x19`) | `4` ($200\text{ Hz}$ ODR) | enum | $1000/(1+4)=200\text{ Hz}$ deterministic polling |
| **MPU6050** | `FS_SEL` (`0x1B`) | `1` ($\pm 500\,^\circ/\text{s}$) | enum | $65.5\text{ LSB}/(^\circ/\text{s})$; avoids saturation on bumps/pivots |
| **MPU6050** | `CLKSEL` (`0x6B`) | `3` (Z-gyro PLL) | enum | Reduces thermal gyro bias drift vs. internal RC |
| **Calibration** | Boot bias samples / std limit | $600$ ($3.0\text{ s}$) / $<0.5\,^\circ/\text{s}$ | samples | Doubles as ESC $3\text{ s}$ neutral arming window |
| **Calibration** | ZUPT EWMA $\alpha$ / threshold | $0.005$ / $<1.5\,^\circ/\text{s}$ for $0.5\text{ s}$ | — | Tracks bias drift when commanded stop |
| **STM32 Loop** | Control / ESC PWM rate | $200$ / $50.00$ | Hz | Low integration lag; exact `TIM3` hardware PWM (`PA6`/`PA7`) |
| **ESC Mapping** | Deadband / neutral / cap $M_{\max}$ | $\pm 40$ / $1500$ / $360$ (eff.) | $\mu\text{s}$ | Eff. $360\,\mu\text{s} \equiv [1100, 1900]\,\mu\text{s}$ pulse (safe thermal cap) |
| **Cascade PID** | Outer $K_{p,\psi}$ / $\omega_{\max}$ | $2.0$ / $1.2$ | $\text{s}^{-1}$ / $\text{rad/s}$ | Clamped yaw-rate target; bumpless with `RATE` mode |
| **Cascade PID** | Inner $K_{\text{ff},\omega}$ / $K_{p,\omega}$ / $K_{i,\omega}$ / $K_{d,\omega}$ | $75$ / $45$ / $25$ / $0$ | $\mu\text{s}$ eff. | Start $K_{i,\omega}=0$ during wheels-up & floor step tests |
| **Cascade PID** | $I_{\max}$ / steering priority | $120$ / $100\%$ (`STR_THR_MIX=1.0`) | $\mu\text{s}$ | Backs off `fwd_effort` before clipping differential torque |
| **Pivot Kick** | $m_{\text{piv,min}}$ / $K_{\text{ff,piv}}$ / kick | $165$ / $30$ / $+60$ for $\le 200\text{ ms}$ | $\mu\text{s}$ eff. | Breaks M-sand scrub ($\approx 205\text{–}295\,\mu\text{s}$ pulse offset) |
| **UART Link** | Baud / Framing / Rates | $115200$ / COBS+CRC16 / $50\text{ Hz}$ CMD, $100\text{ Hz}$ TLM | — | $\sim 39\%$ bus load; deterministic `0x00` framing |
| **Failsafes** | STM32 CMD timeout / IWDG | $250$ / $500$ | ms | Forces $1500\,\mu\text{s}$ neutral & resets IWDG on hang |
| **Pi Planner** | Safety bubble / swept half-width | $0.305$ ($0.47$ pivot) / $0.28$ | m | Derived from $b=0.37\text{ m}$, $L=0.86\text{ m}$ |
| **Pi Planner** | $t_{\text{lat}}$ / $a_{\text{dec}}$ / $d_{\text{stop,min}}$ | $0.20$ / $1.0$ / $0.45$ | s / $\text{m/s}^2$ / m | Conservative stopping envelope for $10\text{ Hz}$ LiDAR on sand |
| **Pi Planner** | Free ramp $r_{\text{up}}$ / $u_{\text{cap}}$ | $15$ / $260$ (eff.) | $\mu\text{s/s}$ / $\mu\text{s}$ | Ramps from persisted `u_cruise_last` ($110\text{–}260\,\mu\text{s}$) |
| **Stuck Logic** | Window $W$ / $\Delta p_{\min}$ / lockout $d$ | $1.2$ / $0.04$ / $0.60$ | s / m / m | Requires `valid_ray_ratio >= 0.50` (sun-blind guard) |
| **Stuck Boost** | $\Delta u_{\text{step}}$ / max steps / $u_{\text{boost,max}}$ | $+35$ / $3$ / $300$ (eff.) | $\mu\text{s}$ | $1.0\text{ s}$/step; then reverse-pivot escape or `FAULT_STUCK` |
