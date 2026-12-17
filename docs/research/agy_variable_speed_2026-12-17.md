Below is a synthesis of variable-speed control methods, safety-zone sizing, multi-sensor confidence scaling, terrain/IMU handling, and open-loop PWM calibration tailored to your 86 cm × 0.37 m skid-steer rover.

---

## 1. Speed Scaling by Obstacle Proximity, Latency, and Coast Distance

### 1.1 Existing Algorithms & ROS / ROS 2 Implementations

| Method / Package | Core Velocity-Scaling Formulation | Notes for Your Rover | Reference |
| :--- | :--- | :--- | :--- |
| **Linear Proximity Ramp** | $v_{\text{prox}} = v_{\min} + (v_{\max} - v_{\min}) \cdot \operatorname{clip}\!\left(\frac{d - d_{\text{stop}}}{d_{\text{slow}} - d_{\text{stop}}},\, 0,\, 1\right)$ | Simplest baseline; drops smoothly to $0$ (stop/pivot) when $d \le d_{\text{stop}}$. | Standard reactive baseline |
| **Time-to-Collision (TTC)** | $v_{\text{ttc}} = \operatorname{clip}\!\left(\frac{d - d_{\text{margin}}}{\text{TTC}_{\min}},\, 0,\, v_{\max}\right)$ | Better than pure distance when speed varies, but ignores quadratic braking/coast distance ($\propto v^2$). | Used in collision monitors |
| **Physics-Bounded Stopping Law (DWA Admissibility)** | $d_{\text{avail}} \ge v \tau_{\text{lat}} + \frac{v^2}{2 a_{\text{dec}}} + d_{\text{margin}}$ | Guarantees stopping before impact; solves cleanly for $v_{\text{safe}}(d)$ (Section 1.2). | Fox, Burgard & Thrun (1997), *IEEE RAM* ([CMU PDF](https://www.cs.cmu.edu/~motionplanning/papers/sbp_papers/integrated3/fox_dwa.pdf)) |
| **ISO/TS 15066 Speed & Separation Monitoring (SSM)** | $S_p(t_0) = S_h + S_r + S_s + C + Z_d + Z_r$ | Splits separation into human/moving-obstacle travel ($S_h$), reaction travel ($S_r = \int v_r\,dt$), stopping distance ($S_s$), intrusion ($C$), and sensor/pose uncertainty ($Z_d, Z_r$). For static boulders/craters ($S_h = 0$), reduces to reaction + coast + sensor uncertainty. | ISO/TS 15066 ([NIST overview](https://www.nist.gov/el/intelligent-systems-division-73500/speed-and-separation-monitoring)) |
| **VFH / VFH+ Speed Control** | $S' = S_{\max}\left(1 - \frac{\min(h'_c,\, h_m)}{h_m}\right)$ | Scales forward speed down linearly with smoothed polar obstacle density $h'_c$ in the chosen steering sector up to cutoff $h_m$. | Borenstein & Koren (1991); Ulrich & Borenstein (1998), *ICRA* ([CMU copy](https://www.cs.cmu.edu/~./motionplanning/papers/sbp_papers/integrated1/borenstein_VFH+.pdf)) |
| **Nav2 Regulated Pure Pursuit (RPP)** | $v_{\text{prox}} = v_{\text{raw}} \cdot \text{clamp}$; enforces $v = \min(v_{\text{cost}}, v_{\text{curv}})$ and floor `regulated_linear_scaling_min_speed` | Cost scaling (`use_cost_regulated_linear_velocity_scaling`, `cost_scaling_dist`, `cost_scaling_gain`) assumes a local costmap + path tracker, which is heavier than your reactive loop and relies on reliable odometry. | Macenski et al. (2023), [arXiv:2305.20026](https://arxiv.org/abs/2305.20026); [Nav2 RPP Docs](https://docs.nav2.org/configuration/packages/configuring-regulated-pp.html) |
| **ROS 2 `nav2_collision_monitor`** | Layered `stop`, `slowdown` (`slowdown_ratio`), `limit` (`linear_limit`, `angular_limit`), `approach` (`time_before_collision`), and `VelocityPolygon` | Runs directly on `LaserScan`/`PointCloud2` bypassing costmaps; drops cleanly in front of an ESC driver if you want a separate safety watchdog node. | [ros-navigation/navigation2 (`nav2_collision_monitor`)](https://github.com/ros-navigation/navigation2/tree/main/nav2_collision_monitor); [Docs](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html) |
| **ROS 1 `safety_limiter`** | Linear trajectory prediction over `dt` with `lin_acc`, `ang_acc`, `d_margin`, loop `freq`, and `cloud_timeout` | Explicitly warns that `lin_acc` must not exceed true physical deceleration and `d_margin` must cover latency $\times$ velocity. | [at-wat/neonavigation (`safety_limiter`)](https://github.com/at-wat/neonavigation/tree/master/safety_limiter) |

### 1.2 Stopping Distance With Latency and Unbraked ESC Coast

Because your hobby brushed ESC coasts to neutral (`1500 us`) without active braking, stopping distance from speed $v$ has **three physical parts**:

$$d_{\text{stop}}(v) = \underbrace{v \cdot \tau_{\text{lat}}}_{\text{Latency travel}} + \underbrace{\frac{1}{2} v \cdot \tau_{\text{ramp,stop}}}_{\text{Command ramp-down (if any)}} + \underbrace{\frac{v^2}{2 a_{\text{coast}}}}_{\text{Unbraked coast}} + d_{\text{margin}}$$

- **$\tau_{\text{lat}}$ (total perception-to-ESC latency):**
  - **Lidar path:** scan period ($\frac{1}{10\text{–}13\text{ Hz}} \approx 77\text{–}100\text{ ms}$) + USB/ROS transport + numpy processing + 50 Hz ESC frame ($\le 20\text{ ms}$) $\approx \mathbf{0.12\text{–}0.16\text{ s}}$.
  - **Camera path (Depth Anything V2 at 2–5 Hz):** frame age ($200\text{–}500\text{ ms}$) + inference time $\approx \mathbf{0.30\text{–}0.60\text{ s}}$.
- **$\tau_{\text{ramp,stop}}$:** **Always bypass the deceleration slew-rate ramp on emergency `stop`!** If a soft ramp takes $0.3\text{ s}$ to drop to `1500 us`, it adds $0.15 v$ meters of unnecessary travel.
- **$a_{\text{coast}}$ (coast deceleration):** On sand, rolling resistance + OG555 gearbox friction typically yields $a_{\text{coast}} \approx 1.0\text{–}2.5\text{ m/s}^2$ (lower on downhill or packed dirt, higher in deep dry sand). You should measure $a_{\text{coast}}$ empirically (Section 5.4).
- **$d_{\text{margin}}$:** Sensor uncertainty + bumper/lidar offset + slope margin (typically $0.15\text{–}0.25\text{ m}$, analogous to $Z_d + Z_r$ in ISO/TS 15066).

#### Inverting Stopping Distance Into a Safe Speed Cap $v_{\text{safe}}(d)$

Given current forward clearance $d$ past the front bumper, solving $v \tau_{\text{lat}} + \frac{v^2}{2 a_{\text{coast}}} \le \max(0,\, d - d_{\text{stop,min}})$ for $v$ gives the **physics-exact speed ceiling**:

$$v_{\text{safe}}(d) = -a_{\text{coast}} \tau_{\text{lat}} + \sqrt{(a_{\text{coast}} \tau_{\text{lat}})^2 + 2 a_{\text{coast}} \max(0,\, d - d_{\text{stop,min}})}$$

**Numerical check against your current `0.60 m` stop zone** (assuming $a_{\text{coast}} = 1.5\text{ m/s}^2$ and $d_{\text{stop,min}} = 0.15\text{ m}$ margin, leaving $0.45\text{ m}$ stopping travel):
- **Lidar healthy ($\tau_{\text{lat}} = 0.15\text{ s}$):** $v_{\text{safe}}(0.60\text{ m}) \approx \mathbf{0.96\text{ m/s}}$. If your `178 us` cruise speed exceeds $\sim 0.95\text{ m/s}$, a `0.60 m` stop zone is already slightly tight on hard dirt/downhill.
- **Lidar sun-blind, relying on 2–5 Hz camera ($\tau_{\text{lat}} = 0.45\text{ s}$):** $v_{\text{safe}}(0.60\text{ m}) \approx \mathbf{0.67\text{ m/s}}$. To stop inside `0.60 m` on camera alone, speed **must** be capped below $\sim 0.67\text{ m/s}$ (or $d_{\text{stop}}$ enlarged).

**Sizing the steer/slowdown zone $d_{\text{slow}}$:** Set $d_{\text{slow}} \ge d_{\text{stop}}(v_{\max}) + v_{\max} \cdot T_{\text{steer}}$, where $T_{\text{steer}} \approx 0.5\text{–}0.8\text{ s}$ gives the rover time to smoothly decelerate and steer around an obstacle without hitting `stop` (`1.2 m–1.5 m` past the front bumper for $\sim 1.0\text{–}1.2\text{ m/s}$ top speed, matching your current $0.6 + 0.6 = 1.2\text{ m}$ geometry well).

---

## 2. Turning Speed Scaling, Skid-Steer Slip on Sand, and Acceleration/Jerk Limiting

### 2.1 Skid-Steer Geometry & Turning Slip on Sand
Classic skid-steer dynamic analyses — **Caracciolo, De Luca & Iannitti (1999)** (*ICRA*, pp. 2632–2638) and **Kozłowski & Pazderski (2004)** (*Int. J. Appl. Math. Comput. Sci.*, 14(4), 477–496) — model 4-wheel skid-steered vehicles via Instantaneous Centers of Rotation (ICRs) that shift outward under lateral tire-ground friction.

Your rover has length $L \approx 0.86\text{ m}$ and track $b = 0.37\text{ m}$, giving a high **aspect ratio $L/b \approx 2.32$**. On loose sand:
- High $L/b$ creates large lateral scrub resistance during turns, which shifts the ICRs outward and makes the true turning radius *larger* than rigid-ground kinematics predict.
- Driving fast forward while commanding a sharp turn causes outer/inner wheels to shear sand and dig trenches, increasing sinkage and power draw. That is why your rover already needs a higher PWM offset (`236 us`) to break static lateral shear when pivoting on the spot.

### 2.2 Speed Scaling by Turning / Gap Heading Error
Because your reactive planner searches gaps in $5^\circ$ steps up to $\pm 120^\circ$ (rather than tracking a spline with curvature $\kappa$), you can adapt **Nav2 RPP's curvature scaling** ($v_{\text{curv}} = v \cdot \min(1,\, R / R_{\min})$ where $R = 1/|\kappa|$) directly to **gap heading error $\Delta\theta$**:

1. **Continuous forward-turn attenuation** for $|\Delta\theta| < \theta_{\text{pivot}}$ (e.g. $\theta_{\text{pivot}} = 45^\circ\text{–}55^\circ$):
   $$s_{\text{turn}}(\Delta\theta) = \max\!\left(s_{\text{turn,min}},\; 1 - (1 - s_{\text{turn,min}})\left(\frac{|\Delta\theta|}{\theta_{\text{pivot}}}\right)^p\right)$$
   with $s_{\text{turn,min}} \approx 0.35\text{–}0.50$ and $p = 1.0\text{–}1.5$.
2. **Pivot transition** for $|\Delta\theta| \ge \theta_{\text{pivot}}$: drop forward speed $v \to 0$ and execute your `236 us` spot pivot (with hysteresis, e.g., enter pivot at $|\Delta\theta| \ge 50^\circ$, exit back to arc-driving at $|\Delta\theta| \le 30^\circ$, to prevent chattering on sand).

### 2.3 Asymmetric Acceleration & Jerk Limiting (in $\mu\text{s/s}$)
To protect the OG555 gearboxes from shock torque and avoid wheelspin/trenching on sand:
- **Trapezoidal slew-rate limiter** (analogous to [`nav2_velocity_smoother`](https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html) in `OPEN_LOOP` mode, applied directly to active PWM offset $u_{\text{off}} \ge 0$):
  $$u_{\text{off}}[k] = \begin{cases}
  0, & \text{if } \text{estop} \text{ (bypass ramp!)} \\
  \min\!\big(u_{\text{target}}[k],\; u_{\text{off}}[k-1] + r_{\text{up}} \Delta t\big), & \text{if } u_{\text{target}}[k] > u_{\text{off}}[k-1] \\
  \max\!\big(u_{\text{target}}[k],\; u_{\text{off}}[k-1] - r_{\text{down}} \Delta t\big), & \text{otherwise}
  \end{cases}$$
  - **Asymmetry is essential:** soft $r_{\text{up}} \approx 150\text{–}220\ \mu\text{s/s}$ ($\sim 0.8\text{–}1.2\text{ s}$ from deadband to `178 us` cruise) prevents sand dig-in and gear shock; faster $r_{\text{down}} \approx 350\text{–}500\ \mu\text{s/s}$ for normal slowdowns; **instant zero** on emergency stop.
- **Optional jerk-limiting (S-curve):** If gearbox backlash still clunks when acceleration starts/stops, either use [`pantor/ruckig`](https://github.com/pantor/ruckig) (available in Python/C++) or clamp $\ddot{u}_{\text{off}}$ with a 2-line discrete jerk limiter ($|a[k] - a[k-1]| \le j_{\max}\Delta t$). In practice, a `150–200 us/s` ramp at `20–50 Hz` already eliminates nearly all shock on brushed DC gearmotors.
- **Important architecture change:** Your current motor commands are *event-driven* with a `0.5 s` watchdog. Ramping and latency-aware speed control **must run on a fixed-rate timer (20–50 Hz)** so the ramp steps smoothly between sensor frames and continuously feeds the `0.5 s` watchdog.

---

## 3. Speed by Perception Confidence & Lidar + Camera Fusion

### 3.1 Sensor Failure Modes on Your Stack
- **RPLIDAR A2M8 in sunlight:** Uses 785 nm modulated laser triangulation; the Slamtec datasheet explicitly warns against direct sunlight, which saturates the linear receiver and drops valid points (your observed `5–12%` valid beams). Sparse scans also starve `rf2o_laser_odometry` (Jaimez et al., 2016, *ICRA*, [MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry)) of range-flow spatial gradients.
- **Depth Anything V2** (Yang et al., 2024, NeurIPS, [arXiv:2406.09414](https://arxiv.org/abs/2406.09414), [DepthAnything/Depth-Anything-V2](https://github.com/DepthAnything/Depth-Anything-V2)): Monocular metric depth at `2–5 Hz` is accurate `< 1 m`, reads `~20%` short at `1–2 m` (which is **fail-safe** for obstacle avoidance, though noisy on flat sand if not ground-filtered), and unusable `> 4 m`. Its primary risk is **latency (`200–500 ms`)**, not optimism.

### 3.2 Confidence-Based Speed Scaling
Compute perception health separately over the **forward hazard sector** (e.g., $\pm 60^\circ$, not $360^\circ$, because low sun glare is directional):

1. **Lidar confidence:** $\rho_{\text{lidar}} = N_{\text{valid,fwd}} / N_{\text{expected,fwd}}$, smoothed with an EMA ($\alpha \approx 0.3$):
   $$c_{\text{lidar}} = \operatorname{clip}\!\left(\frac{\rho_{\text{lidar}} - \rho_{\text{bad}}}{\rho_{\text{good}} - \rho_{\text{bad}}},\, 0,\, 1\right)$$
   (e.g., $\rho_{\text{bad}} = 0.08$, $\rho_{\text{good}} = 0.35$). Also check age: if $\Delta t_{\text{lidar}} > 0.35\text{ s}$, $c_{\text{lidar}} = 0$.
2. **Camera confidence:** Freshness decay over frame age $\Delta t_{\text{cam}}$:
   $$c_{\text{cam}} = \operatorname{clip}\!\left(1 - \frac{\Delta t_{\text{cam}} - \Delta t_{\text{cam,nom}}}{\Delta t_{\text{cam,max}} - \Delta t_{\text{cam,nom}}},\, 0,\, 1\right)$$
   (e.g., full confidence up to $\Delta t_{\text{cam,nom}} = 0.55\text{ s}$, zero past $\Delta t_{\text{cam,max}} = 1.0\text{ s}$).
3. **Effective latency & confidence cap:**
   - If lidar is healthy ($c_{\text{lidar}} \ge 0.5$), use $\tau_{\text{lat}} = \tau_{\text{lidar}} \approx 0.15\text{ s}$.
   - If lidar is sun-blind ($c_{\text{lidar}} < 0.5$) and camera is healthy ($c_{\text{cam}} > 0$), switch effective latency to $\tau_{\text{lat}} = \max(\tau_{\text{cam}},\, \Delta t_{\text{cam}} + 0.1\text{ s}) \approx 0.45\text{–}0.60\text{ s}$ inside $v_{\text{safe}}(d)$, **and** cap speed to $v_{\text{cam,cap}}$ (e.g., $0.60\text{–}0.70\text{ m/s}$) because Depth Anything V2 loses reliability past `2–2.5 m`.
   - If **both** sensors are degraded/stale ($c_{\text{comb}} = \max(c_{\text{lidar}}, c_{\text{cam}}) < 0.3$), cap to creep speed ($v_{\text{creep}} \approx 0.25\text{–}0.35\text{ m/s}$) for up to $1.0\text{ s}$, then stop if completely blind past timeout.

### 3.3 Conservative Lidar + Camera Depth Fusion
To fuse them cleanly in your existing numpy polar/footprint pipeline without building a full 3D voxel map:
1. **Camera preprocessing:** Crop image to the forward corridor and vertical band above the flat ground plane (using IMU pitch $\theta_p$ to adjust the ground horizon line, or filter points whose estimated height $z$ in base frame satisfies $z_{\min} < z < z_{\max}$, e.g. $0.08\text{ m}$ to $0.60\text{ m}$, so flat sand and sky are excluded). Discard depth values $> 2.5\text{ m}$ (where Depth Anything V2 becomes unreliable).
2. **Latency compensation:** Because a camera frame is $\Delta t_{\text{cam}}$ old when fused, shift its range inward by worst-case forward motion since capture:
   $$d_{\text{cam,comp}}(\theta_i) = \max\!\big(0,\; d_{\text{cam}}(\theta_i) - v_{\text{est}} \cdot \Delta t_{\text{cam}}\big)$$
3. **Conservative min-distance per angular bin $\theta_i$:**
   $$d_{\text{fused}}(\theta_i) = \min\!\Big(d_{\text{lidar,valid}}(\theta_i),\;\; d_{\text{cam,comp}}(\theta_i)\Big)$$
   where missing/invalid rays are ignored (not treated as $\infty$ for confidence scoring, and treated as "unknown" unless camera covers that bin). Because Depth Anything V2 is `~20%` short at `1–2 m`, taking the minimum biases slightly toward early slowdown/avoidance rather than collision — which is safe as long as you guard against false ground detections via height filtering and temporal persistence (e.g., require $\ge 2$ frames or $\ge N_{\min}$ pixels in a bin, just like `min_points` in `nav2_collision_monitor`).

---

## 4. Terrain / IMU Scaling and Encoderless Stuck Detection

### 4.1 Pitch/Roll & Vibration Speed Scaling
1. **Tilt (Pitch $\theta_p$, Roll $\phi_r$):** Run a lightweight complementary filter on the MPU6050 gyro + accel (at $\ge 50\text{–}100\text{ Hz}$). High tilt on crater rims or mounds increases tip-over risk and pitches the 2D lidar into the sand (creating false close hits) or over obstacles:
   $$s_{\text{tilt}} = \operatorname{clip}\!\left(1 - \frac{\max(|\theta_p|, |\phi_r|) - \alpha_{\text{warn}}}{\alpha_{\text{max}} - \alpha_{\text{warn}}},\, s_{\text{tilt,min}},\, 1\right)$$
   (e.g., $\alpha_{\text{warn}} = 10^\circ$, $\alpha_{\text{max}} = 22^\circ$, $s_{\text{tilt,min}} = 0.4$).
2. **Vibration / Terrain Roughness:** Following **Brooks & Iagnemma (2005)** (*"Vibration-based terrain classification for planetary exploration rovers"*, *IEEE T-RO*, 21(6), 1185–1191), wheel–terrain vibration encodes roughness and loose-soil interaction. Without running full PSD+LDA, compute the rolling RMS of gravity-removed acceleration magnitude (high-pass or zero-mean over a $0.3\text{–}0.5\text{ s}$ window):
   $$\sigma_a = \sqrt{\frac{1}{N}\sum_{i=1}^{N} \big(\|\mathbf{a}_i\| - \bar{a}\big)^2}$$
   Scale down linearly above a rough-terrain threshold $\sigma_{\text{warn}}$ to prevent chassis bounce from corrupting lidar/camera frames and overstressing gearboxes.

### 4.2 Stuck / Entrapment Detection (Without Wheel Encoders)
Because you have no encoders and `rf2o` fails in sunlight/open sand, rely on **IMU + commanded-action consistency**:
- **Case A — Pivot / Turn Stuck (High Reliability):** When commanding a spot pivot (`236 us` offset) or sharp turn for $> T_{\text{stuck,turn}} \approx 1.5\text{ s}$, compare commanded yaw rate against MPU6050 $z$-gyro $|\omega_z|$. If $|\omega_z| < \omega_{\text{min}}$ (e.g. $< 0.08\text{ rad/s}$ = $4.6^\circ/\text{s}$) continuously for $1.5\text{ s}$, the rover is mechanically wedged or bogged down.
- **Case B — Forward Stuck / Trenching (Moderate Reliability):** When commanding forward drive ($u_{\text{off}} \ge u_{\text{min,move}}$) for $> T_{\text{stuck,fwd}} \approx 2.0\text{–}3.0\text{ s}$:
  1. **Motor/drivetrain stall:** vibration $\sigma_a$ drops near the static noise floor $\sigma_{\text{idle}}$ (wheels aren't even spinning).
  2. **Wheel spin / trenching in sand:** vibration $\sigma_a$ stays elevated, **but** neither valid lidar/camera obstacle range shrinks ($\dot{d}_{\min} \approx 0$ when an obstacle is visible) nor `rf2o` (only when $\rho_{\text{lidar}} \ge 0.3$) registers displacement, while pitch/roll drifts monotonically (sinkage).
- **Important honest caveat:** Without encoders or motor current sensing, an IMU accelerometer alone cannot cleanly separate *smooth steady cruising on flat sand* from *free-spinning wheels trenched in place* when both lidar and camera see open empty horizon. Adding a $3 current sensor (e.g., INA226 / ACS712) or checking camera optical flow between frames closes this gap cleanly.
- **Recovery action:** Since the rover never reverses in normal avoidance, trigger a bounded **unstick maneuver** (brief alternating pivot wiggles, or a last-resort short `0.4–0.6 s` reverse pulse if rear clearance is unknown/supervised — or per competition rules, stop + flag fault/re-plan heading).

---

## 5. Open-Loop PWM Specifics (ESC Deadband, Nonlinearity, Voltage Sag, Calibration)

*(Note on polarity: on your ESC, forward cruise is `1322 us` = `1500 - 178 us`. All formulas below use positive forward magnitude $u_{\text{off}} \ge 0$, converted to ESC pulse via $u_{\text{pwm}} = 1500 - u_{\text{off}}$.)*

### 5.1 Deadband & Stiction Compensation
Your ESC deadband is $\pm 40\ \mu\text{s}$ (`1460–1540 us`), and geared OG555 motors on sand have additional gearbox/sand stiction $u_{\text{stiction}} > 40\ \mu\text{s}$. Sending small offsets (`45–65 us`) stalls the motor and heats the ESC/brushes without moving the rover.
- Empirically find $u_{\text{break}}$ (lowest offset that reliably starts rolling on sand) and $u_{\text{creep}}$ (lowest offset that keeps rolling smoothly on sand, typically $70\text{–}95\ \mu\text{s}$).
- Map any non-zero velocity request $v > 0$ onto $[u_{\text{creep}}, u_{\max}]$:
  $$u_{\text{off}} = 0 \quad \text{if } v \le v_{\text{stop}}, \qquad u_{\text{off}} \ge u_{\text{creep}} \quad \text{if } v > v_{\text{stop}}$$
- **Optional stiction kick:** When transitioning from $u_{\text{off}} = 0$ to $u_{\text{off}} \in [u_{\text{creep}}, u_{\text{break}})$, pulse $u_{\text{break}}$ for $60\text{–}100\text{ ms}$ before settling to $u_{\text{off}}$ (same principle as Pololu/motor-control friction kick compensation).

### 5.2 Nonlinear Speed-to-PWM Mapping
Under load on sand, speed vs. PWM offset is nonlinear (deadband + stiction + $I R$ voltage drop + quadratic sand drag). A simple power-law or 4-point piecewise-linear lookup table (LUT) calibrated from field timing is much more accurate than linear scaling:

$$u_{\text{off,nom}}(v) = u_{\text{creep}} + (u_{\text{cruise}} - u_{\text{creep}}) \left(\frac{v - v_{\text{creep}}}{v_{\text{cruise}} - v_{\text{creep}}}\right)^\gamma$$

where $u_{\text{cruise}} = 178\ \mu\text{s}$, $v_{\text{cruise}}$ is your measured speed at `178 us`, and $\gamma \in [0.7,\, 1.3]$ is fit to 4–5 measured PWM points (or use `numpy.interp(v, v_cal_table, u_cal_table)` directly!). Using `np.interp` on a 5-point table is trivial, exact, and requires zero curve-fitting assumptions.

### 5.3 Battery Voltage Sag Compensation
For a brushed DC motor driven at PWM duty $D$, steady-state no-load speed scales with $D \cdot V_{\text{batt}}$. As the battery discharges (e.g., 3S LiPo from `12.6 V` down to `10.8 V`, a ~14% drop — even more under sand load), `178 us` slows noticeably. If you measure pack voltage $V_{\text{meas}}$ (low-pass filtered with $\tau \approx 0.5\text{–}1.0\text{ s}$ so transient current spikes don't oscillate PWM):

$$u_{\text{off,cmd}} = \operatorname{clip}\!\left(u_{\text{off,nom}} \cdot \frac{V_{\text{nom}}}{V_{\text{meas}}},\;\; u_{\text{creep}},\;\; u_{\max}\right)$$

*(If you don't yet have an ADC/I2C battery voltage sensor feeding ROS, keep `178 us` calibrated at nominal mid-pack voltage and add a cheap I2C INA226/ADS1115 divider later — do not extrapolate $V_{\text{meas}}$ without measurement.)*

### 5.4 Calibrating Speed, Latency, and Coast Without Encoders
1. **Tape-measure calibration on actual competition sand:**
   Mark a `1.0 m` lead-in zone + `4.0 m` timed zone on flat sand. Run straight at fixed offsets (e.g. `90, 120, 150, 178, 210 us`), time the `4.0 m` pass with a stopwatch/video, and record pack voltage before/after each run. Compute $v_i = 4.0 / t_i$ to populate `(v_cal_table, u_cal_table)` for `np.interp`.
2. **Shaded-wall Lidar Step-Response Test (measures $v$, $\tau_{\text{lat}}$, and $a_{\text{coast}}$ at once!):**
   Indoors or in shade (where RPLIDAR A2M8 gives >90% valid beams), drive straight toward a flat cardboard/foam wall from `4.5 m` away at `178 us`, logging `LaserScan` front-beam range $d(t)$ and commanded `u_pwm(t)` at 50 Hz. Issue a hard stop (`1500 us`) at $d = 2.0\text{ m}$:
   - Slope of $d(t)$ before stop = exact cruise speed $v_{\text{cruise}}$.
   - Delay between stop threshold crossing and first drop in $|\dot{d}(t)|$ = exact $\tau_{\text{lat}}$.
   - Distance traveled from deceleration onset to rest divided into $v_{\text{cruise}}^2 / (2 \Delta d_{\text{coast}})$ = exact $a_{\text{coast}}$ (check on sand with video/tape measure too, since sand coasts faster than smooth floor!).

---

## 6. Ranked Recommendation, Parameter Table, and Step-by-Step Testing

### 6.1 Ranked Recommendations

1. **Rank 1 (Recommended): Physics-Bounded Multiplicative Speed Limiter + Asymmetric PWM Slew Limiter (20–50 Hz numpy node)**
   - **How it works:** Compute a clean scalar target speed $v_{\text{target}}$ each tick by taking the minimum/product of physics and confidence bounds:
     $$v_{\text{safe,prox}} = v_{\text{safe}}\big(d_{\text{fused,fwd}},\, \tau_{\text{lat,eff}},\, a_{\text{coast}}\big)$$
     $$v_{\text{target}} = \min\!\Big(v_{\text{safe,prox}},\;\; v_{\max} \cdot s_{\text{turn}}(\Delta\theta) \cdot s_{\text{tilt}} \cdot s_{\text{vib}} \cdot s_{\text{conf}}\Big)$$
     Map $v_{\text{target}} \to u_{\text{off,target}}$ via `np.interp` on your 5-point sand LUT (with deadband floor $u_{\text{creep}}$), apply asymmetric slew-rate limiting (`r_up`, `r_down`, instant `0` on estop), and publish at a fixed `20–50 Hz` to satisfy the `0.5 s` watchdog.
   - **Why Rank 1:** Zero dependence on wheel encoders or `rf2o`, deterministic in numpy, tiny parameter count, explicitly accounts for your unbraked ESC coast and 2–5 Hz Depth Anything V2 latency, and drops straight into your existing reactive gap-search controller.

2. **Rank 2: Hybrid — Rank 1 Reactive Controller + `nav2_collision_monitor` Safety Layer**
   - Keep Rank 1 for smooth cruise/turn/confidence control, and place ROS 2 `nav2_collision_monitor` (`stop` + `approach` polygons) as an independent safety wrapper on `cmd_vel`.
   - **Trade-off:** Extra ROS 2 node/TF/cost-free footprint config, slightly harder to tune PWM-level ramps when `cmd_vel` is clamped upstream of your ESC node, but great competition fail-safe separation.

3. **Rank 3 (Not Recommended Now): Nav2 RPP (`nav2_regulated_pure_pursuit_controller`) or DWA**
   - Both assume a continuous local path/goal, reliable odometry (`rf2o` + EKF fails in direct sun on open sand), and well-calibrated closed-loop `m/s` velocity tracking. Without wheel encoders, closed-loop speed regulation drifts heavily with sand slope and battery sag.

---

### 6.2 Starting Parameter Table (for Operator Confirmation & Tuning)

*(Verify $v_{\text{cruise}}$ at `178 us` first using Section 5.4; defaults below assume $v_{\text{cruise}} \approx 0.9\text{–}1.1\text{ m/s}$ and $a_{\text{coast}} \approx 1.5\text{ m/s}^2$.)*

| Parameter | Symbol / Name | Suggested Default | Rationale / Physical Basis |
| :--- | :--- | :--- | :--- |
| **Control loop rate** | `control_hz` | **25–50 Hz** (20–40 ms) | Replaces event-driven sends; feeds `0.5 s` watchdog cleanly & smooths ramps |
| **Deadband** | `u_deadband` | **40 us** (`1460–1540 us`) | Hardware ESC deadband around `1500 us` |
| **Min moving offset** | `u_creep` | **~75–90 us** *(tune on sand)* | Lowest offset that keeps rolling smoothly on sand without stalling |
| **Cruise / max forward offset** | `u_cruise` / `u_max` | **178 us** (`1322 us`) / **200 us** | Operator-verified ideal cruise speed; slight headroom only if latency allows |
| **Pivot offset** | `u_pivot` | **236 us** | Operator-verified spot-turn offset on sand |
| **Min stop distance** | `d_stop` | **0.60 m** (lidar) / **0.75 m** (cam-only) | `0.60 m` works at $\le 0.95\text{ m/s}$ with lidar; expand or cap speed on slow camera |
| **Slowdown start distance** | `d_slow` | **1.40 m** *(0.6 + 0.8 m)* | Gives smooth deceleration into your `0.6–1.2 m` steer window |
| **Assumed coast decel** | `a_coast` | **1.3 m/s²** *(conservative)* | Slightly lower than expected sand coast decel for safety margin |
| **Effective latency** | `tau_lat` | **0.15 s** (lidar) / **0.50 s** (cam) | Automatically scales $v_{\text{safe}}(d)$ when falling back to 2–5 Hz camera |
| **Accel ramp up** | `r_up` | **180 us/s** | ~0.6 s from `u_creep` to `178 us`; prevents sand trenching & gear shock |
| **Normal decel ramp down** | `r_down` | **400 us/s** | Brisk slowdown without drivetrain jerk; **bypassed (`0` delay) on stop** |
| **Turn slowdown** | `theta_pivot`, `s_turn_min` | **50°** (hyst. 30°), **0.40** | Scales forward speed down to 40% before entering spot pivot at 50° |
| **Low-confidence cap** | `rho_bad` / `v_cam_cap` / `v_blind_cap` | **10% fwd valid** / **0.60 m/s** / **0.30 m/s** | Cap to `0.60 m/s` on camera-only; creep at `0.30 m/s` if both degraded (stop past `1.0 s`) |
| **Tilt / vibration scale** | `tilt_warn..max` / `vib_min_scale` | **10°..22°** / **0.50** | Protects against crater tip-over and sensor pitch-blindness |
| **Stuck thresholds** | `T_stuck_turn` / `w_min` | **1.5 s** / **0.08 rad/s** | Flags wedged pivot if `236 us` turn yields near-zero IMU yaw rate |

---

### 6.3 Step-by-Step Safe Testing Protocol

1. **Step 1 — Wheels-off-ground bench test:**
   Prop the chassis on blocks. Verify PWM polarity (`1500 - offset`), confirm fixed-rate `25–50 Hz` publishing never trips the `0.5 s` watchdog, verify `r_up`/`r_down` ramp smoothness, and verify **instant `1500 us` output** when injecting a synthetic `< 0.60 m` obstacle.
2. **Step 2 — Shaded wall-approach & coast calibration:**
   On flat ground in shade (high lidar valid ratio), drive toward a soft cardboard box/foam wall at `120, 150, 178 us` and trigger a hard stop at `2.0 m` while logging `LaserScan` + PWM. Extract exact $v(u_{\text{off}})$, $\tau_{\text{lat}}$, and $a_{\text{coast}}$.
3. **Step 3 — Sand LUT & `u_creep` measurement:**
   On the actual sand arena, measure `u_creep` (lowest sustained roll), `u_break` (start from stop), and timed `4 m` runs at `u_creep`, `120`, `150`, `178 us` to populate `np.interp`.
4. **Step 4 — Proximity & turn scaling on sand (tethered / E-stop in hand):**
   Enable proximity + turn scaling + slew limiter against single boulders/cones. Verify smooth deceleration starting at `1.4 m`, clean `50°/30°` pivot transition without trenching, and stopping well clear of `0.60 m` at full cruise.
5. **Step 5 — Fault-injection & sunlight validation:**
   Test in direct sunlight while logging forward $\rho_{\text{lidar}}$:
   - Mask/unplug lidar briefly to verify immediate latency switch ($\tau_{\text{lat}} \to 0.5\text{ s}$) and `v_cam_cap` engagement.
   - Mask both lidar and camera to verify `0.30 m/s` creep followed by full stop at `1.0 s` blind timeout.
   - Manually restrain a pivot on sand for `1.5 s` to verify IMU yaw-rate stuck detection triggers cleanly.
