# Waypoint Speed & Smoothness Plan (0.2–0.6 m/s, 13 Hz Lidar, STM32 Turn-by-Angle)

## Goal Description
Increase average transit speed and motion smoothness on a 0.85 × 0.48 m skid-steer rover (no wheel encoders, 13 Hz RPLIDAR A2M8 + `yalio` PL-ICP odometry, STM32 MPU6050 gyro PID) without degrading waypoint accuracy, while explicitly working around:
1. Unreliable small yaw-rate tracking on the STM32 ($\omega_{\text{cmd}} = 0.15\text{ rad/s}$ yielding $0.29$ to $-0.04\text{ rad/s}$).
2. ~35 cm measured position shift during spot-turns (pivot center $\neq$ `base_link` / lidar origin).
3. 5–8 cm arrival overshoot.
4. Skid-steer lateral/longitudinal slip on sand.

---

## 1. Arrival Speed Profile & Stopping-Distance Model

### Why Overshoot Happens (5–8 cm)
At $v = 0.5\text{–}0.6\text{ m/s}$ with a 13 Hz lidar ($\Delta t = 76.9\text{ ms}$), one scan-matching cycle covers $3.8\text{–}4.6\text{ cm}$. Combined with ESC/motor-loop latency ($\sim 50\text{–}100\text{ ms}$), a step-stop at the arrival radius guaranteedly overshoots by $5\text{–}8\text{ cm}$ ([FusyBots](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGqeTe8JT307UbHwBBuDA1GJ3AQYVnuryUyvSVfXGJzT8iyy83BgUEpYK1BX5ZtY0SkYlPYR8EVtRKh0rsVzcZBLNJSNHasnEn4YpL93lsNLa1rAAs63aI5kzhf_SPGneqaciB3C3VvIufrqrtbcSJjiOBEyCo4j4K6AwVzRU8kqUDhVvarO4xBWGStO3oGAdPprjSqJkU9CQ==), [Medium](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFWuYTxnI4px0olEznrVpAw3JHqzi05ZqeCd9svOOwkPRtnI2cK8Si6ghE55cT5DUZV21PyubmT4NIYdUduESj7NQXPsnzTVEgn0e0ItdM_l7nvGrNEntaSuMhZb9g7a5Qe1Zv2HxAwZaMmmdki0TR-XYJXVqKefF-uxw92FDSVhQgSnw8=)).

### Concrete Deceleration Model
Use a **distance-based trapezoidal/square-root braking profile** evaluated at each 13 Hz `yalio` update:

$$d_{\text{brake}}(v) = \frac{v^2}{2\,d_{\text{eff}}} + v\,\tau_{\text{lat}}$$

- **Effective deceleration ($d_{\text{eff}}$):** Set $d_{\text{eff}} = 0.45\text{ m/s}^2$ (conservatively below physical sand braking so minor slip does not cause overshoot).
- **System latency ($\tau_{\text{lat}}$):** $\tau_{\text{lat}} \approx 0.12\text{ s}$ (1 lidar period $0.077\text{ s}$ + serial/ESC lag $\sim 0.04\text{ s}$).
- **Stopping distance numbers:**
  - At $v = 0.6\text{ m/s}$: $d_{\text{brake}} = \frac{0.36}{0.90} + 0.6 \times 0.12 = 0.40 + 0.072 = \mathbf{0.47\text{ m}}$.
  - At $v = 0.4\text{ m/s}$: $d_{\text{brake}} = \frac{0.16}{0.90} + 0.4 \times 0.12 = 0.18 + 0.048 = \mathbf{0.23\text{ m}}$.
  - At $v = 0.2\text{ m/s}$: $d_{\text{brake}} = \frac{0.04}{0.90} + 0.2 \times 0.12 = 0.044 + 0.024 = \mathbf{0.07\text{ m}}$.

**Control law inside $d_{\text{rem}} \le d_{\text{brake}}$:**
$$v_{\text{cmd}} = \max\!\left(v_{\text{creep}},\ \sqrt{2\,d_{\text{eff}}\,\max(0,\,d_{\text{rem}} - v_{\text{curr}}\tau_{\text{lat}})}\right)$$
- **$v_{\text{creep}} = 0.12\text{–}0.15\text{ m/s}$** for the final $0.08\text{ m}$, then command $v = 0$ at $d_{\text{rem}} \le r_{\text{goal}} = 0.03\text{ m}$.
- **Expected result:** Eliminates the $5\text{–}8\text{ cm}$ overshoot while keeping cruise speed at $0.5\text{–}0.6\text{ m/s}$ until $0.47\text{ m}$ before the waypoint.

---

## 2. Corner Blending & Choosing Pivot vs. Arc Turns

### Why Replace Spot-Turns Where Possible
1. **35 cm position shift:** Spot-turns rotate about the rover's true Instantaneous Center of Rotation (ICR), which is offset from `base_link` / lidar origin on sand, causing `yalio` to see a ~35 cm translation.
2. **Sand slip & energy:** Point turns drag all 4 wheels laterally, maximizing soil shear, sinkage, and odometry drift ([Semantic Scholar](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEzYiTIolAHBNxT0VH-1LtYQJb27sujKIWFTLUvez1-bpNlxcoBLR2xEEwoDwTMVcBwGnVufHmY8LgiF4b_dh2cUFR64T7QVHaOa8GBLAYoIDURczPhNywA83oeglkjKXoxbMYVeDI2ZyI_lTjveMOJEDNYPoSoIxykJ7KZrLDUWbPPHvBg37H5LkbwQgOBH22hhRGKweECyMC5WgiFacDiCDsMMY_0IcVGuzciosc27AuGDVF9sE2wQv8e7v80Bg==), [CMU](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFjz9YROIr3M0Ws8VJwSR4RgUmOTS12fwRn2ljFusZ6liCbCOXh8oiNLH0sKYTAhDz4xBqpGJP2njQpZLt4j2Qs8rnoF2xD_dcJeJgaAR2J4m0ec3rexM7iP7ISpZzf_SyvrKt8df4CVHVffsoekTQ_EAySZ-FTwgH-BfWIoYFTcRgZ2zE5PQeCVQdHC4DgZtWjrW8xF78TJLJYhE5NUO5nHJ8jW-v0xw==)).

### Working Around the STM32 Small-Yaw-Rate Deadband
Because the STM32 fails at small continuous $\omega_{\text{cmd}}$ (e.g. $0.15\text{ rad/s}$), **do not use continuous low-$\omega$ Pure Pursuit**. Instead:
- **Use STM32 heading-hold ($\omega_{\text{cmd}} = 0$) on straights.**
- **For heading corrections $\Delta\psi$:** Only trigger an STM32 `turn-by-angle` when $|\Delta\psi| > 4^\circ\text{–}5^\circ$ (or use a higher $\omega \ge 0.35\text{ rad/s}$ where the gyro PID tracks reliably).
- **For corner blending (arc turns):** Command a **fixed-curvature arc** with $v = 0.25\text{–}0.30\text{ m/s}$ and $\omega \ge 0.35\text{–}0.45\text{ rad/s}$ (radius $R = v/\omega \approx 0.55\text{–}0.85\text{ m}$), or execute a **multi-step chorded arc** using `turn-by-angle` + short forward burst if the STM32 cannot hold $v > 0, \omega \ge 0.35\text{ rad/s}$ simultaneously.

### Decision Rule: Arc Turn vs. Pivot (Point Turn)
| Corner Angle $\|\Delta\psi\|$ | Clearance Around Waypoint | Action |
| :--- | :--- | :--- |
| **$\le 20^\circ$** | Any | **No stop:** Trigger `turn-by-angle` at $d_{\text{rem}} \approx 0.3\text{ m}$ while decelerating to $0.25\text{ m/s}$, or blend with $\omega \ge 0.35\text{ rad/s}$. |
| **$20^\circ\text{–}75^\circ$** | $\ge 0.8\text{ m}$ inside corner | **Arc Turn (Corner Blend):** Start turn at blend radius $R_{\text{blend}} = 0.6\text{ m}$ before waypoint; maintain $v = 0.25\text{–}0.30\text{ m/s}$, $\omega = 0.42\text{–}0.50\text{ rad/s}$. |
| **$> 75^\circ$** (e.g., $90^\circ$ or $180^\circ$ retrace) | Tight / exact waypoint required | **Stop + Pivot (`turn-by-angle`):** Decelerate to $0$ using Section 1, execute STM32 `turn-by-angle`, then **apply lidar-offset correction** (or re-zero position shift) before accelerating. |

---

## 3. Mitigating Skid-Steer Slip on Sand

1. **ICR Shift & Effective Track Width:** On sand, lateral scrub shrinks the effective track width $B_{\text{eff}} < B$ and shifts the ICR longitudinally ([FictionLab](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFPUrJx_Gmca28jJZSCPdAX6OhwDrPFHs9M0Pe_2_wfyFIKoQZRXoOYQqF78iRGlslAS8_mXjLH4Qd1f00GEjNI63YwK5EYIqSRu7m9p0dgDMR0ZpKUVxwXosv6ZBTMkUG2D10uS9scwyFPzWHmIg4tvMBqAWBUsC8sFDexZ7E0ylBc2UCPtk8t7oXsvJacrlvROLki06A2A_NAB-NOgjhPpkr_gQmgbkPNeQ==), [VagoStudio](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGvpZ1PVR6pOgOkOHlw-ACHs_3fzQYAm7puDLjUkVFdVjahRBJyl8Ua777D00697BY6R1rJOHjUAvTVoOrBjXYzURrS4cqQWLEFQKdESwL5CJccnXDGr_tFFZCkNw7mtic3BnEqNQtArf9J3EKlSI2-X93l0stbppopkLw9)).
   - **Action:** Because the STM32 closes the turn loop on the **MPU6050 gyro** (`turn-by-angle`), heading accuracy is already decoupled from sand slip. Do **not** rely on open-loop wheel-speed ratios for heading.
2. **Smooth Acceleration Ramps:** Cap linear acceleration at $a_{\max} = 0.35\text{–}0.45\text{ m/s}^2$ on sand. Sudden torque spikes cause wheel spin/sinkage ("bulldozing"), which degrades `yalio` scan-matching continuity.
3. **13 Hz Lidar Scan-Matching Margin:** At $v = 0.6\text{ m/s}$ and $\omega = 0.5\text{ rad/s}$, inter-scan motion is $4.6\text{ cm}$ and $2.2^\circ$—well within `yalio` PL-ICP convergence basin. Avoid $\omega > 1.0\text{ rad/s}$ during spot-turns so inter-scan rotation stays $< 4.4^\circ$.

---

## Verification Plan
1. **Bench / Flat-Floor Test:** Verify $d_{\text{brake}}$ at $0.6\text{ m/s}$ stops within $\pm 2\text{ cm}$ of target waypoint (eliminating the $5\text{–}8\text{ cm}$ overshoot).
2. **Sand-Pit Corner Test:** Compare $90^\circ$ stop-pivot-go vs. $R = 0.6\text{ m}$ arc turn ($v = 0.28\text{ m/s}, \omega = 0.47\text{ rad/s}$) on sand; measure total run time and `yalio` position shift.
3. **Full 23.7 m Retrace Run:** Target $\le 65\text{–}75\text{ s}$ (down from $100\text{ s}$) with $\le 15\text{ cm}$ return error.
