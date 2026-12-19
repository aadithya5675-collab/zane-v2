Your rover’s behavior—reliable heading hold, poor tracking of small yaw-rate commands (`0.15 rad/s` yielding `0.29` or `-0.04 rad/s`), and ~35 cm ICR shift during spot turns—is textbook for a **4-wheel skid-steer platform on loose sand** without wheel encoders.

Below is a comparison of the three approaches, followed by a concrete recommended scheme and initial gains for your **0.85 × 0.48 m, 0.2–0.45 m/s** rover.

---

### 1. Why Small Yaw Rates Fail (and Why Heading-Hold Works)

On sand, a skid-steer rover must shear the soil to initiate a turn. Breaking static friction ("stiction") requires a minimum differential torque; once the sand shears, resistive torque drops abruptly.
* **Small commanded yaw rates** sit inside the **stiction/deadband region** or just on its edge: the PID either fails to overcome sand resistance (`-0.04 rad/s`) or winds up its integrator until the sand gives way and the rover snaps past the target (`0.29 rad/s`).
* **Heading hold works** because it integrates the gyro angle on the STM32 and applies a restoring torque proportional to *angle error* ($\Delta\psi$), naturally building enough differential drive to break stiction when drift accumulates, then settling back to zero differential once aligned.

---

### 2. Comparison of Approaches

#### A. Sending Small Heading-Setpoint Steps (LOS / iLOS Guidance → Heading Hold)
* **How it works:** The Pi 5 computes a desired heading $\theta_d$ from the straight-line segment $(x_1,y_1)\to(x_2,y_2)$ using **Line-of-Sight (LOS)** or **Integral LOS (iLOS)** guidance based on cross-track error $e$, and sends **heading-setpoint updates** (or `turn-by-angle` / target-heading) to the STM32’s working heading-hold loop.
* **Pros:**
  * Leverages the exact primitive your STM32 already does well (heading hold).
  * Completely bypasses the uncalibrated low-yaw-rate deadband on the Pi 5 side.
  * Naturally rejects sand-induced lateral drift/asymmetry when using iLOS.
* **Cons:**
  * If you send discrete `turn-by-angle` commands too frequently, you can trigger repeated stiction-breakout jerks; best done as a **continuous target-heading setpoint** (or rate-limited steps $\ge 1\text{--}2^\circ$ with hysteresis).

#### B. Pure Pursuit / Stanley / CTE Line-Following (Commanding $\omega$)
* **Pure Pursuit (e.g., Nav2 `RegulatedPurePursuitController`)**: Computes curvature $\kappa = 2 y_{local} / L_d^2$ to a lookahead point at distance $L_d$, outputting $\omega = v \cdot \kappa$.
* **Stanley**: Computes steering from heading error $\psi_e$ plus $\arctan(k \cdot e / v)$, mapped to $\omega$.
* **Why they struggle *as-is* on your current STM32:** Both output **small continuous $\omega$** (often `0.02–0.15 rad/s` on straightaways). Because your STM32 tracks small $\omega$ poorly, the rover will either ignore gentle corrections until $e$ grows large, or over-rotate.
* **When they work:** Only if paired with a fixed minimum effective $\omega$ (bang-coast / pulse-steering) *or* if you convert their output into a **desired heading $\theta_d$** for the STM32’s heading-hold loop.

#### C. Yaw-Rate PID Tuning on Sand (Feedforward, Anti-Windup, Deadband, Min Effective Rate)
* **Feedforward ($K_{ff}$):** Maps $\dot{\psi}_{des}$ directly to a baseline differential motor command scaled by a sand slip factor $(1 + \alpha_{slip})$ so feedback only handles residuals.
* **Anti-Windup:** Strict integral clamping + conditional integration (freeze $I$ when motors saturate or yaw-rate error is large) prevents the violent overshoot you saw (`0.29 rad/s` after stalling).
* **Deadband & Min Effective Rate:** Measure the minimum differential command that actually breaks sand stiction. Any $\omega$ below $\omega_{min}$ (typically `0.20–0.30 rad/s` on sand for a 0.48 m track width) cannot be tracked smoothly in steady state.
* **Verdict:** Worth tuning on the STM32 *eventually* if you want smooth arcs, but **not** the fastest path to accurate straight-line waypoint following—especially without wheel encoders.

---

### 3. Concrete Recommended Scheme: **iLOS Guidance + Heading-Hold STM32**

Keep your STM32 in **heading-hold mode** for straight legs, and let the Pi 5 (at **13–20 Hz**, synced to yalio/odom) compute a **desired heading $\theta_d$** using **Integral Line-of-Sight (iLOS)** guidance:

1. **Path Angle & Cross-Track Error ($e$):**
   For segment $A(x_1, y_1) \to B(x_2, y_2)$:
   $$\psi_p = \text{atan2}(y_2 - y_1, x_2 - x_1)$$
   $$e = -(x - x_1)\sin\psi_p + (y - y_1)\cos\psi_p$$
2. **iLOS Desired Heading ($\theta_d$):**
   $$\theta_d = \psi_p - \arctan\left(\frac{e + \sigma}{\Delta}\right), \quad \dot{\sigma} = \frac{\Delta \cdot e}{\Delta^2 + (e + \sigma)^2} \cdot \gamma$$
   *(Clamp $|\sigma| \le \sigma_{max}$ to prevent windup during obstacle avoidance.)*
3. **Sending Setpoints to STM32 (Avoiding Chatter):**
   * **Best:** Add a simple `set_target_heading(theta_d)` message to the STM32 so its heading-hold PID tracks $\theta_d$ smoothly.
   * **If you can only use existing `turn-by-angle`:** Only issue a correction when $|\theta_d - \theta_{current}| > 2.0^\circ$, with a minimum cooldown of `0.5 s` between steps.
4. **Arrival & Overshoot Fix (5–8 cm):**
   * Ramp linear speed down from `0.40 m/s` to `0.15 m/s` when within `0.40 m` of the waypoint, and stop when **along-track distance** to $B$ crosses $\le 0.03\text{ m}$ (line-crossing check) rather than a radial circle alone.

#### Recommended Initial Gains (0.85 × 0.48 m rover, 0.2–0.45 m/s)
| Parameter | Recommended Value | Notes |
| :--- | :--- | :--- |
| **Lookahead distance ($\Delta$)** | `0.80 – 1.00 m` | ~1× rover length; smaller (`<0.5 m`) causes oscillation on sand. |
| **iLOS integral gain ($\gamma$)** | `0.05 – 0.10 s⁻¹` | Eliminates steady-state lateral drift; clamp $\|\sigma\| \le 0.25\text{ m}$. |
| **Heading-hold $K_p$ (STM32)** | `1.5 – 2.5 (rad/s)/rad` | Tune until step response settles in `<1 s` without overshoot. |
| **Heading-hold $K_d$ (STM32)** | `0.05 – 0.15` (with LPF) | Keep low; gyro vibration on sand amplifies $D$-noise. |
| **Heading-hold $K_i$ (STM32)** | `0.1 – 0.3` (clamped) | Clamp to `±0.2 rad/s` equivalent to prevent sand-stall windup. |
| **Heading deadband (STM32)** | `±0.8° – 1.2°` | Prevents motor twitching on granular shifts. |
| **Cruise / Approach speed** | `0.35 m/s` / `0.15 m/s` | Decelerate within `0.40 m` of waypoint to cut 5–8 cm overshoot. |

---

### Sources
1. **ROS 2 Nav2 Regulated Pure Pursuit (Skid-Steer / Diff-Drive):** [ros.org](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFoonWEbRcRAW8S1pUqiTmJ68Zl_4guBFwjDTxH-_sLoooMpcoTxZlW8aAssrituvjvHFUpPlKDjgeBiCFNafMWsZVeWKsmGPwtIzdR_sLIFh1f0URcrpBF0_mV2GaXEjSgynD3ZDibDpC1_tYYggEMWys9VPYRmAKwsrmv_cA7-aWwjiRmo6H00yJ3c0Ane5_6smYinKJsw3bq1bg=)
2. **Skid-Steer Yaw-Rate PID, Feedforward & Anti-Windup on Loose Terrain:** [ardupilot.org](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQErHT4ZEmLot-e44Se179vMpjwBIj0bggRrgfV_Po9XhH82JOISm_b4sPUtLFBsET5D6LVaZmBFHQSxbArmOsvt7_8jSqGQHgRTX0h15wlTvb4d-XZpMFkBIOIL1ONWHkDFhQIpHaJTvJNMSpi782Dsj7OJYsvU) | [polito.it](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE4bRE7vOyqn9OwRQwaR9fFxCOEC3ivep187bNax5jpAfODw5hkSK9yz1M_NhlikpJ7WLH1ymbXPihmnZM0V0SbDxH4vYwtuwsSImp1-RO5O0e_nLW66RXkuPmmX3NYzhhcPQcxxRAY1ao=)
3. **Line-of-Sight (LOS / iLOS) Guidance & Cross-Track Error with Heading Hold:** [ntnu.no](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGjjWV9JJc4qSzOhEz63nr45J2K6AHv4h08nBptOl40PuDAssWL0w-XWCp6JXJ4Dm376XF_5EdrrSneB4tgGtNYBfYp5_xsH7B_87CNwFa46fIdzFC4j-8nx21LjBfzzR64eml5a21tnzrAt1iXC1jmOsHdzriv1NBg1qeCugmlIYcsmGg=) | [frontiersin.org](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEWp4luwaJzm6YIzSDXyKhiHX5KqG85Ywvy1Fp6K6JDUbs2W6_G1Cg4tWDeeAqElOVIOQc21xfOQYWGKh9lNm6qPKA74-kLbAFe3jCC3uBZzMAdmoaXG7NL6NK4Hw_j7i4gL14rwQ4oWj8w1HtMgzbM2hYZAd2hON80Y3pCPq4vci_uSVx-3-QACmKdmx6fsgIxZYc=)
