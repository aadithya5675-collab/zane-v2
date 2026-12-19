There is no codebase in the current workspace, so I am presenting the heading-reduction plan directly below.

---

### 1. Why `yalio` (PL-ICP) and MPU6050 Gyro Drift Apart (~6.7° in 100 s)

1. **Gyro Bias & Thermal Drift (~0.05–0.07 °/s):**
   Over 100 s, a **6.7°** divergence corresponds to an average yaw-rate bias of **~0.067 °/s** (`0.00117 rad/s`). On an MPU6050, uncompensated zero-rate offset and self-heating / ambient temperature shifts easily produce 0.05–0.2 °/s of drift.
2. **Gyro Scale-Factor Error (~1%):**
   You noted `yalio` follows the gyro within ~1%, and the run included a 90° turn plus a 180° retrace turn (270°+ total rotation). A 1% scale-factor error on 270° of rotation adds **~2.7°** of heading error.
3. **PL-ICP Scan-Matching Drift in Sparse / Feature-Poor Arenas:**
   `yalio` computes frame-to-frame relative motion via Point-to-Line ICP at 13 Hz. In a lunar-style arena where walls are excluded/far and only boxes/rocks provide geometry, small per-scan rotational residuals accumulate (random walk), especially during fast on-the-spot turns where the 13 Hz RPLIDAR A2M8 scan experiences motion distortion and the rover pivots ~35 cm off `base_link` / lidar origin.

---

### 2. Ranked Plan: Reducing Heading Error (Gain vs. Effort)

#### Rank 1: Online Standstill Bias Estimation + Warm-Up (Highest Gain / Lowest Effort)
* **Why:** Eliminates the ~0.05–0.1 °/s thermal/static bias that causes most of the 100 s drift, without needing new hardware.
* **How (STM32 firmware):**
  * **Warm-up:** Allow 2–5 minutes after power-on for MPU6050 self-heating to stabilize before the run.
  * **Startup calibration:** Average 500–1,000 raw `gyro_z` samples while stationary on the start pad to set the initial `Offset_z`.
  * **Online standstill re-zeroing (ZUPT):** Whenever commanded linear and angular velocities are `0` for >0.5 s (e.g., during your 5 s hold or pre-turn pauses), update `Offset_z` with an exponential moving average (e.g., `alpha = 0.01`) of `gyro_z`, provided `|gyro_z - Offset_z| < 0.02 rad/s`.
  * **Optional thermal curve:** Read the MPU6050 internal temperature register (`0x41`/`0x42`, `T_C = TEMP_OUT / 340.0 + 36.53`) and fit a linear/quadratic `Bias_z(T)` if arena temperatures vary.

#### Rank 2: Fuse Gyro `vyaw` + `yalio` Pose in `robot_localization` (`ekf_node`) (High Gain / Moderate Effort)
* **Why:** `yalio` gives drift-free short-term translation and scan-anchored yaw when geometry is rich, while the MPU6050 gives smooth, high-rate `vyaw` during fast turns and sparse-feature stretches. Fusing them in `ekf_node` (ROS 2 Jazzy) prevents either sensor from dominating with its failure mode.
* **Key Rule:** **Do not** fuse absolute `yaw` from *both* the IMU and `yalio` simultaneously—that causes filter fighting/jumpiness. Fuse **angular velocity (`vyaw`) from the IMU** and **planar pose (`x, y, yaw`) from `yalio`** (with `two_d_mode: true`).
* **Concrete ROS 2 Jazzy `ekf.yaml`:**
  ```yaml
  ekf_filter_node:
    ros__parameters:
      frequency: 50.0
      sensor_timeout: 0.2
      two_d_mode: true
      publish_tf: true

      map_frame: map
      odom_frame: odom
      base_link_frame: base_link
      world_frame: odom

      # LiDAR Odometry (yalio) - fuse X, Y, Yaw
      odom0: /yalio/odom
      odom0_config: [true,  true,  false,
                     false, false, true,
                     false, false, false,
                     false, false, false,
                     false, false, false]
      odom0_queue_size: 5
      odom0_differential: false
      odom0_relative: false

      # IMU (MPU6050) - fuse ONLY angular velocity vyaw (not absolute yaw)
      imu0: /imu/data
      imu0_config: [false, false, false,
                    false, false, false,
                    false, false, false,
                    false, false, true,
                    false, false, false]
      imu0_queue_size: 10
      imu0_differential: false
      imu0_relative: false
  ```
* **Covariance Warning:** Never leave covariances as `0.0` in `/imu/data` or `/yalio/odom`—`robot_localization` treats `0.0` as infinitely trustworthy ($10^{-6}$).
  * Set `/imu/data` `angular_velocity_covariance[8]` (vyaw variance) to ~`1e-4` to `4e-4` `(rad/s)^2` (for ~0.01–0.02 rad/s noise).
  * If `yalio` outputs overly optimistic yaw covariance during turns, override it in `ekf.yaml` via `odom0_pose_covariance` (e.g., `0.05` m² for `x, y` and `0.03` rad² for `yaw`) or tune `process_noise_covariance` for `vyaw`.

#### Rank 3: Gyro Scale-Factor Calibration (Moderate Gain / Low Effort)
* **Why:** Removes the ~1% (~2.7° over 270° of turns) systematic error.
* **How:**
  * Place the rover on a flat surface, align a laser pointer or edge with a wall/tape mark, and command a precise **360°** (or **5 × 360°**) rotation.
  * Compare integrated gyro angle $\theta_{\text{gyro}}$ against true angle $\theta_{\text{true}}$:
    $$S_z = \frac{\theta_{\text{true}}}{\theta_{\text{gyro}}}$$
  * Apply `gyro_z_corrected = (gyro_z_raw - Offset_z) * S_z` in the STM32 firmware before PID/integration.

#### Rank 4: `yalio` Lifecycle & Turn-Distortion Mitigation (Moderate Gain / Moderate Effort)
* **Why:** At 13 Hz, a fast on-the-spot turn distorts the RPLIDAR A2M8 scan, degrading PL-ICP yaw accuracy.
* **How:**
  * Cap on-the-spot turn rate (e.g., `<= 0.5–0.7 rad/s`) so scan-to-scan rotation stays under ~3° at 13 Hz.
  * Ensure `yalio` is properly configured/activated as a ROS 2 lifecycle node and composed in a component container with the lidar driver to minimize IPC latency on the Raspberry Pi 5.

---

### 3. Summary Ranking

| Rank | Action | Expected Heading Gain | Effort | ROS 2 Jazzy Package / Component |
| :--- | :--- | :--- | :--- | :--- |
| **1** | MPU6050 warm-up + startup & standstill ZUPT bias | **High** (~3–5° / 100 s) | **Low** | STM32 firmware |
| **2** | `robot_localization` EKF (`yalio` `x,y,yaw` + IMU `vyaw`) | **High** (bounds drift & smooths turns) | **Medium** | `ros-jazzy-robot-localization` (`ekf_node`) |
| **3** | Gyro scale-factor calibration ($S_z$) | **Medium** (~2–3° / run) | **Low** | STM32 firmware |
| **4** | Turn-rate cap + `yalio` component composition | **Low–Medium** (cleaner PL-ICP) | **Medium** | `yalio-ros2` |

---

### Sources
* `yalio-ros2` (Myzhar) architecture, PL-ICP, lifecycle nodes & covariance: [myzhar.tech](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEDFYQrA_jfMwsZvT9paMzw7uZMBujomDKd8BhLVzRbp_YpGlNZnFPVnPEtWNnEQLArLLzpJYWD4fnEmLU9QlGR52i4WqfU2n1DTHOkCylLOjQs4-IQ68Bi), [github.com](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHngWs75iQtVtlNVJSEsHwZQ0kBh2hEniyRv4YnABZ042mlxRHTCxS0mpj6pYyrbhda6H65jqUW2wbEvJ-O8-UtsWae97GSwJFGWbBBQLZ28GlHT_DWpwj_KZB_B9UpkWOmXZksRwGqVkaUGeya4Q==)
* `robot_localization` EKF configuration, yaw fusion rules & zero-covariance pitfall: [nav2.org](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE9tbyFxeZFg-kGEv0qdyv39ugQBn1Wx7OCdi5Vp94V8ZM8xrkjOiir-ls5YdM1a25ZZat4UmesF17PbqGU4cpbva8o9b4e5PeHC2FEtdHyiCacTrqfpfGlZajcqKUOJ7uezzqrJbyiAiJkrNTtb0kV8nBgMys9XrEdiagKO5FG81-HdoBXAvSYSzl0P77yTmaVYhCXF0YoyHxaabvybdqpys995ofG6VhTew==), [ros.org (15-state EKF)](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFp2vMM4VjYs37HC_paj8VeemVadSgR0qsdNOwZxAIT993dIVHeqsvO966yRqeVzGjUwmP0KOORkoldXm6WweHmcEi6QBwp-okQ4iyAH7mKAJL5DB2fbuPA3qEqQzM7_gDd4hGnr9Mj5420BiTlJccvHJZy4w6jMNNp1OI=), [ros.org (covariances)](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQF2LM6N4F2ZtBf9h5La8nCOGlROjcVSXh7WJN_0GYosW7FniLbNdaNjcsCIw23Yua3iXmJfIN-1mdzR6PPVG_Gisxj7DzN42XJR9uvxTuXeqAKZ6LOmtdMHn-k_T5c=)
* MPU6050 gyro bias, thermal drift (`0x41`/`0x42`) & scale-factor calibration: [sparkfun.com](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGvoFIDyz3PMXeYhvTItZZXD8xKWG0ZvSS--lt-zWz_09o-9qasUA3sKMVh2AO24kIHswkxoVMsM2vS2vsjipILOvM5b_DRPitjzCwuqR6R7u-NbR825kTjQhjC-KHgHKXjzh0NfKP9EH26Bc8DMVBbKCLNMN691Am7yACCOcbglfI=), [embeddednerd.com](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGnKFIiseGOxY5pgX3Xq1pF-AHtG3rqAz--TZ-15iLsmkywc8WgnDmKqQO9BC2ZiBrNxjCISXmSkWebGxho4CWrQwD7OyJPpXs0aYBFFwy2EDtUWt930ARUp7n87XrmnHPuP4I6tiOWTj4=), [arduino.cc](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEOWdeSE4e0Ykqar-YQJ7n4X-ePWEzJEUBuMz80C9AyBFKmEW24bvfcjAqOMg49QuoL8sQ1z_qrZ8xm5FEHBojTXEVCMCPhqpYB4r9pu2FzsYEaXdVnFju73y017cpHKsnh1Wz3N6Il47VdUz1Ng7Xp8WVdKwRIB2_bZ0bJ2aosaw==)
