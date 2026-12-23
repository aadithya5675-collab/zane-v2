### 1. Root Cause
**Confirmed.** Unconstrained PL-ICP scan-to-scan (`yalio`) fails in the arena because 29–33% valid returns at 4–5 m median range without walls causes geometric degeneracy and false rock/crater correspondences, producing 157° heading jumps and 1.2 m position jumps (32.8 m vs 4.3 m).
**Two things you missed:**
1. **Pitch/roll on sand and craters:** A fixed horizontal 2D lidar tilts into/over sand and rocks, making returns flicker and creating false ground hits.
2. **Coupled memory corruption:** Storing obstacle memory in the jumping `yalio` frame rotates remembered obstacles around the rover, directly causing the goal-turn ↔ blocked-turn ↔ escape ping-pong.

---

### 2. Ranked Fixes (Smallest & Most Reliable First)
1. **(a) Gyro-only heading + sand-calibrated ESC pulses:** Smallest, zero-singularity fix. Your STM32 gyro already agrees within ~1°, which immediately eliminates the 157° heading explosions and stabilizes obstacle memory.
2. **(b) Gyro-locked, pulse-bounded translation-only scan matching:** Fix yaw to the STM32 gyro, solve only `(Δx, Δy)` via ICP/correlative matching bounded by the pulse prediction, and fall back to pulses when matches are weak.
3. **(c) `robot_localization` EKF** ([cra-ros-pkg/robot_localization](https://github.com/cra-ros-pkg/robot_localization)): Fuse STM32 yaw/yaw-rate + pulse `vx` + scan-odom `(x, y)` with Mahalanobis outlier rejection (`odom0_pose_rejection_threshold`).
4. **(d) Scan-to-submap** ([SteveMacenski/slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) or 2D-adapted [PRBonn/kiss-icp](https://github.com/PRBonn/kiss-icp)): Only viable *with* gyro prior; still drifts in featureless sand.
5. **(e) Hardware:** Add **downward optical flow** (e.g., PMW3901) rather than wheel encoders—encoders still misread during sand slip, whereas optical flow measures true ground motion.

---

### 3. Gates, Thresholds & Slip/Stall Detection
- **Scan-match accept gate:**
  - `|Δθ_icp - Δθ_gyro| < 4°` (if solving yaw)
  - `||Δp_icp|| <= 1.3 * v_pulse * dt + 0.05 m`
  - Inliers `>= 25` points (or `>= 40%` of valid rays) and residual RMSE `< 0.08 m`.
  - On reject: use `(v_pulse * dt, Δθ_gyro)`.
- **Slip/stall detection without encoders:** When scan-match is **high-confidence** (`inliers >= 30`, `RMSE < 0.05 m`), compare `||Δp_icp||` to `v_pulse * dt`. If `||Δp_icp|| < 0.3 * v_pulse * dt` for `> 0.5–1.0 s` while ESCs are commanded above deadband, flag **stall/dig-in** and trigger escape.

---

### 4. RPLIDAR A2M8 Settings (Sand & Sunlight)
- **Sunlight warning:** The A2M8 is triangulation-based and **not rated for direct sunlight** ([Slamtec A2](https://www.slamtec.com/en/Lidar/A2)); ambient IR swamps returns and can damage the sensor. Add a physical sun-shade hood if running outdoors.
- **Scan mode:** Use `Standard` or `Express` in [Slamtec/rplidar_ros](https://github.com/Slamtec/rplidar_ros) (A2M8 does not have the A3's *Sensitivity* mode).
- **Range & filters:** Cap max range at **5.5–6.0 m** (triangulation noise and sparse-ray errors blow up beyond 6 m). Keep body-box and speckle/median filters; **relax or disable** aggressive shadow filtering so sparse rock edges aren't stripped.

---

### 5. Obstacle Memory
- **Frame:** Store in the **gyro-stabilized odom frame** (yaw from STM32 gyro, XY from pulses or gated translation), never `yalio`.
- **Retention:** **2–4 s TTL** (or 1.5–2.0 m travel), clearing points ray-traced as free space by new scans.

---

### 6. What Fails Next If You Only Do #1 (Gyro + Pulses)?
- **Open-loop distance & lateral slip error:** Sand slip (often 10–40%, worse during skid-steer turns) and unmeasured lateral drift will cause the `(7,0) → (7,-5) → (0,0)` loop (~24 m) to miss waypoints by **0.5–2+ m**, and **stalls/dig-ins** will go undetected.
