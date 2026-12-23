## 1. Diagnosis — high confidence

**Your primary failure is catastrophic lidar odometry divergence.** The reactive navigation is probably behaving correctly given a corrupted pose.

At 0.45 m/s and 12.5 Hz, maximum nominal translation is **3.6 cm per scan**. You measured 1.2 m jumps, 157° heading jumps and 7.6× distance inflation. That's decisive.

Contributing factors:

- Sparse, distant returns and insufficient geometric constraints for PL-ICP.
- Rocks entering/leaving the scan plane as the chassis pitches on sand.
- Scan distortion during skid turns.
- Filters potentially removing genuine isolated rock returns.
- The room's 70° disagreement suggests an existing problem even indoors.

Check timestamps, yaw signs, angle wrapping, lidar mounting transform and gyro drift independently. Accurate closed-loop turns don't guarantee accurate cumulative gyro heading.

## 2. Ranked fixes

| Rank | Fix | Recommendation |
|---|---|---|
| **1** | **(a) Gyro + calibrated ESC** | Implement immediately. Remove yalio entirely from route control. |
| **2** | **(b) Gyro-fixed translation matching** | Best software upgrade. Accept only geometrically credible corrections. |
| **3** | **(e) Downward optical flow** | Best hardware candidate for measuring actual ground travel. Test sand texture, illumination and height compensation. |
| **4** | **(e) Wheel encoders** | Improve motor-speed estimation and detect wheel stoppage, but cannot measure wheel slip directly. |
| **5** | **(c) Constrained ICP/EKF** | Useful infrastructure. Initial guesses alone won't prevent divergence. |
| **6** | **(d) Submap SLAM** | More complexity without guaranteed observability. KISS-ICP targets 3D clouds. |

For #1, calibrate each operating throttle on sand over repeated measured runs. Integrate distance using midpoint gyro heading. Suppress commanded translation during pivot turns.

References: [yalio](https://github.com/Myzhar/yalio-ros2), [robot_localization rejection gates](https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/state_estimation_nodes.rst), [KISS-ICP](https://github.com/PRBonn/kiss-icp), [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox).

## 3. Starting gates

These are proposed tuning values, not validated thresholds. Replay your bags before deployment.

| Test | Acceptance |
|---|---|
| Translation magnitude | ≤ 0.60 × Δt + 0.015 m |
| Translation prediction error | ≤ 0.025 m + 0.5 × predicted distance |
| Matched inliers | ≥ 25 and ≥ 40% |
| Median point-to-line residual | ≤ 4 cm |
| Translation Hessian eigenvalue ratio, min/max | ≥ 0.05 |
| Turning rate | Disable translation matching above 25°/s |
| Gyro age | Stop route if > 200 ms |

Timestamp-interpolate gyro yaw. Reject failed matches completely; use pulse prediction instead. Exclude arena walls **before matching**, including submaps.

**Slip/stall:** Over one second of straight driving, flag suspected stall if commanded travel exceeds 20 cm but independently trusted lidar displacement is below 5 cm. Stop and reassess. Without reliable environmental observations, slip is fundamentally unobservable from throttle and yaw alone.

## 4. Lidar settings

- Keep Sensitivity initially. Test **10 Hz** versus 12.5 Hz. A2M8 supports 8,000 samples/s, giving approximately 800 versus 640 samples/revolution. [SLAMTEC specifications](https://www.slamtec.com/en/lidar/a2spec)
- Start matching at 0.30–5 m, extend to 6 m if useful.
- Retain body filtering. Replay with speckle and shadow filters individually disabled.
- Test direct sunlight separately. Don't assume sensitivity mode compensates for sunlight.
- Horizontal lidar cannot reliably detect negative obstacles such as craters.

## 5. Obstacle memory

Use a **rolling robot-centric buffer**, compensated by gyro rotation and predicted translation. Retain points for 0.5–0.8 seconds, maximum 1 second. Clear contradicted points using valid free-space rays. Missing returns aren't evidence of clearance.

## 6. What fails next?

With #1 alone, expect **gradual waypoint error instead of violent oscillation**. A 20% distance error means 1.4 m error over 7 m. A 5° heading error adds 61 cm lateral error.

Add avoidance-state hysteresis, a 0.5 m initial waypoint tolerance and a 0.5-second clear-path requirement before resuming goal pursuit. Prioritize independent ground-speed measurement next.
