# Return-to-Start Position Error Reduction Plan (No-Walls Rule)

## Goal Description
Reduce the accumulated **~25 cm return-to-start position error** (over a ~23.7 m, 100 s run) on a 4-wheel skid-steer rover (`0.85 × 0.48 m`, no wheel encoders, Raspberry Pi 5 + ROS 2 Jazzy, RPLIDAR A2M8 @ 13 Hz, `yalio` PL-ICP odometry + STM32 MPU6050 gyro) **without using arena walls or fiducial markers**.

---

## 1. No-Walls Rule Compliance: Obstacle-Only Scan Filtering
Any lidar-based localization method (start-scan matching, keyframe re-localization, or pose-graph loop closure) is **only allowed** under the no-walls rule if arena boundary walls are excluded from matching.

* **How to enforce it:**
  1. **Range / ROI Masking:** Since the start pose is known by placement, maintain a rough dead-reckoned/odometry pose `(x, y, yaw)` in the arena frame. Reject any lidar return whose projected `(x_arena, y_arena)` falls within a safety margin (e.g., `0.35 m`) of the known arena perimeter.
  2. **Max-Range Clamping:** Clamp `max_laser_range` (e.g., `3.5–4.5 m`) so far-field walls are ignored when operating near the center.
  3. **Minimum-Feature Guard:** If fewer than `N_min` (e.g., `15–20`) obstacle points remain after wall masking, skip scan-matching correction and fall back to odometry + gyro.

---

## 2. Evaluation of Approaches (Pi 5 Robustness & No-Walls Compliance)

### A. Pivot-Centre Offset Compensation (Root-Cause Fix)
* **What it is:** Your rover's turn-on-the-spot shifts the measured `yalio` position by **~35 cm** because the rover's Instantaneous Center of Rotation (ICR) on sand does not coincide with `base_link` / lidar origin.
* **Why it matters:** Every 90° or 180° turn injects a deterministic translation bias into `yalio` that compounds with heading drift. Modelling the longitudinal/lateral ICR offset $(x_{\text{ICR}}, y_{\text{ICR}})$ in TF / odometry (`base_link` → `pivot_frame` → `laser_frame`) or subtracting $\Delta \mathbf{p} = (\mathbf{I} - \mathbf{R}(\Delta \theta))\mathbf{r}_{\text{ICR}}$ during turn-by-angle maneuvers eliminates this ~35 cm jump at the source ([skid-steer ICR modeling](https://joydeepb.com/), [skid-steer kinematics](https://fictionlab.pl/)).
* **No-walls compliant?** **Yes** (purely kinematic/geometric, uses no wall features).
* **Pi 5 robustness:** **Very High** (zero extra CPU load; pure SE(2) rigid transform).

### B. Start-Scan Snapshot + Local ICP Alignment on Return
* **What it is:** At $T_0$ (start pose), capture and store the wall-masked `sensor_msgs/LaserScan` as `start_scan` (converted to 2D points via `laser_geometry`). When the rover's estimated pose returns within `~0.6–1.0 m` of `(0, 0)` (and after final heading alignment), run a fast 2D ICP / PL-ICP (e.g., `libpointmatcher`, PCL ICP, or `yalio`'s underlying PL-ICP) between `live_scan` (wall-masked) and `start_scan` to compute $(\Delta x, \Delta y, \Delta \theta)$ ([ROS 2 scan-to-scan relocalization](https://nav2.org/)).
* **No-walls compliant?** **Yes**, provided `start_scan` and `live_scan` are both wall-masked so only nearby rocks/boxes are matched.
* **Pi 5 robustness:** **High** if at least 1–2 obstacles are visible near the start; **Low** if the start zone has zero interior obstacles within lidar range. Single-shot CPU cost is negligible (<10 ms on Pi 5).

### C. Keyframe / Obstacle-Landmark Re-localization on the Retrace Path
* **What it is:** On the outbound leg, save a lightweight keyframe `(pose_odom, wall_masked_scan)` every `~1.0–1.5 m` or `30°` turn. On the return retrace, when within `0.8 m` of an outbound keyframe, match the live wall-masked scan against that keyframe to correct lateral/longitudinal drift *before* reaching the start.
* **No-walls compliant?** **Yes** (wall-masked).
* **Pi 5 robustness:** **Medium-High**. More resilient than B alone if the start area itself is sparse, because it uses obstacles seen anywhere along the path. Requires careful outlier rejection (e.g., RANSAC / max-correspondence distance `0.25 m`) so moving/shifted sand or partial occlusion doesn't pull the pose.

### D. Pose-Graph Loop Closure (`slam_toolbox` / Small Pose Graph)
* **What it is:** Run `slam_toolbox` in async/localization mode or a small Ceres/GTSAM 2D pose graph with wall-masked scans ([slam_toolbox localization](https://docs.ros.org/)).
* **No-walls compliant?** **Yes**, *only* if you feed it a wall-masked `/scan_obstacles` topic.
* **Pi 5 robustness:** **Medium**. `slam_toolbox` runs well on Pi 5, **but** in a sparse lunar arena with few obstacles and no walls, scan-to-map matching frequently degenerates (under-constrained in 1 or 2 axes), which can cause sudden pose jumps if covariance isn't tightly gated.

---

## 3. Gain vs. Effort Ranking

| Rank | Approach | Expected Error Reduction | Effort | Pi 5 Robustness | No-Walls Safe? |
| :--- | :--- | :--- | :--- | :--- | :--- |
| **1** | **Pivot-Centre (ICR) Offset Compensation** | **High** (eliminates ~35 cm turn shift) | **Low** (1–2h: measure offset, update TF / turn compensation) | **Very High** | **Yes** |
| **2** | **Start-Scan Snapshot + Local ICP on Return** | **High** (snaps final 25 cm → <5 cm if obstacles visible) | **Low-Medium** (2–4h: one ROS 2 node, wall-mask + ICP) | **High** (needs ≥1–2 obstacles near start) | **Yes** (with wall mask) |
| **3** | **Outbound Keyframe Re-localization on Retrace** | **Medium-High** (bounds drift along whole return) | **Medium** (4–8h: keyframe buffer + gated ICP) | **Medium-High** | **Yes** (with wall mask) |
| **4** | **Pose-Graph Loop Closure (`slam_toolbox`)** | **Medium** (overkill for 24 m; risks degeneracy without walls) | **High** (tuning Ceres/loop-closure thresholds for sparse obstacles) | **Medium** | **Yes** (only with wall mask) |

> [!TIP]
> **Recommended Combination:** Implement **Rank 1 (Pivot-Centre Offset)** + **Rank 2 (Start-Scan Snapshot + Local ICP)** first. Together they address both the root cause of turn-induced position jumps and the final return-to-start residual error with minimal complexity and high Pi 5 reliability.

---

## 4. Proposed Architecture

```mermaid
flowchart LR
    A["/scan (13 Hz)"] --> B["Wall-Mask Filter Node\n(removes arena perimeter)"]
    B --> C["/scan_obstacles"]
    C --> D["yalio PL-ICP\n+ Pivot/ICR Compensation"]
    C --> E["Start-Keyframe Relocalizer\n(captures T0, aligns on return)"]
    D --> F["Route Planner\n(final approach correction)"]
    E --> F
```

### Proposed Changes

#### 1. Pivot-Centre (ICR) Compensation
* **Calibration:** Command 3× 360° (or 4× 90°) turns on the arena sand while logging `yalio` `(x, y, yaw)`. Fit the effective pivot offset `(x_icr, y_icr)` in `base_link`.
* **Integration:** Update the static TF `base_link` → `laser_frame` (or apply the rigid-body turn compensation in your odometry/route node) so `yalio` reports motion about the true pivot center.

#### 2. Wall-Mask Filter + Start-Scan Relocalizer Node (`start_reloc_node`)
* **[NEW] `start_reloc_node` (Python/C++ ROS 2 Jazzy node):**
  * Subscribes to `/scan` and `/odom` (or `tf2` `odom` → `base_link`).
  * **Wall Mask:** Transforms each scan point into arena frame using current pose; drops points outside `[x_min + 0.35, x_max - 0.35] × [y_min + 0.35, y_max - 0.35]`.
  * **At $T_0$:** Stores `start_cloud` (wall-masked).
  * **On Return (when `dist_to_start < 0.8 m`):** Runs 2D ICP (`max_correspondence_distance = 0.25 m`, `min_points = 15`) between `live_cloud` and `start_cloud`. If fitness score passes threshold, publishes `/start_correction` (`dx, dy, dyaw`) to the route planner for the final 50 cm approach.

---

## 5. Verification Plan

### Automated / Offline Bag Verification
1. Record a rosbag2 (`/scan`, `/odom`, `/tf`, `/cmd_vel`) of the 23.7 m run.
2. Run `start_reloc_node` offline against the bag; verify wall-masked point count ≥ 15 near start and confirm ICP converges to `< 5 cm` residual against ground-truth start tape/marker.

### Manual Arena Verification
1. **Pivot Test:** Execute 4× 90° turns in place on sand; verify `yalio` position drift drops from ~35 cm to `< 5 cm`.
2. **Full 23.7 m Run:** Run the 5.8 m → 90° → 4 m → retrace course; measure final physical distance from start marker (target: `< 8 cm`, down from `25 cm`).
