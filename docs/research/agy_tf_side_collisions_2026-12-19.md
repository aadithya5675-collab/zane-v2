> **Geometry sanity check first:** Your body bounds `x ∈ [-0.52, +0.31]` give **0.83 m** length, vs **0.86 m** stated. If the missing 3 cm is at the rear bucket (`-0.55 m`), your rear-corner pivot radius jumps from `0.569 m` to **`0.596 m`**. Also, strip width = body width + 5 cm (`±0.255 m`) gives only **2.5 cm per side**—smaller than your lidar sweep distortion and potential yaw error.

---

### 1. TF, Timing & Filter Causes of Side / Rear-Corner Hits

| Issue | Why it causes side / rear-corner hits | Quantitative impact (your rover) | How to check |
|---|---|---|---|
| **Latest vs scan-stamped TF** | Because `base_link -> laser` is *static*, `lookupTransform(..., stamp)` and `latest` (`TimePointZero`) return the **same matrix**. The bug bites when: (a) transforming to/from a **dynamic** frame (`odom -> base_link` for deskew/memory), or (b) `latest` hides a delayed scan (stale data treated as current). Use `tf2_ros::MessageFilter` + `lookupTransform(target, source, msg.header.stamp)` for any dynamic frame ([ROS 2 Jazzy tf2 docs](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html)). | Every 100 ms of scan/TF lag during a pivot at `1.0 rad/s` shifts side obstacles by **5.7°** (`5.7 cm` at rear corner `r = 0.57 m`). | `ros2 run tf2_tools view_frames` (confirm single tree, static vs dynamic rates); `ros2 run tf2_ros tf2_monitor base_link odom` (latency/max delay); compare `now() - scan.header.stamp`. |
| **Motion during a 13 Hz sweep (no deskew)** | `projectLaser()` projects all rays assuming a rigid pose at a single instant. `transformLaserScanToPointCloud()` interpolates each ray $i$ at `header.stamp + i * time_increment` via `tf2` ([laser_geometry](https://github.com/ros-perception/laser_geometry))—**only** works if a dynamic fixed frame (`odom -> base_link`) is updated faster than the scan rate. With unreliable outdoor `rf2o`, deskew the raw rays directly with the **gyro yaw rate** $\omega_z$: $\theta_i' = \theta_i + \omega_z \cdot i \cdot \Delta t_{\text{ray}}$ (pure yaw deskew needs no wheel encoders). | $T_{\text{scan}} = \frac{1}{13} \approx 76.9\text{ ms}$. Swept angle $\Delta\psi = \omega T_{\text{scan}}$:<br>• Curving (`0.3 rad/s`): **1.3°** (`1.4 cm` at `0.6 m`, `3.5 cm` at `1.5 m`).<br>• Pivoting (`1.0 rad/s`): **4.4°** (`4.4 cm` at `0.57 m`).<br>• Pivoting (`1.5 rad/s`): **6.6°** (`6.6 cm` at `0.57 m`, `17.3 cm` at `1.5 m`).<br>• Forward (`0.5 m/s`): `3.8 cm` translation smear. | Rotate rover at fixed pivot effort in front of a flat wall 1 m away; in RViz (Fixed Frame = `odom` or `base_link`), watch whether the wall bends/steps across the seam of `angle_min`/`angle_max`. |
| **3-scan per-beam temporal median (`LaserArrayFilter`) while rotating** | Beam index $i$ rotates with the chassis across 3 scans spanning $2 T_{\text{scan}} \approx 154\text{ ms}$ (center lag $\approx 77\text{ ms}$). Any obstacle narrower than $\omega T_{\text{scan}}$ hits beam $i$ in **1 of 3 scans** → median selects background/`inf` and **erases it**. Worse in sunlight: 2/3 `NaN`/`inf` dropouts erase real returns too. Leading edges of boxes also lag by ~1 scan ([laser_filters](https://github.com/ros-perception/laser_filters)). | At `ω = 1.0 rad/s`, beam $i$ sweeps **8.8°** over 3 scans. A `6 cm` pole at `0.8 m` subtends $\arctan(0.06/0.8) = 4.3^\circ$ → **completely deleted**. A wide wall's edge lags by `4.4°` (`4.4 cm` at rear corner radius). | Replay a bag with a cardboard box beside the rover while pivoting; compare raw `/scan` vs filtered `/scan_filtered` in RViz. Watch the box edge lag behind or vanish. |
| **Self box filter deleting close side obstacles** | `x ∈ [-0.57, 0.36]`, `|y| < 0.29` wipes out the **entire 6 cm band** outside both body sides and 5 cm off the rear/front. Combined with lidar offset `(0.0, +0.04)`, the masked distance from the lidar is `0.25 m` left / `0.33 m` right. Any obstacle sitting `3–6 cm` from the side or rear corner is **invisible** right when you pivot or curve. | Blind band: **6 cm** lateral on both sides (all the way to `x = -0.57`). With `range_min = 0.15 m`, the lidar *can* physically see down to `0.19 m` left (`y = +0.23` is `0.19 m` away) and `0.27 m` right—the box filter is throwing away usable close returns. | Place a flat box `4–5 cm` from the left/right side; echo raw `/scan` vs filtered `/scan_filtered`. Verify only actual chassis self-hits remain if you shrink the box to the exact body (`±0.235 m`, `[-0.53, 0.32]`). |
| **Box filter frame & TF lookup timestamp** | `LaserScanBoxFilter` transforms the scan into `box_frame` using `transformLaserScanToPointCloud` and waits for TF at `header.stamp + N * time_increment` ([laser_filters](https://github.com/ros-perception/laser_filters)). Keeping `box_frame: base_link` is correct for self-masking (body is rigid in `base_link`), but it **cannot** deskew without `odom -> base_link` and may log TF extrapolation errors/drop scans if `sllidar_ros2` stamps ahead of TF. | Wrong `box_frame` (e.g. `odom`) smears/breaks self-masking; TF timeout silently passes unfiltered chassis hits or drops scans. | Check `laser_filters` logs for `Transform error` / `waitForTransform` warnings during motion; confirm `box_frame: base_link`. |
| **`sllidar_ros2` timestamp & ray ordering** | Standard [`sensor_msgs/msg/LaserScan`](https://github.com/ros2/common_interfaces) defines `header.stamp` = **first ray**, ray $i$ time = `header.stamp + i * time_increment`, end time = `header.stamp + (N-1) * time_increment`. In [`Slamtec/sllidar_ros2`](https://github.com/Slamtec/sllidar_ros2) (`sllidar_node.cpp`), verify whether your branch stamps at *start* vs *end* of `grabScanDataHq`—a stamp at publish/end shifts every ray by up to **$+T_{\text{scan}}$ (`77 ms`)**. Also check `time_increment` sign if `inverted` reverses the array: reversed ranges + positive `time_increment` mirrors the deskew! | `77 ms` timestamp bias doubles skew during rotation instead of canceling it (`8.8°` error at `1.0 rad/s`!). | Run `ros2 topic echo /scan --no-arr`: check `time_increment * (len(ranges)-1) ≈ scan_time ≈ 0.077 s`, `time_increment > 0`, and check `(arrival_time - header.stamp)` ≈ `scan_time` (if ≈ `0–5 ms`, it's stamped at end/publish!). |
| **Lidar yaw calibration error ($\Delta\theta$)** | Static TF `-117°` mounted with even a small yaw error rotates the entire scan around `(0, 0.04)`. Lateral position error at longitudinal coordinate $x$: $\Delta y \approx x\,\Delta\theta$ (rad), $\Delta x \approx -(y - 0.04)\,\Delta\theta$. | • `Δθ = 1°`: `±0.9 cm` at rear (`-0.52`), `±2.6 cm` at steer edge (`+1.51`).<br>• `Δθ = 3°`: `±2.7 cm` at rear, `±7.9 cm` at steer edge.<br>• `Δθ = 5°`: **`±4.5 cm` at rear** (eats your entire side padding!), **`±13.2 cm` at steer edge**. | Park perfectly parallel to a straight wall at ~1.0 m (measure front & rear wheel distance with a tape). Fit a line to wall points in `base_link` via `ros2 run tf2_ros tf2_echo base_link laser` + RViz; wall slope $\neq 0$ directly equals $\Delta\theta$. |

---

### 2. Side-Collision-Safe Enhancements (Keep Your Planner)

All math operates on the filtered 2D scan in `base_link` (with `r` points, typically 360–720 on an A2M8 at 13 Hz).

1. **Footprint polygon with explicit padding**
   - Define the true chassis rectangle (verify 0.83 vs 0.86 m first!) plus separate longitudinal/lateral margins $(m_x, m_y)$:
     $$\mathcal{F} = \{(x_{\min}-m_x,\; -w/2-m_y),\; (x_{\max}+m_x,\; -w/2-m_y),\; (x_{\max}+m_x,\; +w/2+m_y),\; (x_{\min}-m_x,\; +w/2+m_y)\}$$
   - Reuse the **exact same polygon** across pivot check, arc check, and `nav2_collision_monitor` so zones never disagree.

2. **Pivot-safety check (rear-corner swept circle)**
   - About `base_link` `(0, 0)`:
     $$r_{\text{rear}} = \sqrt{(-0.52)^2 + 0.23^2} = 0.569\text{ m}, \qquad r_{\text{front}} = \sqrt{0.31^2 + 0.23^2} = 0.386\text{ m}$$
     *(If actual rear bucket is `-0.55 m`, $r_{\text{rear}} = 0.596\text{ m}$.)*
   - A full pivot requires checking the **actual swept sector** for the chosen pivot direction/angle $\Delta\psi$ (your gap finder already sweeps the outline—make sure it checks **against un-masked close points** and keeps a safety buffer, e.g. $r_{\text{rear}} + 0.05\text{ m} = 0.62\text{ m}$). If *both* pivot directions clip an obstacle beside the rear corner, **stop & hold / alert** (since you never reverse) rather than pivoting into it.
   - Bonus: also enforce a minimum **rear-quarter exclusion arc** ($\theta \in [\pm 120^\circ, \pm 180^\circ]$, $r < r_{\text{rear}} + m_r$): remember the rear corners sit at $\pm\operatorname{atan2}(0.23, 0.52) = \pm 156.1^\circ$, so an obstacle at `y = +0.30, x = -0.50` is safe while driving straight but gets **slammed** the instant you pivot left! (Pivoting *away* swings the *other* rear corner into it!) Wait—be precise on sign:
     - **Pivot left** (`ω > 0`, CCW): front bumper swings **left** (`+y`), **rear bucket swings right (`-y`)** → hits obstacles on the **rear-right** (`x < 0, y < 0`) and **front-left** (`x > 0, y > 0`).
     - **Pivot right** (`ω < 0`, CW): front bumper swings **right** (`-y`), **rear bucket swings left (`+y`)** → hits obstacles on the **rear-left** (`x < 0, y > 0`) and **front-right** (`x > 0, y < 0`).

3. **Body-sweep arc check for curving motions (DWA-style forward simulation)**
   - From [Fox, Burgard, Thrun (1997), *IEEE Robotics & Automation Magazine* 4(1):23–33](https://ieeexplore.ieee.org/document/580977) (Dynamic Window Approach): simulate the **exact** constant-$(v, \omega)$ arc for $t \in [0, T]$ ($T \approx 1.0\text{ s}$, $\Delta t = 0.05\text{–}0.10\text{ s}$):
     $$\theta(t) = \omega t, \qquad x(t) = \frac{v}{\omega}\sin(\omega t), \qquad y(t) = \frac{v}{\omega}\bigl(1 - \cos(\omega t)\bigr)$$
     Transform each obstacle point $p = (p_x, p_y)$ into the predicted body frame at $t$:
     $$\begin{bmatrix} p_x' \\ p_y' \end{bmatrix} = \begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix}\begin{bmatrix} p_x - x(t) \\ p_y - y(t) \end{bmatrix}$$
     Hit if $p_x' \in [x_{\min}-m_x,\; x_{\max}+m_x]$ and $|p_y'| \le w/2 + m_y$.
   - **Why steer-zone curving hits rear corners (ICR swing-out):** With $v = 0.35\text{ m/s}$ (70% of `0.5 m/s`) and $\omega = 0.3\text{ rad/s}$, turning radius $R = v/\omega = 1.17\text{ m}$. The **outer rear corner** sweeps at:
     $$r_{\text{outer,rear}} = \sqrt{(-0.52)^2 + (|R| + 0.23)^2} = \sqrt{0.2704 + 1.9507} = \mathbf{1.490\text{ m}}$$
     vs $|R| + 0.23 = 1.397\text{ m}$ → the rear corner swings **9.4 cm wider** than the body side! If the arc check fails for `±0.3 rad/s`, scale down `|ω|` (straighten) or transition to stop/pivot.

4. **Side clearance check (lateral guard band)**
   - Compute minimum lateral clearance strictly alongside the body (`x ∈ [x_min - 0.05, x_max + 0.05]`):
     $$d_L = \min_{p:\; p_y > 0} (p_y - w/2), \qquad d_R = \min_{p:\; p_y < 0} (-p_y - w/2)$$
   - If $d_L < d_{\text{slow}}$ (e.g. `0.25 m`), forbid curving right (which swings the **rear-left** corner out!) and cap speed; if $d_L < d_{\text{stop}}$ (e.g. `0.10 m`), inhibit pivots that swing the rear-left corner into it (pivot left only if rear-right/front-left are clear, else stop).

5. **Short-term obstacle memory (gyro-only, no `rf2o`/EKF required)**
   - Keep a ring buffer of recent scan points (or a tiny `4 m × 4 m` local grid at `5 cm` = `80 × 80` cells) stamped with `header.stamp`, decaying after $T_{\text{mem}} \approx 1.5\text{–}3.0\text{ s}$.
   - On each new scan, propagate prior points using **gyro yaw** $\Delta\theta = \omega_z \Delta t$ and commanded forward speed $\Delta x = v_{\text{cmd}}\,\Delta t$ (`0` during pivot):
     $$p_k = R(-\Delta\theta)\bigl(p_{k-1} - [\Delta x, 0]^T\bigr)$$
   - **Sunlight bonus:** Do **not** ray-clear stored points on `NaN`/`inf` dropouts—only let them expire by time or be cleared by a valid return *farther* than the stored point.
   - **Risk:** Commanded $v_{\text{cmd}}$ has drift on skid-steer slip; keep $T_{\text{mem}}$ short (`1.5–2.5 s`) so drift stays `< 5–10 cm`, and trust it mainly for the close side/rear zone (`r < 1.2 m`).

6. **Hysteresis (debounce)**
   - Separate trigger/release thresholds (e.g. enter stop at `0.60 m`, release at `0.70 m`; side guard enter `0.20 m`, release `0.28 m`) plus `2`-scan confirm for clearing (and `1`-scan trigger for safety stops so you don't add latency into a collision). Prevents chatter on sparse sunlight scans.

7. **`nav2_collision_monitor` as an independent safety layer**
   - Standalone lifecycle node (`nav2_collision_monitor` in ROS 2 Jazzy) sitting directly between your planner and the STM32 driver (`cmd_vel_in` → `cmd_vel_out`), consuming `LaserScan` directly without costmaps ([Nav2 docs](https://docs.nav2.org/)).
   - **Best config for you:** `PolygonStop` (tight padded body, `action_type: "stop"`, `min_points: 2–3`) + `FootprintApproach` (`action_type: "approach"`, `time_before_collision: 1.0`, `simulation_time_step: 0.05–0.10`, `min_points: 2–3`).
   - **Caveats for your setup:**
     1. `base_shift_correction: true` (default) requires a reliable `odom -> base_link` TF; with unreliable outdoor `rf2o`/EKF, set `base_shift_correction: false` (minor lag at `13 Hz` / low speed) or feed gyro-only odom.
     2. `approach` **only scales down speed**—it cannot pick a safer pivot direction. Keep your planner's arc + pivot-direction check for avoidance, and use `collision_monitor` strictly as a last-resort brake.
     3. Verify polygon format in Jazzy: string of nested lists `"[[x1, y1], [x2, y2], ...]"`.

#### Comparison & Estimated CPU Cost (Raspberry Pi 5, 13 Hz, ≤ 720 pts)

| Enhancement | Fixes | Pros | Cons | Est. CPU / scan (Pi 5) |
|---|---|---|---|---|
| Shrunk box filter + drop/shorten median while rotating | Blind close side band & pole erasure | Zero planner changes; instant gain | Slight noise increase (handle via `speckle` / `min_points`) | **< 0.1 ms** (saves CPU) |
| Gyro yaw deskew | Sweep smear on pivots & curves | Needs no `rf2o`/wheel encoders | ~10 lines of code; needs synced IMU | **< 0.05 ms** (C++) / **~0.2 ms** (NumPy) |
| Footprint + pivot-corner check | Rear-corner pivot collisions | Exact, sign-aware per pivot dir | May stop in tight corridors (no reverse) | **< 0.05 ms** (C++) / **~0.2 ms** (NumPy) |
| Arc body-sweep (`T=1.0 s`) | Steer-zone rear swing-out | Catches ICR swing-out exactly | Assumes constant $(v,\omega)$ | **< 0.1 ms** (C++) / **~0.5 ms** (NumPy) |
| Side clearance + hysteresis | Hugging walls & chatter | Simple, intuitive tuning | Too tight slows straight passages | **< 0.05 ms** |
| Gyro-only obstacle memory | Sunlight dropouts & FOV loss | Beats unreliable `rf2o` outdoors | Small slip drift over $T_{\text{mem}}$ | **~0.2–0.5 ms** (C++) / **~1 ms** (NumPy) |
| `nav2_collision_monitor` | Independent last-resort brake | Decoupled from planner bugs; mature | Needs `odom` frame if `base_shift_correction: true`; extra node | **~1–3 ms** @ 20 Hz |

---

### 3. Ranked, Minimal Plan & Safe Testing

Ordered **smallest change / highest ROI first**:

1. **Verify geometry, lidar yaw (`-117°`), and `sllidar_ros2` stamp (zero code change)**
   - Measure real bumper (`+x`) & rear bucket (`-x`) offsets in `base_link` (resolve 0.83 vs 0.86 m).
   - Check `ros2 topic echo /scan --no-arr`: confirm `time_increment > 0` and `(now - stamp)` behavior.
   - Tape-measure-align parallel to a flat wall at `1.0 m` and refine the `-117°` static TF until wall error is `< 0.5°` (`< 5 mm` at rear corner).
2. **Shrink `LaserScanBoxFilter` & gate/remove temporal median when rotating**
   - Box filter: `min_x: -0.535` (or `-0.565`), `max_x: 0.325` (or `0.355`), `min_y: -0.24`, `max_y: 0.24` (just `1 cm` outside real chassis, recovering **5 cm** of lateral sight).
   - Disable `LaserArrayFilter` temporal median (or bypass it whenever $|\omega_z| > 0.15\text{ rad/s}$); keep `ScanShadowsFilter` + `LaserScanSpeckleFilter` (`min_points: 2–3` in planner replaces temporal median's noise rejection without smearing).
3. **Add sign-aware rear-corner pivot check + side clearance guard + hysteresis**
   - Footprint padding: `m_x = 0.04 m`, `m_y = 0.05 m` (`±0.28 m` total half-width).
   - Rear-corner check before pivoting: require swept body + `0.05 m` (`r_rear + 0.05 ≈ 0.62 m` or `0.65 m`) clear in the chosen quadrant; else try opposite pivot; else **stop**.
   - Side clearance: `d_slow = 0.22 m` (cap speed 50%, block curving toward opposite side that swings rear corner in), `d_stop = 0.08 m` (release hysteresis `+0.06 m`, `2`-scan clear).
4. **Add curving arc body-sweep check**
   - Simulate commanded $(v, \omega)$ for `T = 1.0 s`, `dt = 0.05 s` (20 poses) with the padded footprint. If blocked: first halve `ω` (straighten), if still blocked trigger stop/pivot.
5. **Add gyro yaw deskew (before projecting to `base_link`)**
   - Apply per-ray yaw compensation using buffered IMU $\omega_z$ at `header.stamp + i * time_increment`.
6. **Add gyro-only short-term obstacle memory (`T_mem = 2.0 s`)**
   - Only for close obstacles (`r < 1.2 m`) to bridge sunlight dropouts and brief rear-quarter blind moments; decay strictly by age, never clear on `inf`/`NaN`.
7. **Deploy `nav2_collision_monitor` as independent brake**
   - `frequency: 20.0`, `base_frame_id: base_link`, `base_shift_correction: false` (until `odom` is trusted), `PolygonStop` = footprint + `0.03 m` (`min_points: 2`), `FootprintApproach` with `time_before_collision: 0.8`, `simulation_time_step: 0.10`.

#### Safe Testing Protocol (for every step)
1. **Rosbag replay first (zero hardware risk):** Record a bag (`ros2 bag record /scan /scan_filtered /imu /cmd_vel /tf /tf_static`) while *manually* pushing/driving slowly past a box beside the rover and pivoting near it. Replay with `--clock` and `use_sim_time:=true`; confirm in RViz that the obstacle stays visible (steps 2, 5, 6), wall stays straight during pivot (step 5), and planner outputs `STOP` / blocks the bad pivot direction (steps 3, 4).
2. **Static box-beside-rover tests (motors disabled / wheels off ground):**
   - Place a cardboard box `4–5 cm` from the left side (`x = -0.35 m`, `y = +0.28 m`) → confirm filtered scan sees ≥ 2 points and rover refuses to pivot **right** (which swings rear-left out).
   - Repeat at rear-right corner (`x = -0.55 m`, `y = -0.28 m`) → confirm rover refuses to pivot **left**.
   - Place box at steer-zone outer rear swing-out path (`x = +0.60 m`, `y = -0.45 m`) → confirm arc check catches the `9+ cm` swing-out before curving left.
3. **Slow tethered test:** Low effort cap on flat ground with soft cardboard boxes; verify `nav2_collision_monitor` independently zeroes `cmd_vel` if you force a bad command with `ros2 topic pub`.

---

### References
- ROS 2 Jazzy `tf2` & `MessageFilter` Docs: https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Tf2-Main.html
- ROS 2 Jazzy Debugging `tf2` (`view_frames`, `tf2_monitor`, `tf2_echo`): https://docs.ros.org/en/jazzy/Tutorials/Intermediate/Tf2/Debugging-Tf2-Problems.html
- `laser_geometry` (`projectLaser` / `transformLaserScanToPointCloud`): https://github.com/ros-perception/laser_geometry
- `laser_filters` (`LaserScanBoxFilter`, `LaserArrayFilter`, `ScanShadowsFilter`, `LaserScanSpeckleFilter`): https://github.com/ros-perception/laser_filters
- `Slamtec/sllidar_ros2`: https://github.com/Slamtec/sllidar_ros2
- `sensor_msgs/msg/LaserScan` definition: https://github.com/ros2/common_interfaces
- Nav2 Documentation (`nav2_collision_monitor`): https://docs.nav2.org/
- Fox, D., Burgard, W., & Thrun, S. (1997). *The Dynamic Window Approach to Collision Avoidance*. IEEE Robotics & Automation Magazine, 4(1), 23–33.
