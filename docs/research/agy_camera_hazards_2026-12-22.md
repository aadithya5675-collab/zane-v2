# Concrete Design: Monocular Low-Rock & Crater Detection on Sand (Pi 5)

## Executive Summary & Critical Reality Check

**What monocular metric depth (DAv2-Small int8) CAN and CANNOT do here:**
1. **Low rocks (8–27 cm) at 0.5–1.5 m:** **Viable, with caveats.** At 1.0 m, a 10 cm rock subtends ~29 px vertically (at 448×252) and sits ~8 cm above the local ground plane—above the `<1 m` median depth error (0.08 m). However, at 1.5–2.0 m, the model's 0.42 m median error and 20–35% foreshortening of the ground plane mean **global plane-fitting fails**. You must use **local residual height** (relative to a local neighborhood or near-field ground fit) + **vertical edge/steep-face** confirmation.
2. **Craters (40–50 cm wide, 10–30 cm deep) on sand:** **Monocular metric depth CANNOT reliably see negative obstacles beyond ~1.0 m.**
   - **Geometry:** From `z = 0.24 m` at `1.5 m` range, the grazing angle is `atan(0.24 / 1.5) = 9.1°`. A 40 cm crater foreshortens to only `0.40 * sin(9.1°) = 6.3 cm` vertically (~12 px at 448×252; ~7 px at 2.0 m).
   - **Model behavior:** DAv2-Small is trained on outdoor scenes where ground is continuous; it smoothly interpolates across shallow depressions rather than predicting a sharp +15–30 cm depth jump. The crater's far rim *might* register as a slight positive bump, but the pit itself will be smoothed over.
   - **Fallback for craters:** Do **not** rely on depth depression alone. Combine:
     1. **Far-rim / steep-drop depth discontinuity** (if visible at `<1.2 m`), AND
     2. **Appearance-based dark-interior + rim-shadow cue** (cast shadow inside the pit + bright sun-facing far rim in grayscale/luminance, since NoIR color is unreliable) gated by **local ground-plane residual**.

---

## 1. Detection Rules & Thresholds

### Coordinate & Projection Constants
- Camera: `x = +0.23 m`, `z = +0.24 m`, pitch `θ = -14.0°` (nose down).
- At `448×252` (scale `s = 448 / 1536 = 0.2917` from `1536×864`):
  - `fx = fy = 286.4 px`, `cx = 224.0 px`, `cy = 131.8 px`.
  - Ground visible from `d_min ≈ 0.32 m` ahead of lens (`x = 0.55 m` in `base_link`, `0.24 m` ahead of bumper) to `d_max = 2.0 m` (beyond 2 m, 0.82 m error makes ground-plane math useless).
  - **ROI:** Only process rows `y_px ∈ [96, 251]` (corresponds to `~2.0 m` down to `0.32 m` on flat ground). Ignore upper sky/horizon rows for obstacle detection.

### Ground-Plane Alignment (Fixing the 31% Rejection Rate)
The current RANSAC ground fit fails on ~31% of bumpy/steep frames and reads ~half distance when rejected.
- **Fix:** Do **not** use unconstrained RANSAC. Use **pitch-constrained near-field calibration**:
  1. Take pixels in the **near-field band** `y_px ∈ [180, 245]` (`~0.35–0.75 m` ahead of lens, where DAv2 error is `<5%` / `0.08 m`).
  2. Project each pixel `(u, v)` using the known `θ = -14°` and `z = 0.24 m` to get expected flat-ground depth `D_flat(v) = z / sin(θ + atan((v - cy) / fy))`.
  3. Compute the **median scale** `α = median(D_flat(v) / D_pred(u, v))` over the near-field band, clamped to `α ∈ [0.65, 1.50]`. (If `α` hits the clamp or MAD > 0.15 m, fall back to the previous frame's `α`—never let a bad fit halve all distances).
  4. Apply `D(u, v) = α * D_pred(u, v)`, then convert to 3D rover-frame `(X, Y, Z)` using `θ = -14°` and `z = 0.24 m`.

### (a) Low-Rock Detection Rule (Positive Obstacles, 8–27 cm)
Because DAv2's floor curves short beyond 1.0 m, a global plane gives false positives/negatives. Use **column-wise local ground reference**:
1. **Height above local ground:** For each pixel `(u, v)` in ROI, compute `h(u, v) = Z(u, v) - Z_ground_local(u, v)`, where `Z_ground_local` is the **15th percentile** of `Z` in a sliding vertical window `[v + 10, v + 35]` below `(u, v)` (or `0.0 m` if near bottom).
   - **Threshold:** `h(u, v) >= 0.055 m` (5.5 cm; catches 8 cm rocks with margin, above 4.5 cm v1 threshold).
2. **Steep-face test (rejects sand mounds/tilled furrows):**
   - Compute vertical depth gradient `ΔD / Δv` over a 3-pixel vertical step: `|D(u, v) - D(u, v+3)| / (D(u, v) * (3 / fy))`.
   - A vertical rock face has `ΔD / ΔZ_px` near 0 (constant depth as `v` rises), whereas a flat/sloped sand mound has `D` increasing steadily as `v` goes up.
   - **Threshold:** `|D(u, v) - D(u, v+3)| < 0.04 m` (at `D < 1.5 m`) **AND** `h(u, v) >= 0.055 m`.
3. **Cluster / agreement:**
   - Connected component (or per-column run) of **>= 12 pixels** (at 448×252, an 8 cm rock at 1.5 m is ~15 px tall × ~15 px wide = ~225 px; 12 px is ~5% of that, rejecting single-pixel noise).
   - Report the **minimum `D`** (nearest point) in the valid cluster for that column.

### (b) Crater Detection Rule (Negative Obstacles, 40–50 cm wide)
Since depth alone misses craters >1.0 m away, use a **dual-cue detector** in `D ∈ [0.4, 1.5] m`:
1. **Depth-drop / far-rim cue:**
   - Negative height: `h(u, v) <= -0.07 m` (7 cm below local ground) **OR** a sharp positive depth jump `D(u, v-4) - D(u, v+4) >= 0.18 m` (far wall of crater).
2. **Appearance cue (cast shadow in pit):**
   - Convert RGB/NoIR to luminance `L = 0.299 R + 0.587 G + 0.114 B` (ignores NoIR pink cast).
   - Compute local background luminance `L_bg` using a wide horizontal median/box blur (width `61 px`, height `15 px`).
   - A crater interior is significantly darker than surrounding sand: `L(u, v) < 0.62 * L_bg(u, v)` **AND** has low local texture/gradient (rejects sharp rock shadows/furrow lines) **AND** is bounded below/above by a brighter rim (`L_rim > 0.95 * L_bg`).
3. **Cluster / agreement:**
   - Require **>= 25 pixels** wide horizontally (~10 cm at 1.5 m) and **>= 6 pixels** tall vertically.
   - **Fusion rule:** Trigger a crater hazard if **(Depth-drop cue >= 15 px)** OR **(Appearance cue >= 25×6 px AND `D_est < 1.3 m`)**.

---

## 2. Resolution, Detection Range & Speed Policy

### Resolution Choice: **448×252** (over 336×182)
- **Why 448×252:**
  1. At `336×182`, the ground fit already failed/went wild in cluttered scenes; on textured/furrowed sand it will be worse.
  2. At `448×252`, a 10 cm rock at 1.5 m is `19 px` tall (vs `14 px` at 336); a 40 cm crater at 1.5 m is `12 px` tall (vs `9 px` at 336). Below `10 px`, depth-model smoothing erases the feature.
  3. Latency is `~960 ms` (907 ms inference + ~50 ms capture/fit) = **~1.0 Hz**. We handle this via **odometry-compensated memory** and **speed capping**, not by sacrificing spatial resolution.

### Speed Policy (Critical)
- **Stopping distance math:**
  - Latency `T_lat = 1.0 s` (worst-case `1.2 s` before next frame).
  - Braking time `T_brake = 0.2 s`, coasting `~0.05 m`.
  - Avoider stop zone: `0.60 m` ahead of bumper (`x = 0.91 m` in `base_link`).
  - Camera sees ground starting at `0.24 m` ahead of bumper, and reliably detects rocks/craters out to **`1.3–1.5 m` ahead of bumper**.
  - At **0.71 m/s** (current max): during `1.2 s` latency + `0.2 s` braking, rover travels `0.71 * 1.3 = 0.92 m`. If a hazard is first detected at `1.3 m`, it enters the `0.60 m` stop zone *before* the next frame arrives.
  - **Required Speed Cap:** Cap rover max speed to **`0.40 m/s`** when operating on sand where camera-only hazards exist (matches current median `0.35 m/s`).
    - At `0.40 m/s`: `1.2 s` latency travel = `0.48 m`; braking = `0.05 m`; total = **`0.53 m`**.
    - A hazard detected at `1.3 m` ahead of bumper is placed at `1.3 - 0.48 = 0.82 m` in the current frame—**inside the steer zone (`0.60–1.20 m`)** with `0.22 m` margin before the `0.60 m` stop zone.

---

## 3. Latency & Motion Handling (Odometry Memory vs. Live Scan)

**Do NOT publish raw 1-second-old `/scan_camera` directly.**
- The avoider drops points older than `0.8 s`, and at `0.40 m/s` a `1.0 s` old scan is **0.40 m behind** reality.
- **Solution (30–40 lines of Python):** Maintain a lightweight **camera obstacle ring-buffer in the `odom` frame**:
  1. When frame `t_cap` is captured, record the rover's `odom -> base_link` pose `(x_0, y_0, ψ_0)`.
  2. Run DAv2 (~907 ms) + detection.
  3. Transform detected hazard points `(X_cam, Y_cam)` from `base_link(t_cap)` into `odom` using `(x_0, y_0, ψ_0)`.
  4. Store them in the `odom` buffer with **TTL = 4.0 s** (shorter than lidar's 10 s so transient sand false positives age out quickly).
  5. At **10 Hz** (every 100 ms, synced with lidar/avoider), transform all active `odom` buffer points into the **current** `base_link(t_now)` and project them onto the `/scan_camera` `LaserScan` (one beam per column, keeping nearest range per beam) with `stamp = t_now`.
  6. **Result:** The avoider always sees hazards in the *current* rover frame, never drops them due to the 0.8 s timeout, and turns-on-the-spot (`±3°` gyro) are handled cleanly.

---

## 4. Failure Modes on Sand & Mitigations

| Failure Mode | Why it happens on sand | Mitigation |
| :--- | :--- | :--- |
| **Tilled furrows (30 cm sand)** | Parallel ridges/troughs look like repeated 5–10 cm height waves. | **Steep-face test** (`ΔD < 0.04 m` over 3 px) rejects gradual slopes; require `h >= 5.5 cm` AND `>= 12 px` cluster. |
| **Own rover shadow** | Directly in front of bumper (`0.24–0.60 m`), darkens sand → triggers crater appearance cue. | **Mask out** bottom-center trapezoid (`y_px > 215`, `|u - cx| < 70 px`) from the *appearance* crater cue (depth cue still active). |
| **Sun glare / specular sand** | Blows out luminance (`L ≈ 255`), breaks local `L_bg` ratio. | Clamp `L_bg` calculation to ignore saturated pixels (`L > 240`). |
| **NoIR pink cast** | No IR-cut filter shifts R/B channels in sunlight. | Use **luminance `L` only** for appearance cues; never use RGB/HSV color thresholds. |
| **Ground-fit collapse (31% rate)** | Bumpy terrain causes unconstrained RANSAC to flip/halve distances. | **Pitch-constrained near-field median scale** clamped to `[0.65, 1.50]` with fallback to previous frame's `α`. |

---

## 5. Motors-Off Test Protocol (Tomorrow, Pre-Drive)

Run with **motors disabled**, rover stationary on **real tilled sand**, logging `/scan_camera` and debug overlay images.

### Setup
- Place hazards at **0.6 m, 1.0 m, 1.4 m, 1.8 m** ahead of the front bumper (`x_base = 0.91, 1.31, 1.71, 2.11 m`), measured with a tape measure:
  1. **Small rock:** ~10 cm tall × 15 cm wide.
  2. **Medium rock:** ~20 cm tall × 20 cm wide (still below 27 cm lidar plane).
  3. **Crater:** dug ~40–45 cm wide × 15–20 cm deep.
  4. **Empty sand / deep footprint / furrow** (negative control).

### Pass / Fail Criteria
1. **Detection Rate (10 frames per distance):**
   - **10 cm & 20 cm rocks at 0.6 m and 1.0 m:** **≥ 9/10 frames** detected; reported range within **±0.20 m** of tape-measured distance.
   - **20 cm rock at 1.4 m:** **≥ 7/10 frames** detected; range within **±0.35 m**.
   - **Crater (40×15 cm) at 0.6 m and 1.0 m:** **≥ 7/10 frames** detected; range within **±0.25 m**. *(Expected to drop off at ≥ 1.4 m—verify where it drops off so you know your true blind spot.)*
2. **False Positive Rate (empty tilled sand + footprints, 30 frames):**
   - **≤ 1/30 frames** (< 3.3%) triggering a hazard inside `1.3 m` ahead of bumper.
3. **Latency & CPU:**
   - Total loop time **≤ 1.05 s/frame**, CPU load **≤ 2 cores** (no Pi 5 brown-out / throttling).
4. **Odometry Transform Check:**
   - With a 10 cm rock at `1.0 m`, manually push/rotate the rover ~0.3 m forward or 20° left; verify the `/scan_camera` point in `base_link` tracks the rock's true new position within **±0.10 m** between frames.
