# Recommended design for tomorrow

**Run Depth Anything V2 at 448×252, use local ground-relative height and shape detection, supplement crater detection with image appearance, and store detected hazards in odometry coordinates. Cap the rover at 0.10 m/s during initial sand trials.**

Keep the lidar avoider in charge of navigation. Let the camera add obstacles and independently request a stop when vision is unreliable.

The most important limitation is crater detection. I would expect useful low-rock detection from this setup, subject to testing. I would **not trust monocular depth alone to prevent the rover entering a crater**, particularly in uniformly illuminated, freshly tilled sand.

The existing driving speed of 0.35–0.71 m/s is too high for the measured depth inference latency and accuracy.

## 1. Operating parameters

| Parameter | Initial setting |
|---|---:|
| Depth model | DA-V2 Metric Outdoor Small, dynamic int8 |
| Input | 448×252 |
| ONNX intra-op threads | 2 |
| ONNX inter-op threads | 1, sequential execution |
| Expected depth update rate | 0.95–1.05 Hz |
| Camera capture | Latest frame only |
| Maximum accepted capture-to-result latency | 1.5 s |
| Initial driving speed | 0.10 m/s |
| Maximum after successful validation | 0.15 m/s |
| Primary detection range from camera | 0.40–1.30 m |
| Advisory range | 1.30–1.80 m |
| Minimum positive height | 4.5 cm |
| Minimum negative height | 4 cm |
| Camera obstacle memory | 6 s, with near-hazard retention |
| Camera obstacle position allowance | 15 cm longitudinal, 10 cm lateral |
| Stop zone | Existing 0.60 m beyond bumper |
| Vision watchdog | Stop when last valid capture is older than 3.0 s |
| Ground-fit failure | Immediately inhibit forward motion |
| Initial crater response | Stop and require inspection |

These are proposed commissioning thresholds. The supplied measurements establish the timing and geometric constraints, but do not establish detection recall on sand.

---

# 2. What the camera can physically see

## 2.1 Image geometry

At 448×252 the scaled intrinsics are approximately:

```python
fx = fy = 286.42
cx = 224.0
cy = 131.83

camera_height = 0.24
pitch = np.deg2rad(14.0)
camera_x = 0.23
```

Use positive pitch for a downward-facing camera in the equations below.

For pixel `(u,v)` define:

```python
a = (u - cx) / fx
b = (v - cy) / fy

forward = np.cos(pitch) - b*np.sin(pitch)
down = np.sin(pitch) + b*np.cos(pitch)
```

If the model returns aligned optical-axis depth `Z`:

```python
X = Z * forward
Y = -Z * a
H = camera_height - Z * down
```

Where:

- `X` is forward distance from the camera.
- `Y` is distance left of the camera.
- `H` is height above the nominal ground.

The expected ground intersection for that pixel is:

```python
Zground = camera_height / down
Xground = Zground * forward
Yground = -Zground * a
```

Only evaluate ground intersections where `down > 0`.

Confirm the depth convention in the existing implementation. If it returns distance along the ray, convert to optical-axis depth first.

For level ground, the expected image rows are:

| Ground distance from camera | Row at 448×252 |
|---:|---:|
| 0.35 m | 239 |
| 0.40 m | 219 |
| 0.50 m | 191 |
| 0.60 m | 171 |
| 0.80 m | 145 |
| 1.00 m | 129 |
| 1.20 m | 118 |
| 1.50 m | 107 |
| 2.00 m | 96 |

The theoretical nearest visible ground is approximately **0.32 m ahead of the camera**, or **0.24 m beyond the bumper**. Use the measured practical visibility limit if it is worse.

This gives a useful detection region approximately between rows 110 and 230.

A hazard will eventually disappear underneath the camera. Memory is therefore essential.

## 2.2 Can it resolve a 10 cm rock?

Yes, spatially.

Approximate projected vertical size for an upright 10 cm rock:

| Distance | 448 input | 336 input |
|---:|---:|---:|
| 0.5 m | 51 px | 38 px |
| 1.0 m | 28 px | 21 px |
| 1.5 m | 19 px | 14 px |
| 2.0 m | 14 px | 11 px |

An 8 cm rock at 1 m still occupies approximately 22 pixels vertically at 448 resolution.

The problem is whether the model reconstructs its surface separately from the surrounding sand. A smooth, sand-coloured rock can be reconstructed as a small change in terrain. A thin rock may disappear completely in the depth estimate.

There is sufficient image resolution for detection. There is no corresponding guarantee of accurate metric height.

## 2.3 Can it see a 15 cm-deep crater?

Frequently it cannot see the bottom, even with perfect depth.

Consider a crater with a sharp near rim, width `W`, and near-rim distance `R`. The camera is at height `h`.

The maximum visible depth immediately before the far rim is approximately:

\[
d_{\mathrm{visible,max}}=\frac{hW}{R}
\]

For a 45 cm crater:

| Near-rim distance | Maximum visible depth |
|---:|---:|
| 0.50 m | 21.6 cm |
| 0.75 m | 14.4 cm |
| 1.00 m | 10.8 cm |
| 1.20 m | 9.0 cm |
| 1.50 m | 7.2 cm |
| 2.00 m | 5.4 cm |

The visible depth at the centre is only half these values.

At 1 m, the centre of a vertical-sided crater is occluded below approximately 5.4 cm. The actual bottom of a 15 cm-deep crater is completely hidden.

Moreover, the projected ground footprint is quite shallow vertically.

| Near-rim distance | Image height of 45 cm ground footprint |
|---:|---:|
| 0.75 m | 32 px |
| 1.00 m | 21 px |
| 1.20 m | 15 px |
| 1.50 m | 10 px |
| 2.00 m | 6 px |

A crater might be 100 pixels wide but only 15 pixels high in the image. The depth network can readily smooth over it.

**Detect the crater opening, rim, visible inner wall and interruption of the surrounding ground. Do not require reconstruction of the bottom.**

---

# 3. Ground-relative depth processing

## 3.1 Why a global height threshold will fail

The simple test:

```python
rock = H > 0.045
crater = H < -0.045
```

will produce serious false positives.

For actual flat ground, a fractional depth underestimate `e` produces an apparent positive height approximately equal to:

\[
H_{\mathrm{false}}=0.24e
\]

| Ground depth error | Apparent height |
|---:|---:|
| 5% short | +1.2 cm |
| 10% short | +2.4 cm |
| 20% short | +4.8 cm |
| 30% short | +7.2 cm |
| 35% short | +8.4 cm |
| 28% too far | −6.7 cm |

The measured 20–35% short bias beyond 1 m can make ordinary sand look exactly like the rocks being sought.

A rejected fit producing half-distance estimates creates approximately **12 cm of false positive height across the ground**.

Consequently, I would retain the existing known-pitch alignment, then add a local residual correction.

## 3.2 Construct a corrected ground residual

For each valid depth frame:

1. Apply the existing inverse-depth affine alignment using the known camera pitch.
2. Compute nominal ground depth for every pixel.
3. Calculate the ratio between measured depth and nominal ground depth.
4. Estimate the normal ground ratio as a function of image row.
5. Remove this slowly varying bias before measuring obstacle height.

```python
ratio = Z / Zground
```

For the ground reference:

- Use rows corresponding to 0.35–1.8 m.
- Exclude the outermost 5% of image width.
- Divide the remaining image into nine horizontal-position sectors.
- Estimate ratios using bands seven rows high.
- Calculate the median ratio within each sector.
- Take the median across sectors.
- Smooth the resulting one-dimensional profile over approximately 15 rows.
- Interpolate missing rows.

For example:

```python
Zcorr = Z / ground_ratio[:, None]
Hcorr = 0.24 - Zcorr * down
```

This compensates for the systematic distance-dependent floor curvature in the network.

Use a shared row reference across the image. A correction estimated independently inside every small image patch may remove the crater itself.

For candidate verification, compare the feature against the ground immediately to its left and right at similar rows.

```python
Hlocal = Hcorr - local_side_ground
```

Use side strips approximately 12–30 pixels wide, excluding the candidate.

Require both sides where possible. If a large feature occupies most of the image and there is insufficient reference ground, mark the region unknown and inhibit forward motion.

### Important limitation

This correction makes the depth useful as a local shape signal. It does not establish that the model has recovered accurate metric geometry.

Do not use it to estimate crater depth for traversability.

## 3.3 Reject bad ground fits

Initial validity gates:

| Check | Accept when |
|---|---:|
| Existing RANSAC status | Accepted |
| Ground inlier fraction | ≥55% |
| Usable ground sectors | ≥5 of 9 |
| Near-ground median absolute residual | ≤2.5 cm |
| Near-ground residual 90th percentile | ≤5 cm |
| Near-ground ratio before row correction | 0.80–1.20 |
| Ground correction ratio anywhere used | 0.55–1.35 |
| Valid depth coverage in driving corridor | ≥85% |
| Capture-to-decision latency | ≤1.5 s |

Calculate residual statistics on reference-ground samples, excluding identified obstacles. Check the uncorrected near-ground ratio so that the row correction cannot conceal catastrophic scale errors.

If a reliable attitude measurement is already available, compensate pitch and roll using it. The STM32 yaw measurement alone cannot do this.

A 2° pitch error produces roughly 3.5 cm of height error at 1 m and 5.2 cm at 1.5 m. Sand-induced pitching is therefore significant.

If the frame fails a gate:

- Do not publish newly interpreted obstacles from that depth frame.
- Retain existing obstacle memory.
- Command zero forward velocity.
- Require two consecutive valid frames before resuming.

The reported 31% rejection rate means this may cause frequent stops. That is a real commissioning problem and should be measured tomorrow. Quietly accepting the rejected frames would be worse.

---

# 4. Rock detection

## 4.1 Candidate generation

Use corrected local height and a steep-face test similar to the successful v1 implementation.

At 448×252:

```python
positive = (
    (Hlocal >= 0.045) &
    (Xcorr >= 0.30) &
    (Xcorr <= 1.50) &
    valid
)
```

Apply:

- 3×3 median filtering of the height map.
- 3×3 morphological opening.
- 5×3 morphological closing.
- Eight-connected component labelling.

Avoid strong Gaussian smoothing. There is little spare spatial resolution on an 8 cm obstacle.

## 4.2 Component acceptance

Start with these thresholds:

| Feature | Threshold |
|---|---:|
| Connected positive pixels | ≥35 |
| Bounding-box width | ≥5 px |
| Bounding-box height | ≥5 px |
| Pixels exceeding 6 cm | ≥12 |
| Component 90th-percentile height | ≥6 cm |
| Height relative to neighbouring ground | ≥4.5 cm |
| Estimated physical width | ≥3 cm |
| Strong face columns | ≥4 |

For the steep-face test, examine each candidate vertically.

Look for two valid reconstructed points in the same column separated by 4–16 image rows, with:

\[
\Delta H \geq 0.04\text{ m}
\]

\[
|\Delta X| \leq 0.08\text{ m}
\]

\[
\frac{\Delta H}{\max(|\Delta X|,0.01)}\geq0.7
\]

This corresponds to an apparent slope of at least 35°.

Require four neighbouring columns to satisfy the test, or at least 25% of the component width for larger objects.

The lower sample should be closer to the surrounding ground height than the upper sample.

A rock that is 8 cm high with depth overestimated by 28% may appear only 3.5 cm high:

\[
0.24-1.28(0.24-0.08)=0.0352\text{ m}
\]

That is below the proposed 4.5 cm threshold. Include a second, weaker detection path.

### Weak rock candidate

Accept provisionally when:

- Local height ≥3 cm.
- At least 25 connected pixels.
- Strong face in at least four columns.
- A corresponding visible image edge or compact appearance feature exists.

Slow or stop for a weak candidate in the driving corridor. Require confirmation from the next valid frame before committing to an avoidance manoeuvre.

Do not wait for confirmation if it is already inside the stop zone.

## 4.3 Range estimation

The most useful feature for locating a rock is usually its **ground contact point**.

For each occupied image column:

1. Find the lowest pixel belonging to the positive component.
2. Search downward up to eight pixels for the transition back to ground.
3. Intersect that pixel ray with the ground plane.
4. Compare that range with the reconstructed object range.
5. Use the more conservative credible range.

```python
x_contact = Xground[v_bottom, u]
x_depth = np.percentile(Xcorr[component], 15)

x_obstacle = min(x_contact, x_depth)
```

Reject implausible contact estimates if the base is occluded, clipped by the image or clearly unsupported.

Allow approximately 15 cm longitudinal uncertainty when inserting the obstacle into the avoider.

The assumption that a rock's lowest visible boundary is its ground contact is much better than assuming its top lies on the ground.

For example, the top of a 10 cm rock at 1 m projects to a nominal ground intersection approximately 1.71 m away. Ground-projecting the whole detection would place it dangerously far away.

## 4.4 Rock occlusion shadows

A reconstructed notch behind a positive obstacle can be useful confirmation, but should never be required.

The model can invent a smooth continuation behind the rock, and a solar shadow does not necessarily correspond to a geometric occlusion.

Only use this cue to increase confidence in an existing candidate.

---

# 5. Crater detection

Use three weakly independent cues:

1. Negative ground-relative height.
2. A local depth interruption or visible inner wall.
3. A compact appearance feature consistent with a crater opening.

The first two depend on the same depth network and must not be treated as statistically independent evidence.

## 5.1 Negative-height candidates

```python
negative = (
    (Hlocal <= -0.040) &
    (Xground >= 0.35) &
    (Xground <= 1.60) &
    valid
)
```

Use `Xground` for the image region selection. The actual predicted depth of a depression can be much farther away than its near rim.

Apply a 5×3 closing followed by a 3×3 opening.

Initial component thresholds:

| Feature | Threshold |
|---|---:|
| Connected negative pixels | ≥45 |
| Bounding-box width | ≥12 px |
| Bounding-box height | ≥3 px |
| Pixels below −6 cm | ≥10 |
| Estimated opening width | 0.15–0.85 m |
| Negative contrast against side ground | ≥4 cm |
| Supporting side-ground strips | At least one, preferably both |

The 15 cm minimum width is a practical initial threshold to suppress small footprints. It explicitly leaves smaller holes inadequately protected. Reduce it if the test course contains dangerous smaller openings.

Do not enforce the 85 cm maximum as a clearance rule. A larger depression, missing reference ground or broad terrain break should result in a stop/unknown classification.

## 5.2 Depth interruption test

For a series of columns across the candidate, examine the change from near ground to the feature moving upward through the image.

Compare measured depth change against the change predicted for normal ground.

```python
E = Zcorr - Zground
```

For rows separated by 3–6 pixels:

```python
jump = E[v-4, u] - E[v, u]
```

Look for:

- Positive residual jump ≥0.12 m.
- Agreement in at least eight adjacent columns.
- Approximately common transition row, within ±5 pixels locally.
- Near-side ground residual below 3 cm in height.
- Negative-height support immediately beyond the transition.

At 1 m, a 4 cm negative-height residual corresponds to approximately 17 cm of additional optical depth. A 12 cm jump is therefore a reasonable starting threshold for a partly smoothed edge.

Where visible, a return to normal ground at the far side strengthens the classification.

Do not require a far-side return. A steep depression can conceal it.

## 5.3 Appearance detection

I would implement a simple grayscale detector alongside depth tonight.

Use the existing camera image downsampled to 448×252 or 672×378 and create a luminance image.

Avoid hue-based detection. NoIR colour shifts and changing sunlight make absolute colour rules unreliable.

Estimate local illumination:

```python
gray = gray.astype(np.float32) / 255.0

background = cv2.GaussianBlur(gray, (0, 0), 18)

darkness = (background - gray) / (background + 0.05)
```

Candidate pixels:

```python
dark = (darkness > 0.18) & ((background - gray) > 0.055)
```

This means approximately 18% relative darkening and at least 14 grayscale levels of absolute darkening.

Look for connected dark regions with:

- At least 60 pixels.
- Width ≥15 pixels.
- Height ≥4 pixels.
- Projected width 0.15–0.85 m.
- A supporting curved or transverse edge across at least 30% of the opening.
- Brighter surrounding sand on both sides where visible.

Use a Sobel gradient or Canny edge map on the grayscale image.

A circular opening on the ground usually appears flattened. Its image aspect ratio approximately scales as:

\[
\frac{\text{image width}}{\text{image height}}
\approx\frac{R}{h}
\]

At 1 m this gives an aspect ratio around 4.2, and at 1.5 m around 6.3.

Allow a broad range of approximately 1.3–12. This is a confidence feature, not a strict requirement.

An alternative is to project appearance pixels into a 1 cm-per-cell bird's-eye ground grid and check for compact, roughly circular regions there. That is geometrically cleaner, but optional for tomorrow.

### Why appearance matters

Dark interior shading, a bright far rim and local texture interruption may remain visible when the depth network predicts an entirely flat surface.

Conversely, a uniformly illuminated crater may have no useful dark region at all.

A darkness detector cannot independently establish that a hole exists.

## 5.4 Crater decision logic

| Evidence | Action |
|---|---|
| Negative height + depth interruption + appearance | Strong crater, stop and remember |
| Negative height + convincing depth interruption | Probable crater, stop and remember |
| Negative height + compact dark opening | Probable crater, stop and remember |
| Appearance only, strong compact opening in path | Stop and inspect |
| Depth interruption only, in path | Stop and inspect |
| Weak isolated negative residual | Track provisionally and slow |
| No evidence | No detected crater, clearance remains unproven |

For tomorrow, I would not automatically drive through an appearance-only candidate simply because a second depth frame fails to confirm it. Both frames can share the same model failure.

## 5.5 Where to place crater obstacles

**Place the obstacle at the near rim.**

Do not insert the predicted bottom depth, darkest point or far rim directly as a LaserScan return.

For each supported column:

1. Find the lowest row of the detected opening.
2. Locate the transition from normal foreground ground.
3. Ground-project that transition.
4. Estimate the near-rim position.
5. Extend a forbidden region behind it.

If the detected feature is clearly the far wall or far rim and the near rim cannot be located, subtract up to 0.50 m from its ground-projected range.

For a crater of uncertain extent, construct an occupied rectangle or sampled polygon:

```text
Near edge       estimated near rim − 0.15 m
Far edge        estimated near rim + 0.55 m
Left/right      observed opening ± 0.10 m
```

Sample the boundary and interior at approximately 4–5 cm spacing.

For a detected 45 cm opening, this produces a forbidden width of approximately 65 cm, before accounting for the vehicle footprint.

An isolated camera point at the crater centre is insufficient. The avoider could steer a wheel into the opening while successfully clearing its centre.

---

# 6. Resolution and timing

## 6.1 Resolution selection

| Model input | Inference | Approx. pipeline period | Principal concern |
|---|---:|---:|---|
| 448×252 | 907 ms | 0.96 s | Latency |
| 392×224 | 640 ms | 0.69 s | Unvalidated compromise |
| 336×182 | 380 ms | 0.43 s | Observed unstable ground fitting |
| 280×154 | 253 ms | 0.30 s | Small features and smoothing |

**Use 448×252 tomorrow.**

The reasons are:

- The depth behaviour has already been characterised.
- A crater at 1.5 m occupies around ten vertical pixels even at 448.
- The 336 model has already exhibited large ground-fit failures.
- Speed can be reduced for testing, whereas a missing crater cannot be recovered by faster inference.

I would benchmark 392×224 next. It may be the best eventual compromise.

If using a different aspect ratio, scale horizontal and vertical intrinsics separately or use a correctly calibrated letterbox transform.

## 6.2 Latency is greater than inference time

There are two separate delays:

1. A hazard enters the detectable region immediately after a frame is captured.
2. The next frame must be captured, processed and acted upon.

Use the following conservative initial budget:

| Contribution | Time |
|---|---:|
| Waiting for next depth capture | 1.05 s |
| Capture to processed decision | 1.50 s |
| Control and communication | 0.10 s |
| Braking | 0.20 s |
| **Total** | **2.85 s** |

Round to **3.0 s** for planning.

This assumes continuously successful frames. A failed frame must trigger a stop. Otherwise add another second for every additional missed frame.

If requiring two-frame confirmation before braking, add another approximately 1.05 s. That is why strong candidates must act on their first frame.

## 6.3 Required detection range

The front bumper is 8 cm ahead of the camera:

\[
0.31-0.23=0.08\text{ m}
\]

The existing stop boundary is therefore:

\[
R_{\mathrm{stop,camera}}=0.60+0.08=0.68\text{ m}
\]

Allow 15 cm positioning uncertainty.

To detect and stop while preserving the existing stop-zone margin:

\[
R_{\mathrm{required}}=0.68+0.15+3v
\]

| Driving speed | Travel in 3 s | Required detection distance from camera |
|---:|---:|---:|
| 0.05 m/s | 0.15 m | 0.98 m |
| **0.10 m/s** | **0.30 m** | **1.13 m** |
| 0.15 m/s | 0.45 m | 1.28 m |
| 0.20 m/s | 0.60 m | 1.43 m |
| 0.35 m/s | 1.05 m | 1.88 m |
| 0.60 m/s | 1.80 m | 2.63 m |
| 0.71 m/s | 2.13 m | 2.96 m |

At the current median speed, the camera has to reliably detect a low obstacle at approximately 1.9 m. The supplied measurements do not support that.

At maximum speed, this requirement is nearly 3 m, well outside the useful region.

These numbers are conservative requirements for preserving the existing avoidance margin. A rover might physically stop before collision with less distance, but the design should not routinely consume its entire avoidance margin.

## 6.4 Speed policy

Initial commissioning:

```python
V_CAMERA_MAX = 0.10
V_CAUTION = 0.05
```

Use actual measured vehicle speed for the watchdog and commissioning, not just PWM or requested speed.

```python
if vision_invalid or vision_stale:
    v_limit = 0.0
elif crater_in_corridor:
    v_limit = 0.0
elif uncertain_hazard_in_stop_zone:
    v_limit = 0.0
elif uncertain_hazard_in_corridor:
    v_limit = 0.05
else:
    v_limit = 0.10

v_command = min(v_lidar_command, v_limit)
```

Check that the motors can execute 0.10 m/s smoothly on loose sand. If static friction causes sudden bursts at 0.25 m/s, a nominal 0.10 m/s cap is ineffective.

After testing, derive the cap from the minimum demonstrated reliable acquisition distance:

\[
v_{\max}=\frac{R_{\mathrm{reliable}}-0.83}{3}
\]

For example:

| Demonstrated reliable range | Calculated maximum |
|---:|---:|
| 0.90 m | 0.023 m/s |
| 1.00 m | 0.057 m/s |
| 1.15 m | 0.107 m/s |
| 1.30 m | 0.157 m/s |
| 1.50 m | 0.223 m/s |

Round down and initially limit to 0.15 m/s.

Use the worse acquisition distance across rocks and craters. If craters are repeatedly missed regardless of range, there is no defensible autonomous speed based on this sensor.

---

# 7. Motion compensation and obstacle memory

## 7.1 Use capture timestamps

Every depth result needs:

```python
capture_time
result_time
camera_pose_at_capture
```

Use the camera sensor timestamp or exposure midpoint in the same clock domain as odometry.

Keep at least five seconds of timestamped lidar odometry. Interpolate position and unwrapped yaw at exposure time.

A one-second-old detection at 0.35 m/s is already displaced by 35 cm. At 0.71 m/s it is displaced by 71 cm.

A rover turning during inference could place a detection on entirely the wrong side of the vehicle.

For each point in the capture-time camera frame:

```python
p_base_capture = np.array([
    X + 0.23,
    Y
])

p_odom = R(yaw_capture) @ p_base_capture + xy_capture
```

At every avoider iteration:

```python
p_base_now = R(yaw_now).T @ (p_odom - xy_now)
```

Include full camera extrinsics if the mount has a measured lateral offset or yaw error.

Use the existing local odometry frame. This does not require walls or global localization.

On loose sand, check odometry quality carefully. If the lidar has insufficient surrounding structure for reliable translation estimation, the motion compensation and memory will also become unreliable. Gyro yaw cannot recover translation.

## 7.2 Prefer direct point integration

I would implement:

```python
camera_memory.add(points_odom, t_capture, kind, confidence)

camera_points = camera_memory.in_base_frame(current_pose)

points = merge(lidar_points, camera_points)

decision = avoid.decide(points)
```

Run the memory-to-base transformation at the existing avoider frequency, ideally 10–20 Hz.

The memory entries can contain:

```python
{
    "points": points_odom,
    "capture_time": t_capture,
    "last_seen": t_capture,
    "kind": "rock" or "crater" or "unknown",
    "confidence": confidence,
}
```

Suggested retention:

| Detection | Retention |
|---|---:|
| Weak unconfirmed rock | 2.5 s |
| Confirmed rock | 6 s |
| Crater | 10 s minimum |
| Hazard inside immediate footprint or blind zone | Retain until explicitly resolved or safely cleared |

Do not allow an obstacle immediately in front of a stationary rover to expire simply because the camera can no longer see it.

Clear confirmed hazards only when:

- The rover has safely passed them with adequate lateral clearance.
- They have been independently disproved from a valid viewpoint.
- The operator explicitly clears them.
- They are sufficiently far away and their normal memory time has expired.

If odometry resets or makes an implausible jump, invalidate the spatial memory and stop until the immediate surroundings are reassessed.

## 7.3 If `/scan_camera` is required

Generate a virtual scan from the motion-compensated obstacle memory each control cycle.

Use uniform angular bins, for example:

```python
angle_min = -np.pi
angle_increment = np.deg2rad(0.25)
num_bins = 1440
ranges = np.full(num_bins, np.inf)
```

For each current-frame point:

```python
theta = np.arctan2(Y, X)
r = np.hypot(X, Y)

i = int((theta - angle_min) / angle_increment)
ranges[i] = min(ranges[i], r)
```

Use `np.minimum.at` for the vectorised implementation.

Image columns are not uniformly spaced in bearing, so directly assigning column indices to equally spaced LaserScan beams introduces angular error.

A raw acquisition scan must carry its acquisition timestamp. The [ROS LaserScan message definition](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/LaserScan.html) specifies the acquisition time of the first ray. For a newly synthesized current-frame memory scan, use the current projection time and maintain the original observation ages separately.

The existing 0.8 s stale-data cutoff would discard many genuine raw 448-depth detections before they ever reach the avoider.

Do not solve that by simply replacing an old observation timestamp with the current time without motion compensation.

Direct point insertion avoids most of these complications.

## 7.4 Obstacle inflation

Use the actual rover footprint:

```text
Front      +0.31 m
Rear       −0.54 m
Left/right ±0.24 m
```

In addition, allow:

- 0.10 m camera lateral uncertainty.
- 0.15 m longitudinal uncertainty.
- Approximately 0.05 m extra wheel-to-crater margin.

For straight travel, a crater edge within approximately 0.39 m of the predicted centreline is relevant:

\[
0.24+0.10+0.05=0.39\text{ m}
\]

Use the existing footprint inflation if already implemented. Avoid counting the same vehicle half-width twice.

During curves, evaluate the swept footprint of the planned path.

### Particularly important for the rear bucket

The maximum radius of the outline about the lidar origin is:

\[
r=\sqrt{0.54^2+0.24^2}=0.591\text{ m}
\]

A spot turn can sweep the bucket through a circle almost 1.2 m in diameter.

If the rotation centre is approximately at `base_link`, reject an automatic spot turn when an inflated obstacle lies inside approximately 0.69–0.74 m of that centre. Use the measured rotation centre if it differs.

The forward camera does not observe the rear swept area, and the lidar does not see low hazards there.

For initial crater trials:

- Stop before the crater.
- Check remembered hazards against the turn sweep.
- Require operator confirmation of unobserved rear and side terrain.
- Turn.
- Wait for fresh valid depth results before driving forward.

A successful gyro turn within 3° establishes heading accuracy. It does not establish that the turn was collision-free.

---

# 8. Sand-specific failure modes

| Failure | Expected behaviour | Mitigation |
|---|---|---|
| Tilled furrows | Alternating positive and negative height | Local ground correction and face test |
| Wheel tracks | Long negative components | Shape and orientation checks, retain deep tracks as hazards |
| Footprints | Small crater-like features | Physical width, local depth and edge support |
| Loose mounds | Positive residual | Steep-face confirmation |
| Own shadow | Large dark region | Require geometry, detect image-fixed shadow patterns |
| Sun-cast shadows | False dark openings | Compare against depth and rim structure |
| NoIR pink cast | Colour thresholds fail | Grayscale and local contrast |
| Glare | Missing texture and erroneous depth | Exposure-quality gate |
| Uniform dry sand | Network hallucinates flat ground | Appearance cue, stop on uncertainty, operator supervision |
| Pitching on sand | Entire floor looks raised/depressed | Ground-fit validation and attitude compensation |
| Dust on lens | Persistent blurred features | Inspect and clean before runs |
| Wheel sinkage | Actual camera height decreases | Recheck loaded camera height on sand |
| Low sun | Exaggerated shadows | Test in both travel directions |
| Weak lidar odometry | Incorrect obstacle memory | Stop on unreliable pose estimates |

## 8.1 Furrows

For elongated components, estimate physical dimensions in the projected ground frame.

A feature longer than 0.60 m, narrower than 0.10 m and parallel to travel is likely a furrow or wheel track.

Downweight it only when its measured relief is shallow, approximately below 4 cm, and the surrounding terrain is consistent.

A deep wheel track may itself be dangerous to 125 mm wheels. Do not suppress it solely because it is elongated.

## 8.2 Shadows

An appearance-only shadow can create repeated false stops.

A useful discriminator is whether the feature remains at the same pixel location as the rover moves but fails to remain fixed in odometry coordinates.

Use this to reduce confidence in suspected self-shadow after approximately 0.15–0.20 m of measured translation.

Never mask a fixed rectangle at the bottom of the image. That is exactly where near obstacles appear.

## 8.3 Exposure and blur

Keep the current focus and shutter configuration:

- Manual lens position 12.
- Maximum exposure 20 ms.
- Prefer 5–10 ms in bright sunlight when feasible.
- Avoid automatic lens refocusing during operation.

At 0.10 m/s, 20 ms exposure corresponds to 2 mm of forward motion.

At 0.71 m/s, it corresponds to 14 mm.

During a 60°/s spot turn, 20 ms creates approximately 1.2° of angular smear, around six pixels at 448 resolution near image centre.

Do not use turning frames for new metric obstacle estimates until validated.

Initial exposure rejection thresholds within the driving corridor:

- More than 15% of pixels above 250.
- More than 25% below 8.
- Gross loss of sharpness relative to the stationary calibration image.

Validate these against actual outdoor images. Dark sand interiors must not automatically invalidate the entire image.

---

# 9. Should YOLO be used?

**Run the existing YOLO11n model in shadow mode during testing.**

It may ultimately be a better crater detector than monocular metric depth because it can recognise openings and rims without reconstructing the bottom.

However:

- It was trained mostly on simulation.
- It produced false positives on real concrete.
- It has not been tested on the relevant sand.
- Simulated crater appearance may differ substantially from hand-dug or naturally collapsed sand.

I would log:

```python
class_id
confidence
bounding_box
ground_projected_bottom
depth_support
appearance_support
```

Start with:

| YOLO confidence | Treatment during commissioning |
|---:|---|
| ≥0.70 | Flag for inspection |
| 0.40–0.70 | Record and compare with other cues |
| <0.40 | Log only |

These thresholds have no calibrated probability interpretation.

If testing shows that YOLO reliably detects craters the depth system misses, enable high-confidence YOLO detections as an additional stop trigger.

Do not use absence of a YOLO detection to clear a geometric hazard.

At 57 ms per inference, YOLO could provide significantly faster responses if it proves reliable. Run it sequentially with depth initially to respect the two-thread constraint and measure the resulting end-to-end latency.

Running it once per depth frame would add approximately 6% to the inference workload. Running it at 10 Hz concurrently with depth requires fresh power, timing and lidar performance measurements.

I would not spend tonight retraining either network.

---

# 10. Implementation structure

The simplest architecture is one vision worker and the existing avoider loop.

```text
Camera
  │
  ├── Latest image and exposure timestamp
  │
  ▼
Vision worker, two CPU threads maximum
  │
  ├── Depth inference
  ├── Existing alignment
  ├── Ground validation
  ├── Row correction
  ├── Rock components
  ├── Negative components
  ├── Grayscale appearance
  ├── Ground projection
  └── Capture-time transformation to odom
          │
          ▼
    Camera obstacle memory
          │
          ▼
Existing avoider, 10–20 Hz
  ├── Current odometry transformation
  ├── Merge lidar and camera points
  ├── Existing avoid.decide()
  ├── Camera speed limit and stop veto
  └── Motor command
```

Use a single latest-frame buffer. Do not queue captured frames behind inference.

Configure threading explicitly:

```python
import os

os.environ["OMP_NUM_THREADS"] = "1"
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["MKL_NUM_THREADS"] = "1"

import cv2
import numpy as np
import onnxruntime as ort

cv2.setNumThreads(1)

opt = ort.SessionOptions()
opt.intra_op_num_threads = 2
opt.inter_op_num_threads = 1
opt.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL

session = ort.InferenceSession(
    model_path,
    sess_options=opt,
    providers=["CPUExecutionProvider"],
)
```

Keep the other cores available for lidar and control. Avoid simultaneously running separate two-thread neural networks.

## 10.1 Main processing pseudocode

```python
def process_frame(frame, capture_time):
    depth = infer_depth(frame)
    Z, fit = align_existing(depth)

    if not fit.accepted:
        return invalid_result("ground fit")

    ratio = Z / Zground
    profile, stats = estimate_row_profile(ratio)

    if not ground_ok(fit, stats):
        return invalid_result("ground quality")

    Zc = Z / profile[:, None]

    X = Zc * forward
    Y = -Zc * a
    H = 0.24 - Zc * down

    H = cv2.medianBlur(H.astype(np.float32), 3)

    appearance = detect_dark_openings(frame)

    rocks = detect_rocks(
        H, X, Y, Zc, appearance
    )

    holes = detect_holes(
        H, Zc, Zground, appearance
    )

    hazards = rocks + holes

    pose = odom.interpolate(capture_time)

    if pose is None:
        return invalid_result("missing odom")

    if monotonic() - capture_time > 1.5:
        return invalid_result("late frame")

    for obj in hazards:
        points = project_and_inflate(obj)
        obj.points_odom = transform(points, pose)

    return valid_result(hazards, capture_time)
```

Avoidance loop:

```python
def control_tick():
    now = monotonic()
    pose = odom.current()

    memory.update_from_latest_result()
    memory.prune_safely(now, pose)

    camera_points = memory.to_base(pose)
    points = merge(lidar_points(), camera_points)

    cmd = avoid.decide(points)

    if not vision_healthy(now):
        return stop()

    if memory.crater_in_path(pose):
        return stop()

    if cmd.is_spot_turn:
        if not swept_area_clear(pose, memory):
            return stop()

    limit = 0.10

    if memory.uncertain_in_path(pose):
        limit = 0.05

    cmd.forward = min(cmd.forward, limit)

    return cmd
```

Use a watchdog independent of the vision worker. A frozen ONNX call must eventually cause the control loop to stop.

A valid 1 Hz pipeline with variable 1–1.5 s latency can legitimately have a last-valid-capture age above two seconds between results. Use both:

- A 1.5 s maximum individual result latency.
- A 3.0 s maximum age of the last valid capture.
- Immediate stop on an explicitly invalid frame.

Require valid vision before allowing the initial drive command.

## 10.2 Approximate code budget

Assuming the current alignment and odometry infrastructure are reusable:

| Module | Approximate lines |
|---|---:|
| Intrinsics and projection maps | 25 |
| Row residual correction and fit validation | 40 |
| Rock components | 45 |
| Crater components | 45 |
| Appearance detector | 30 |
| Projection and obstacle inflation | 30 |
| Odometry transformation and memory | 45 |
| Avoider integration and watchdog | 25 |
| Logging | 15 |
| **Total** | **300** |

Use OpenCV connected components if available, which it appears to be from the previous YOLO deployment. Avoid introducing an additional large dependency.

---

# 11. Motors-off test protocol

The purpose is to establish whether the proposed detector works on the actual sand before relying on it for motor commands.

## 11.1 Preparations

- Physically disable motor power.
- Leave the Pi, camera, lidar, odometry and STM32 communication running.
- Load the rover normally so that wheel sinkage is representative.
- Measure actual camera height and pitch on sand.
- Mark the camera's vertical ground projection.
- Measure all detection distances from that mark.
- Record camera images, raw depth, corrected depth, height maps, ground-fit statistics, detections, memory points and the motor commands that would have been issued.

Keep tape measures and bright markers outside the camera's detection region while recording. Otherwise the model may detect the measuring equipment.

Display an overlay containing:

- Green ground samples.
- Red rock pixels.
- Blue depression pixels.
- Yellow appearance-only candidates.
- Projected obstacle outlines.
- Current stop and steer zones.
- Capture age.
- Ground validity.
- Proposed speed.

## 11.2 Stage A — Empty sand baseline

Record at least 60 processed frames per condition.

| Condition | Frames |
|---|---:|
| Flat undisturbed sand | 60 |
| Freshly tilled sand | 60 |
| Furrows along travel | 60 |
| Furrows across travel | 60 |
| Rover shadow in front | 60 |
| Footprints and shallow tracks | 60 |
| Bright sun or glare | 60 |
| **Total** | **420** |

Change viewpoint several times within each condition. Sixty nearly identical stationary frames do not provide sixty independent examples.

Initial pass criteria:

- Ground fit accepted on at least 95% of ordinary traversable sand frames.
- No gross half-scale frame accepted as valid.
- Median corrected ground height within ±1.5 cm.
- 90th-percentile absolute corrected height below 3 cm.
- Fewer than 1% of clear frames generating false stop candidates.
- No persistent false obstacle lasting more than three consecutive valid frames on genuinely clear ground.

If the real sand rejection rate remains near 31%, record the system as operationally unsuitable for continuous autonomous driving at this stage.

## 11.3 Stage B — Rock tests

Use at least five physical rocks or realistic objects:

| Object | Height | Approximate width |
|---|---:|---:|
| Small | 8 cm | 8 cm |
| Small broad | 8 cm | 15 cm |
| Medium | 10 cm | 12 cm |
| Large | 15 cm | 15–20 cm |
| Upper limit | 25–27 cm | 20–30 cm |

Include sand-coloured, dark, rounded and angular examples.

Test distances:

```text
1.80, 1.50, 1.30, 1.15, 1.00,
0.80, 0.68, 0.50, 0.40 m
```

Test lateral positions:

```text
0.00, −0.22, +0.22 m
```

Add passes around ±0.35 m to verify near-wheel clearance and false avoidance.

At each placement record five valid frames. Repeat critical distances under different lighting.

Measure:

- First detection distance.
- Percentage of frames detected.
- Reconstructed height.
- Estimated ground contact distance.
- Lateral position error.
- Whether `avoid.decide()` would stop or steer correctly.
- Whether any thin object is reconstructed implausibly far away.

Critical pass criteria for 0.10 m/s:

- Every in-path rock detected by 1.15 m during each approach.
- At least 95% frame detection between 0.50 and 1.15 m.
- No two consecutive valid-frame misses in the critical range.
- No dangerous range overestimate greater than 15 cm after conservative projection.
- Lateral error ≤10 cm for at least 95% of detections.
- All central rocks inside the stop zone generate a stop.

A missing 8 cm sand-coloured rock is a failure of the requested capability, even if all larger objects pass.

## 11.4 Stage C — Crater tests

Dig real openings in the actual tilled sand. Measure the resulting geometry after the sand has settled.

| Opening | Depth | Shape |
|---:|---:|---|
| 40 cm | 10 cm | Gradual bowl |
| 40 cm | 15 cm | Steeper sides |
| 45 cm | 20 cm | Irregular rim |
| 50 cm | 25–30 cm | Deepest stable opening |
| 25–30 cm | 10–15 cm | Smaller challenge case |

Do not assume a nominally vertical 30 cm wall remains vertical in dry sand. Record actual opening dimensions, bottom visibility and rim collapse.

Test near-rim distances:

```text
1.80, 1.50, 1.30, 1.15, 1.00,
0.80, 0.68, 0.50, 0.40 m
```

Test centre offsets:

```text
0.00, ±0.20, ±0.35 m
```

Include:

- Sun behind rover.
- Sun facing rover.
- Side lighting.
- Own shadow covering crater.
- Smooth shallow bowl with minimal shadow.
- Opening surrounded by footprints.
- Crater with a raised excavated rim.
- Crater without a raised rim.

For every run record which detector fired:

```text
negative height
depth discontinuity
appearance
YOLO
combined decision
```

Initial pass criteria:

- Every 40–50 cm hazardous opening intersecting the wheel path requests a stop by 1.15 m.
- No false clearance of a crater in the 0.50–1.15 m interval.
- Estimated conservative near rim never more than 15 cm behind the true near rim.
- Forbidden polygon covers the true wheel-intersecting opening.
- No automatic turn through an occupied swept area.

The smooth, shallow, minimally shadowed crater is particularly important. A system that detects only black holes in bright sunlight has not demonstrated general crater detection.

## 11.5 Stage D — Motion replay

Static tests do not validate latency compensation.

With motor power disconnected, manually push the rover or move it on a suitable platform through a marked course at approximately:

```text
0.05, 0.10, 0.15, 0.35 m/s
```

Keep the test controlled and stop the rover physically before the opening.

Run the real inference pipeline during movement. Record independently measured position along the course.

Perform at least ten approaches per critical obstacle type at the intended operating speed.

Check:

1. Capture-time pose is available.
2. The obstacle stays approximately fixed in odometry coordinates.
3. Current-frame obstacle distance decreases with actual movement.
4. The commanded stop occurs before the required boundary.
5. The obstacle remains in memory after leaving the image.
6. The avoider does not suddenly accelerate when a depth frame disappears.

Also manually rotate the rover approximately 45° and 90° after detection.

The remembered hazard should remain in the same physical location.

Pass criteria:

| Metric | Required |
|---|---:|
| Compensated position error, 95th percentile | ≤10 cm |
| Maximum dangerous longitudinal error | ≤15 cm |
| Processing latency, 95th percentile | ≤1.3 s |
| Maximum accepted latency | ≤1.5 s |
| Capture interval under normal load | ≤1.05 s target |
| Stale detection disappearance near bumper | Zero instances |
| Missed stop commands on critical approaches | Zero |

If actual capture intervals or latencies exceed the budget, recalculate the speed limit using the measured worst-case values.

## 11.6 Stage E — Fault injection

With motors still disconnected:

- Disconnect the camera.
- Freeze the vision worker for five seconds.
- Feed an old frame.
- Deliberately reject the ground fit.
- Inject a half-scale depth map.
- Remove odometry history.
- Simulate an odometry reset.
- Rotate during inference.
- Place a rock inside the camera blind zone after establishing memory.
- Introduce a lidar obstacle where the camera predicts free ground.

Expected outcomes:

| Fault | Expected action |
|---|---|
| Camera lost | Watchdog stops |
| Worker frozen | Stop within watchdog limit |
| Old frame | Reject |
| Bad alignment | Immediate stop |
| Half-scale depth | Reject |
| Missing odometry | Reject moving-frame integration and stop |
| Odometry reset | Stop and reassess |
| Remembered near rock | Continues blocking travel |
| Lidar-only obstacle | Remains active |

A camera processing thread must never be able to block the existing lidar control loop.

## 11.7 Interpreting the results

Zero misses in a small test set is a commissioning gate, not a demonstrated safety guarantee.

Even 30 independent successful trials with zero failures give an approximate one-sided 95% upper failure-rate bound of 9.5%. With 100 independent trials it is about 3%.

Repeated frames from the same stationary crater are highly correlated.

The motors-off test can verify perception, timing, memory and proposed commands. It cannot verify actual braking, sand slip, minimum controllable speed or the physical turning sweep. Those require separate supervised powered tests on clear ground before approaching real hazards.

---

# 12. What I would deploy tomorrow

## Implement tonight, in priority order

1. **Capture-time timestamps and latest-frame processing.**
2. **448-depth inference with existing known-pitch alignment.**
3. **Ground-fit rejection and watchdog stop.**
4. **Row-wise correction of systematic ground bias.**
5. **Positive height plus steep-face rock detection.**
6. **Negative height plus depth interruption detection.**
7. **Grayscale crater appearance detection.**
8. **Conservative ground projection and odometry memory.**
9. **Direct integration with `avoid.decide()`.**
10. **0.10 m/s speed cap and crater stop veto.**
11. **Diagnostic overlay and logging.**
12. YOLO shadow-mode comparison if time permits.

I would leave network retraining, complex semantic segmentation, dense mapping and automatic crater circumnavigation for later.

## Deployment decision

| Test outcome | Permitted initial operation |
|---|---|
| Rocks and craters pass at 1.15 m | Supervised 0.10 m/s trials |
| Both pass reliably at 1.30 m | Consider supervised 0.15 m/s after powered braking tests |
| Reliable acquisition only at 1.00 m | Approximately 0.05 m/s maximum |
| Rocks pass, craters unreliable | Rock assistance only, operator responsible for crater avoidance |
| Ground fit frequently invalid | Stationary inspection or supervised stop-and-look operation |
| Odometry unreliable | Stop between observations, no reliance on moving obstacle memory |
| Craters missed even at close range | No autonomous travel on uninspected crater terrain |

## Fallback when monocular depth fails

For tomorrow, the practical fallback is **supervised stop-and-look driving**:

1. Stop completely.
2. Acquire two valid depth frames and inspect appearance.
3. Have the operator verify the intended ground corridor.
4. Advance a short controlled increment, initially 10–15 cm.
5. Stop and repeat.

A previously identified hazard must remain remembered throughout this process.

For a later hardware revision, I would prioritise a downward-looking short-range depth sensor or stereo camera covering both wheel tracks, with sufficient look-ahead to stop. A single centreline ToF beam can still miss a crater under one wheel, and outdoor sunlight performance needs testing.

**Bottom line:** the current camera and Pi are plausible for useful low-rock assistance at approximately 0.10 m/s. The measured depth errors, crater occlusion geometry and low update rate make dependable autonomous crater avoidance substantially harder. The sensible deployment tomorrow is a conservative obstacle-adding camera system with explicit uncertainty stops, persistent near-hazard memory and operator supervision.