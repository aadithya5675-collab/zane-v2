### 1. Geometry, Ground Footprint & Pitch Sensitivity

For camera height $h$ above flat ground, optical-axis depression $\theta$ (downward positive), horizontal half-FoV $\alpha_h$ ($\text{HFOV}/2$), and vertical half-FoV $\alpha_v$ ($\text{VFOV}/2$), a pixel at vertical angle $\phi \in [-\alpha_v, +\alpha_v]$ below the optical axis has depression $\beta = \theta + \phi > 0$ and intersects flat ground at:
$$x(\beta) = h \cot(\beta), \qquad r(\beta) = \frac{h}{\sin(\beta)}, \qquad W(\beta) = 2\big(x(\beta)\cos\theta + h\sin\theta\big)\tan\alpha_h$$

With `1536x864` crop and $f_x = 982\text{ px}$: $\alpha_h = \arctan\!\left(\frac{1536}{2\cdot 982}\right) = 38.03^\circ$ ($\text{HFOV}=76.1^\circ$), and using $\text{VFOV}=46^\circ$ ($\alpha_v = 23^\circ$; pinhole $f_y=982$ gives $47.5^\circ$):

| Feature ($h = 0.24\text{ m},\,\theta = 45^\circ$) | Depression $\beta$ | Ground Dist $x$ | Slant Range $r$ | Footprint Width $W$ |
| :--- | :---: | :---: | :---: | :---: |
| **Near edge** (bottom row) | $68^\circ$ | **0.097 m** | 0.259 m | 0.37 m |
| **Optical center** | $45^\circ$ | **0.240 m** | 0.339 m | 0.53 m |
| **Far edge** (top row) | $22^\circ$ | **0.594 m** *(0.62 m @ 47.5°)* | 0.641 m | 0.92 m |

* **Where the 3 ToF spots land (at $h=0.24\text{ m}, \theta=45^\circ$):**
  * **Center ToF:** $(x,y) = (0.24\text{ m}, 0)$, $r = 0.339\text{ m}$.
  * **Left/Right ToFs** (if yawed $\pm\psi$ about vertical $Z$ then pitched $45^\circ$): $(x,y) = (0.24\cos\psi,\,\pm 0.24\sin\psi)$, $r = 0.339\text{ m}$. (If pitched $45^\circ$ then panned $\pm\psi_h$ in the camera horizontal plane: $x = 0.24\text{ m}$, $y = \pm 0.339\tan\psi_h$, $r = 0.339/\cos\psi_h$.)
* **Is $45^\circ$ at $h = 0.24\text{ m}$ sensible?** **No.** At $0.2\text{ m/s}$ and 2–5 Hz inference (0.2–0.5 s latency + braking/skid-steer turn clearance), $x_{\text{far}} = 0.59\text{ m}$ from the camera (even less from the front bumper) leaves almost zero reaction margin and cannot frame a 0.5 m crater before the wheels reach the rim. Similarly, ToF spots at $x = 0.24\text{ m}$ provide no lookahead and cluster in the bottom of the image rather than spanning the depth range.
* **Recommended camera mount (for 1.0–1.5 m lookahead):**
  * **Option A (keep $h=0.24\text{ m}$, reduce tilt to $\theta = 32^\circ$):** $x_{\text{near}} = 0.17\text{ m}$, $x_0 = 0.38\text{ m}$, $x_{\text{far}} = 1.51\text{ m}$, $W(1.5\text{ m}) = 2.19\text{ m}$. Downside: grazing angle at $1.5\text{ m}$ is shallow ($\beta = 9^\circ$), hiding crater floors behind near rims.
  * **Option B (best geometry — raise camera to $h = 0.40\text{ m}$, tilt $\theta = 35^\circ$):** $x_{\text{near}} = 0.25\text{ m}$, $x_0 = 0.57\text{ m}$, $x_{\text{far}} = 1.88\text{ m}$, $W(1.5\text{ m}) = 2.28\text{ m}$, and $\beta(1.5\text{ m}) = 14.9^\circ$.
  * **Option C (firmware mode switch, free FoV boost):** On the IMX708, `1536x864` is a central $3072\times 1728$ crop ($2/3$ FoV). Switching `libcamera` to **`2304x1296`** (full-sensor $2\times 2$ binned, $\sim 102^\circ\text{ H} \times 67^\circ\text{ V}$) and downscaling to `252x448` keeps Depth Anything V2 runtime unchanged while giving $x_{\text{far}} = 1.18\text{ m}$ at $(h=0.24\text{ m}, \theta=45^\circ)$ or $x_{\text{far}} = 2.34\text{ m}$ at $(h=0.35\text{ m}, \theta=42^\circ)$ (at $1.5\times$ lower angular resolution per pixel).
* **Pitch sensitivity:**
  $$\frac{\partial x}{\partial \theta} = -\frac{h}{\sin^2\beta} = -\frac{x^2 + h^2}{h}, \qquad \Delta z_{\text{uncomp}}(x) \approx x\,\Delta\theta$$
  * Footprint swing for $\Delta\theta = \pm 3^\circ$ ($\pm 0.0524\text{ rad}$): $\pm 0.09\text{ m}$ at $x=0.59\text{ m}$ ($h=0.24\text{ m}$), vs. **$\pm 0.50\text{ m}$** at $x=1.5\text{ m}$ ($h=0.24\text{ m}$) or **$\pm 0.32\text{ m}$** at $x=1.5\text{ m}$ ($h=0.40\text{ m}$).
  * Uncompensated height bias: **$\pm 5.2\text{ cm}$ at $1.0\text{ m}$** and **$\pm 7.9\text{ cm}$ at $1.5\text{ m}$** for just $3^\circ$ pitch over sand ripples—comparable to the rocks/crater rims you want to detect. You *must* either fit the ground plane per frame or de-tilt using the MPU6050 attitude estimate.

---

### 2. Detecting Small Rocks & Craters from a Downward Camera

#### Ground-Plane + Height Residual Pipeline (Recommended Core)
1. **Metric vs. Relative Depth:** **Do not rely on raw Metric-Outdoor-Small outputs uncalibrated.** Metric heads have strong scene/horizon priors trained on upright road scenes; tilting down $35^\circ\text{–}45^\circ$ at close range ($0.3\text{–}1.8\text{ m}$) shifts the depth distribution out-of-domain, creating affine scale+shift drift. Instead, treat Depth Anything V2 ([arXiv:2406.09414](https://arxiv.org/abs/2406.09414), [GitHub](https://github.com/DepthAnything/Depth-Anything-V2)) as **inverse/relative depth** $d_{\text{rel}}(u,v)$ (or metric output treated as up-to-affine) and solve an affine fit $Z_{\text{cam}} = s\,d_{\text{rel}} + t$ (or $1/Z_{\text{cam}} = a\,d_{\text{rel}} + b$ if using inverse depth) anchored to the ToF points + known flat-ground geometry (see §3).
2. **IMU-Aided Ground-Plane RANSAC:** Back-project $(u,v,Z_{\text{cam}})$ into camera 3D, rotate by MPU6050 roll/pitch $(\phi,\theta)$ into a gravity-leveled frame (optional if fitting locally, critical to reject steep walls as "ground"), and run RANSAC constrained to normal $\mathbf{n}$ within $\sim 15^\circ$ of vertical $\hat{\mathbf{z}}$. Signed height residual above the plane:
   $$h_{\text{res}}(\mathbf{p}) = \mathbf{n}\cdot\mathbf{p} + d$$
   * **Positive obstacles (rocks):** $h_{\text{res}} > +\tau_{\text{pos}}$ (e.g., $+0.04\text{ to }+0.06\text{ m}$, tuned below belly clearance).
   * **Negative obstacles (craters/ditches):** $h_{\text{res}} < -\tau_{\text{neg}}$ (e.g., $-0.05\text{ m}$).

#### Why Pure Height Thresholding Fails on Craters & Relevant Literature
Depth maps from monocular networks (and shallow-angle stereo/lidar) systematically **smooth over steep craters** or fail to observe the occluded bottom behind the near lip:
* **Matthies & Rankin (IROS 2003, JPL)** — [*Negative Obstacle Detection by Thermal Signature*](https://ntrs.nasa.gov/api/citations/20060043782/downloads/20060043782.pdf): Proves the fundamental geometry bottleneck: the visible angular subtense of a negative obstacle drops rapidly with range ($O(1/x^2)$), so a crater's interior is occluded behind its near lip until very close.
* **Larson & Trivedi (ITSC 2011)** — [*Lidar Based Off-Road Negative Obstacle Detection and Analysis*](https://doi.org/10.1109/ITSC.2011.6083105) (NODR): Combines **missing-data / occlusion gaps** between the near lip and far wall with range-jump features and an SVM classifier rather than relying on seeing the hole floor.
* **Morton & Olson (IROS 2011)** — [*Positive and Negative Obstacle Detection using the HLD Classifier*](https://arxiv.org/abs/1110.2280) *(or via [UMich PDF](https://april.eecs.umich.edu/pdfs/morton2011iros.pdf) — exact IROS 2011 citation)*: Uses **Height, Length, and Density (HLD)** in a grid so sparse/missing returns (low point density behind a lip) and negative height jumps unify positive and negative obstacle classification.
* **Sinha & Papadakis (Robotica 2013)** — [*Mind the gap: Detection and traversability analysis of terrain gaps using LIDAR for safe robot navigation*](https://doi.org/10.1017/S0263574713000349): Uses morphological gap detection and local PCA surface-normal/eigenvalue features on range images to flag non-traversable depressions and rim discontinuities.
* **Prompt Depth Anything (CVPR 2025)** — [arXiv:2412.14015](https://arxiv.org/abs/2412.14015) / [PromptDA](https://github.com/DepthAnything/PromptDA): Shows that conditioning Depth Anything on sparse metric prompts recovers sharp metric boundaries—though its full decoder is too heavy for Pi 5 CPU, its **sparse-anchored affine alignment** principle applies directly.

#### Practical Multi-Cue Crater Detector for Your Pi 5
1. **Depth-Discontinuity / Rim-Slope Cue:** Compute vertical depth gradient $\partial Z_{\text{cam}} / \partial v$ along image columns. On flat sand, $Z_{\text{cam}}(v)$ increases smoothly and monotonically upward; at a **crater near-rim**, $Z_{\text{cam}}$ jumps sharply larger ($\Delta Z > \Delta Z_{\text{expected}} + \tau$) or $h_{\text{res}}$ drops sharply negative, followed by a rising far inner wall ($\mathbf{n}_{\text{local}}$ tilted toward the camera).
2. **2D Image / No-Depth Cues (Fast & Complementary on M-sand):**
   * **Shadow / Rim-Edge Cue:** Under sunlight or rover LEDs, craters exhibit a dark crescent shadow inside the near wall paired with a bright sunlit far inner rim (and an elliptical edge contour). Simple CLAHE + adaptive thresholding / Laplacian-of-Gaussian on the ROI gives zero-latency candidate masks to confirm ambiguous depth dips.
   * **Lightweight 2D Detector (e.g., YOLOv8n / YOLO11n-seg int8):** Note that **NoIR** imagery loses RGB color contrast on M-sand, making craters look flatter under diffuse light, while direct sun creates hard shadows that confuse monocular depth (Depth Anything V2 sometimes hallucinates dark shadows as holes!). Training a tiny `320x320` int8 YOLO detector/segmenter on your arena craters provides semantic disambiguation between *shadow of a boulder* vs. *crater bowl*. *(If running alongside Depth Anything V2 on Pi 5 CPU, alternate frames or run YOLO at 2 Hz on a separate core.)*

---

### 3. Using the 3 ToF Sensors (Fusion, Negative Obstacles & Hardware Choice)

#### A. Per-Frame Scale & Shift Anchoring of Monocular Depth
Project each ToF ray $(i \in \{1,2,3\})$ via known extrinsic calibration $\mathbf{T}_{\text{cam}\leftarrow\text{tof}_i}$ into camera image pixels $(u_i, v_i)$ and compute its expected camera-frame $Z_{\text{tof}, i}$ (averaging a small $5\times 5$ pixel patch around $(u_i,v_i)$ in the depth map to suppress single-pixel noise, weighted by ToF signal/status validity).
* With **3 ToF points** at **different forward distances** (see mounting below), solve regularized weighted least squares (or Ridge) for affine $(s, t)$:
  $$\min_{s > 0,\,t} \sum_{i=1}^{3} w_i \big(s\,d_{\text{rel}}(u_i,v_i) + t - Z_{\text{tof},i}\big)^2 + \lambda_{\text{reg}}\big((s - s_{\text{prev}})^2 + t^2\big)$$
  *(With only 3 collinear or nearly equidistant points, an unregularized $(s,t)$ fit is ill-conditioned! Either **span 2–3 distinct depths** across the 3 ToFs, or fix shift $t=0$ / use temporal EMA on $(s,t)$ with median-scale $s = \text{median}(Z_{\text{tof},i}/d_{\text{rel},i})$ when depth spread is small.)*
* If a ToF spot falls inside a crater or on a rock, it *still* gives a valid metric anchor for $Z_{\text{cam}}$ at $(u_i,v_i)$—only invalid/saturated readings (`status != OK`) should be dropped ($w_i=0$).

#### B. Direct Negative-Obstacle & Rock Guardrail
Compare each ToF measured slant range $r_i$ against the expected flat-ground range $r_{\text{exp},i}(\phi_{\text{imu}}) = \frac{h_{\text{tof},i}}{\sin(\theta_{\text{tof},i} + \Delta\theta_{\text{imu}})}$:
$$\Delta h_i = (r_{\text{exp},i} - r_i)\sin(\theta_{\text{tof},i} + \Delta\theta_{\text{imu}})$$
* $\Delta h_i > +0.05\text{ m}$ ($r_i < r_{\text{exp},i}$): **positive obstacle** (rock) at $\sim 50\text{ Hz}$ even when Depth Anything V2 lags!
* $\Delta h_i < -0.06\text{ m}$ ($r_i > r_{\text{exp},i}$, or sudden target-loss/out-of-range): **negative obstacle / crater drop-off**.

#### C. Sensor Comparison (Datasheets & M-Sand Sunlight Reality)

| Metric | **VL53L0X** ([DS11555](https://www.st.com/resource/en/datasheet/vl53l0x.pdf)) | **VL53L1X** ([DS12385](https://www.st.com/resource/en/datasheet/vl53l1x.pdf)) | **VL53L5CX** ([DS13754](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf)) | **Benewake TFmini-S** ([Benewake](https://en.benewake.com/)) |
| :--- | :---: | :---: | :---: | :---: |
| **Max Range (Dark)** | 2.0 m | 4.0 m | 4.0 m | 12 m (90%), 7 m (10%) |
| **Sunlight Performance** | **Poor** (<0.5 m in bright sun) | **Weak in Long mode** (~0.73 m @ 200 kcps/SPAD; ~1.35 m in Short mode) | **Better (dToF histogram):** ~1.4–1.7 m (4×4) / ~1.1 m (8×8) @ 5 klux white; ~0.95 m @ 17% gray | **Best: rated to 70 klux** (850 nm VCSEL, narrow optics) |
| **FoV** | $25^\circ$ | $27^\circ$ (programmable ROI) | $45^\circ\times 45^\circ$ ($63^\circ\text{–}65^\circ$ diag), **8×8 or 4×4 zones** | **$2^\circ$** (tight spot) |
| **Spot @ 1.0 m** | ~0.44 m | ~0.48 m (full ROI) | ~0.10 m per zone (8×8) | **~0.035 m (3.5 cm)** |
| **Interface & Addr** | I²C 400 kHz (`0x29`), XSHUT | I²C 400 kHz (`0x29`), XSHUT | I²C 1 MHz (`0x52` / `0x29`), LPn/XSHUT | UART (115200) or I²C (`0x10`) |

* **Verdict:**
  * **Drop VL53L0X** immediately (blinds in sunlight on sand).
  * **Outdoors in sunlight:** **TFmini-S** (70 klux immunity, 3.5 cm spot at 1 m so it resolves small crater rims without averaging across a 48 cm cone!). Caveat: TFmini-S has **no XSHUT pin**—put 3 TFmini-S units on separate UARTs (Pi 5 has multiple hardware UARTs/USB-UARTs) or change their I²C addresses (`0x10`, `0x11`, `0x12`) permanently in flash via UART/I²C command before connecting all three to one I²C bus.
  * **Indoors / shaded competition arena:** **VL53L5CX** is vastly superior to VL53L1X because **3× VL53L5CX in 4×4 or 8×8 mode gives 48–192 depth anchors** across the image instead of 3 single spots (enough to fit $s,t$ cleanly AND detect craters directly via 8×8 slope breaks!). Use 3 Pi GPIO pins on the **LPn/XSHUT** pins: pull all LOW at boot, raise one by one, assign unique I²C addresses (`0x2A`, `0x2B`, `0x2C`), then keep all HIGH. (Note: VL53L5CX requires uploading ~84 KB firmware over I²C at every boot—takes <1 s at 1 MHz I²C.)

#### D. Recommended ToF Mounting Angles
Do **not** point all three at $45^\circ$ down ($x=0.24\text{ m}$). Instead:
* **If using 3× single-point (TFmini-S or VL53L1X):** Point **Center** steeper ($\theta = 30^\circ\text{–}35^\circ$, landing at $x \approx 0.6\text{–}0.7\text{ m}$ if $h=0.40\text{ m}$) and **Left/Right** shallower and splayed ($\theta = 20^\circ\text{–}25^\circ$, yaw $\pm 18^\circ\text{–}22^\circ$, landing at $x \approx 0.9\text{–}1.1\text{ m}$, $y \approx \pm 0.35\text{–}0.40\text{ m}$). This gives both **early left/center/right hazard gating** AND **two distinct depth ranges** to condition the $(s,t)$ affine fit.
* **If using VL53L5CX:** Even **1–2 sensors** pitched at $\theta = 30^\circ\text{–}35^\circ$ cover a $45^\circ \times 45^\circ$ grid spanning roughly $x \in [0.25\text{ m}, 2.0\text{ m}]$ at $h=0.40\text{ m}$.

---

### 4. Mapping Craters Without Wheel Encoders (ROS 2 Jazzy on Pi 5 CPU)

* **Odometry reality (rf2o + MPU6050):** `rf2o_laser_odometry` ([MAPIRlab/rf2o_laser_odometry](https://github.com/MAPIRlab/rf2o_laser_odometry), ROS 2 port e.g. [Adlink-ROS/rf2o_laser_odometry](https://github.com/Adlink-ROS/rf2o_laser_odometry)) only sees boulders/walls at 0.27 m height. In an open sand arena with sparse walls/boulders—or in bright sun where RPLIDAR A2M8 drops points—`rf2o` drifts or stalls (`scan` degeneracies), and **skid-steer turning** causes heavy IMU yaw/drift coupling. Fuse `rf2o` linear velocity + MPU6050 yaw-rate/attitude via `robot_localization` EKF (`odom` frame), and expect **local map consistency only over ~1–3 m / ~5–15 s** without loop closure.
* **Feasibility of `elevation_mapping` / `grid_map` on ROS 2 Jazzy (Pi 5 CPU):**
  * [`leggedrobotics/elevation_mapping_cupy`](https://github.com/leggedrobotics/elevation_mapping_cupy) ([docs](https://leggedrobotics.github.io/elevation_mapping_cupy/)) is the maintained ROS 2 Jazzy package, **but requires an NVIDIA CUDA GPU** (unusable on Pi 5).
  * [`ANYbotics/elevation_mapping`](https://github.com/ANYbotics/elevation_mapping) and [`leggedrobotics/traversability_estimation`](https://github.com/leggedrobotics/traversability_estimation) are ROS 1 packages (only unofficial community ROS 2 forks exist, and full Kalman-filtered raycasting on dense depth clouds is heavy on Pi 5 CPU alongside Depth Anything V2).
  * [`ANYbotics/grid_map`](https://github.com/ANYbotics/grid_map) **has native ROS 2 Jazzy binaries** (`ros-jazzy-grid-map`) and is very light as a data container/costmap bridge (`grid_map_costmap_2d`).
  * [`SteveMacenski/spatio_temporal_voxel_layer`](https://github.com/SteveMacenski/spatio_temporal_voxel_layer) (`ros-jazzy-spatio-temporal-voxel-layer`) and `nav2_costmap_2d::VoxelLayer` run cleanly on CPU in Jazzy for positive obstacles, though standard 2D costmaps need **negative-obstacle points explicitly projected as pseudo-obstacle points** (since an empty cell below the floor isn't marked unless you publish crater cells as `PointCloud2` obstacle points!).
* **Recommended Architecture (Rolling Local Hazard Map vs. Polar Scan):**
  1. **Primary (for 1-week competition reliability): Per-frame Hazard Polar Scan / Local Costmap Injection.** Convert positive ($h_{\text{res}} > +\tau_{\text{pos}}$) and negative ($h_{\text{res}} < -\tau_{\text{neg}}$ or rim-jump) pixels into a synthetic `sensor_msgs/LaserScan` (taking minimum range per azimuth bin $\Delta\psi \approx 1^\circ\text{–}2^\circ$) OR a downsampled `PointCloud2` of hazard cells fed to your reactive avoider / Nav2 costmap. **Zero odometry drift sensitivity**!
  2. **Lightweight Crater Memory (if mapping craters is scored/required):** Maintain a small **rolling robot-centric 2.5D grid** (e.g., $4\text{ m}\times 4\text{ m}$ at $0.05\text{ m}$ resolution = $80\times 80$ cells, implemented directly with NumPy or `grid_map` in C++) updated at 2–5 Hz using `rf2o`+IMU `odom` with **exponential decay / confidence weighting** ($\propto 1/r^2$) so old drifted crater estimates fade out after ~10–15 s.

---

### 5. Training / Fine-Tuning Data Strategy

| Data Source | Use Case | Notes & Links |
| :--- | :--- | :--- |
| **Own Rover Self-Supervised (ToF + Plane)** | **Scale calibration & tiny 2D crater/rock detector** | Log synchronized PiCam + 3×ToF + IMU + 2D LiDAR driving over flat M-sand, rocks, and hand-dug craters. Known flat-ground geometry provides dense pseudo-GT depth $Z_{\text{plane}}(u,v)$ on flat runs; ToFs give metric GT on rocks/craters. |
| **AI4Mars (NASA/JPL)** | Soil/sand/bedrock/rock semantic pretraining | [NASA Data Portal](https://data.nasa.gov/dataset/ai4mars-a-dataset-for-terrain-aware-autonomous-driving-on-mars) · [Zenodo](https://zenodo.org/records/15995036) · [Hugging Face](https://huggingface.co/datasets/hassanjbara/AI4MARS) (lacks explicit crater-rim depth GT, useful for texture pretraining). |
| **ESA Katwijk Beach Dataset** | Coastal sand + artificial rocks, rover viewpoint | [SAGE DOI:10.1177/0278364917737153](https://doi.org/10.1177/0278364917737153) (closer to M-sand + boulders than orbital data). |
| **DLR MADMAX** | Desert sand + VIO/IMU rover sequences | [DLR Morocco 2018](https://rmc.dlr.de/morocco2018) · [elib.dlr.de/141662](https://elib.dlr.de/141662/). |
| **PANGU** | Photorealistic planetary craters & boulders + exact depth GT | [STAR-Dundee PANGU](https://www.star-dundee.com/products/pangu) · [pangu.software](https://pangu.software). |
| **Synthetic Gazebo / MuJoCo** | Exact depth + crater mask pairs at your exact camera FoV/tilt | Generate procedural heightmaps (Perlin noise + parabolic bowl craters $z(r) = -d(1 - r^2/R^2)$ with raised ejecta rims) + M-sand texture + low sun-angle directional shadows; render exact camera intrinsics ($f_x, f_y, h, \theta$) to fine-tune a small crater-rim segmentation head or calibrate Depth Anything V2's affine bias. |

*Practical warning:* On a Pi 5 CPU in ~1 week, **do not fine-tune Depth Anything V2's ViT backbone** (needs GPU + heavy dataset curation and risks breaking generalization). Instead, keep Depth Anything V2 frozen and fine-tune either (a) a **3-parameter affine + pitch residual calibrator** on your own M-sand logs, and/or (b) a **lightweight YOLOv8n/MobileNetV3 crater-rim classifier** on ~300–500 labeled arena images + synthetic Gazebo/MuJoCo craters.

---

### 6. Ranked 1-Week Implementation & Validation Plan

1. **Step 1 (Day 1) — Fix Mounting Geometry & Camera Mode [Highest Impact]**
   * *Action:* Raise camera to $h \approx 0.38\text{–}0.40\text{ m}$ (or as high as chassis allows) and tilt $\theta \approx 35^\circ$ down (test `2304x1296` full-FoV mode vs `1536x864`); mount 3 ToFs (prefer TFmini-S outdoors or VL53L5CX in shade) spanning $0.6\text{–}1.2\text{ m}$ ahead; calibrate camera intrinsics + camera-to-ToF/IMU extrinsics.
   * *Validation:* Place a flat board / tape measure at 0.5, 1.0, 1.5 m; verify ground footprint covers $0.25\text{–}1.8\text{ m}$ and ToF spots hit expected $(x,y)$ within $\pm 3\text{ cm}$.
2. **Step 2 (Days 2–3) — ToF-Anchored Scale/Shift + IMU Ground-Plane Residual**
   * *Action:* Replace raw Metric-Outdoor-Small depth with per-frame ToF-anchored affine alignment + MPU6050 de-tilting + constrained RANSAC plane fitting; add direct ToF $\Delta h_i$ emergency rock/drop trigger at 30–50 Hz.
   * *Validation:* Static + rolling test over flat M-sand, 5–8 cm rocks, and a 15 cm deep crater. *Expected accuracy:* **$\pm 0.02\text{–}0.04\text{ m}$ height error at $0.3\text{–}1.2\text{ m}$** (up from ~20% error at 1–2 m), $>90\%$ rock detection $>5\text{ cm}$.
3. **Step 3 (Days 4–5) — Crater Rim Discontinuity + Shadow/2D Fusion & Polar Hazard Scan**
   * *Action:* Add column-wise $\partial Z_{\text{cam}}/\partial v$ rim-drop detector + negative $h_{\text{res}} < -0.05\text{ m}$ mask, optionally gated with a fast shadow/edge check; merge positive + negative hazard pixels into a synthetic `LaserScan` merged with the RPLIDAR scan for the reactive avoider.
   * *Validation:* Drive straight and obliquely toward craters of 0.3–0.8 m diameter in bright sun and overcast light; verify stop/steer trigger at $\ge 0.7\text{–}1.0\text{ m}$ range with $<5\%$ false positives from sand ripples.
4. **Step 4 (Day 6) — Rolling 2.5D Local Crater Map (`grid_map` / NumPy)**
   * *Action:* Fuse `rf2o_laser_odometry` + MPU6050 in `robot_localization` EKF; accumulate positive/negative height residuals into a decaying $4\text{ m}\times 4\text{ m}$ ($5\text{ cm}$ cell) local `grid_map` for path planning around crater rims.
   * *Validation:* Drive a 3 m S-curve past a crater; check crater rim stays aligned within $\sim 0.10\text{–}0.15\text{ m}$ over a 10 s window without smearing across safe ground.
5. **Step 5 (Day 7, if needed) — Lightweight 2D Crater-Rim Detector**
   * *Action:* If harsh shadows or flat lighting defeat depth-only crater detection, capture 300–500 frames from Days 1–6 (plus Gazebo craters), label crater ellipses, and run a `320x320` int8 YOLOv8n/YOLO11n model on a dedicated thread to confirm negative-obstacle regions.
   * *Validation:* Precision/recall $\ge 85\%$ on held-out M-sand runs without pushing total Pi 5 CPU pipeline latency above 400 ms.
