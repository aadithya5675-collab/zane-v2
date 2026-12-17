### Geometric Sanity Check on Your Setup First
Before answering the 5 questions, notice an important geometric mismatch in your numbers:
- With a pinhole model at $h = 0.24\text{ m}$, $f_y = 982\text{ px}$, and horizon $c_y = 452\text{ px}$ at $1536\times 864$:
  $$z(v) = \frac{h f_y}{v - c_y} = \frac{235.68}{v - 452}$$
  At the very bottom row ($v = 864$), a pinhole camera only sees down to $z = 235.68 / 412 = \mathbf{0.572\text{ m}}$ ($0.35\text{ m}$ would be row $v = 1125$). The fact that you saw the floor at $0.35\text{ m}$ means your Raspberry Pi Camera Module 3 Wide (IMX708, $120^\circ$ DFoV / $\sim 102^\circ$ HFoV) has **strong uncalibrated barrel distortion** (or a slightly pitched optical axis).
- **Pitch sensitivity at $h = 0.24\text{ m}$:** Since $\left|\frac{dz}{d\theta}\right| \approx \frac{z^2}{h}$, a mere **$1^\circ$** pitch bounce on uneven dirt changes $z$ by **$0.073\text{ m}$ at $1\text{ m}$**, **$0.29\text{ m}$ at $2\text{ m}$**, and **$1.16\text{ m}$ at $4\text{ m}$**. Fixed-horizon row-to-distance formulas cannot hit `<0.3 m` at `2–4 m` outdoors without per-frame plane estimation.

---

### 1. Best Methods for Metric Supervision Without LiDAR

1. **Teacher-Student Distillation via Relative Model + Per-Frame RANSAC Ground-Plane Alignment (Best for your data)**
   - **How it works:** Run the frozen **relative** `Depth-Anything-V2-Small` (or `Base`/`Large` offline as teacher) on your 1,400 outdoor frames. Relative DAv2 predicts inverse depth (disparity) $d_{\text{rel}} \propto 1/z$ up to an unknown per-frame scale $s$ and shift $t$:
     $$d_{\text{metric}}(u,v) = s \cdot d_{\text{rel}}(u,v) + t \implies z(u,v) = \frac{1}{s \cdot d_{\text{rel}}(u,v) + t}$$
     (introduced in **MiDaS**, Ranftl et al., [arXiv:1907.01341](https://arxiv.org/abs/1907.01341)).
   - Fit $(s, t)$ per frame against a RANSAC-extracted ground plane constrained to height $h = 0.24\text{ m}$ (details in Q2). This gives **dense, full-frame metric pseudo-labels** (not just ground pixels—trees, walls, people, and rocks are all scaled consistently by the relative model's high-resolution geometry).
   - **Caveat on shift $t$:** DAv2-Relative has a non-zero unknown shift $t$ in disparity space. If you fit only multiplicative scale $z_{\text{metric}} = \alpha z_{\text{rel}}$ (1-DOF) instead of affine alignment in inverse depth $1/z_{\text{metric}} = s \cdot d_{\text{rel}} + t$ (2-DOF), error grows rapidly at $2\text{--}4\text{ m}$ even when $0.35\text{--}1.2\text{ m}$ matches well. Note also that `Depth-Anything-V2-Metric-Outdoor-Small-hf` outputs bounded direct depth via $\text{Sigmoid}(\cdot) \times 80$ ([`metric_depth/depth_anything_v2/dpt.py`](https://github.com/DepthAnything/Depth-Anything-V2)), whereas `Depth-Anything-V2-Small-hf` outputs unbounded disparity via `ReLU`.

2. **Camera-Height Scale Recovery (`DNet` / `Wagstaff` / `GroundNet` / `MonoGround`)**
   - **DNet** (Xue et al., IROS 2020, [arXiv:2009.04165](https://arxiv.org/abs/2009.04165), [TJ-IPLab/DNet](https://github.com/TJ-IPLab/DNet)): Dense Geometrical Constraint (DGC) projects predicted depth onto 3D, computes per-pixel camera height $h_i = -\mathbf{n}^\top \mathbf{P}_i$, takes the median/histogram peak over ground-like points, and recovers scale $s = h_{\text{known}} / \hat{h}$. Works at inference time or as a training layer; assumes near-zero shift ($t \approx 0$), so works best on depth models already trained with metric/scale-consistent heads or paired with RANSAC plane fitting.
   - **Wagstaff et al.** (IROS 2021, [arXiv:2009.03787](https://arxiv.org/abs/2009.03787), [utiasSTARS/learned_scale_recovery](https://github.com/utiasSTARS/learned_scale_recovery)): Adds an explicit differentiable height consistency loss $\mathcal{L}_{\text{height}} = |\hat{h}_{\text{RANSAC/plane}} - h_{\text{known}}|$ to self-supervised depth+pose training.
   - **GroundNet** (Man et al., ACM MM 2018, [arXiv:1811.07222](https://arxiv.org/abs/1811.07222)) & **MonoGround** (CVPR 2022, [arXiv:2206.07372](https://arxiv.org/abs/2206.07372), [cfzd/MonoGround](https://github.com/cfzd/MonoGround)): Jointly predict ground segmentation, surface normals, and depth with geometric consistency, or use ground-contact points for 3D object depth.
   - **DAv2 + RANSAC reference pipeline:** [kgqiao/mono-to-3d_perception_depth_pipeline](https://github.com/kgqiao/mono-to-3d_perception_depth_pipeline) demonstrates DAv2 back-projection + RANSAC ground plane + camera height scale recovery.

3. **Ground-Plane Geometry Pseudo-Labels + Ground-Contact Propagation (Stixel / Vertical-Plane Prior)**
   - Pure $z = h f_y / (v - c_y)$ only supervises unobstructed flat ground.
   - **Ground-contact propagation** (as in Mono-Stixels, Brickwedde & Mester; and IPM + vertical-plane robotics methods): For any vertical obstacle (wall, tree trunk, person, rock), find its lowest boundary pixel $(u, v_{\text{base}})$ where it meets the segmented ground plane, assign $z(u, v_{\text{base}}) = z_{\text{ground}}(u, v_{\text{base}})$, and propagate upward along the column.
   - **Limitation on your terrain:** Fails on overhanging foliage, slanted rocks, slopes, and shadows; best used only as a **sanity check or sparse anchor**, while letting the frozen DAv2 relative teacher supply the dense 3D shape of rocks/foliage/people.

4. **Self-Supervised Photometric Training (`Monodepth2`-style + Camera Height) — NOT recommended on your dataset**
   - **Monodepth2** (Godard et al., ICCV 2019, [arXiv:1806.01260](https://arxiv.org/abs/1806.01260), [nianticlabs/monodepth2](https://github.com/nianticlabs/monodepth2)) requires small consecutive baselines, pinhole projection, and static scenes.
   - **Why it will fail here:** At **2 fps** ($0.5\text{ s}$ between frames) with a camera only **$0.24\text{ m}$** off the ground, any rover speed $>0.5\text{ m/s}$ shifts near-field dirt ($0.4\text{--}1\text{ m}$) by dozens of pixels or completely out of frame (massive occlusions), while turns create huge rotation-dominated optical flow with little parallax, and stops trigger auto-masking collapse. Without wheel odometry/IMU to filter static frames and initialize pose, PoseNet fails frequently on 2 fps wide-angle dirt/sand.

---

### 2. Handling Uneven Ground, Rover Pitch/Roll, and Bad-Frame Rejection

Do **not** use a fixed $c_y = 452$ horizon. Instead, use the depth model's own geometry per frame:

1. **Undistort first** (see Q5) so straight rays obey pinhole back-projection $\mathbf{p}_{\text{rel}}(u,v) = z_{\text{rel}}(u,v)\, K^{-1}[u, v, 1]^\top$.
2. **Candidate ground pixel mask:**
   - Restrict to the lower image region (e.g., rows below $c_y + 20\text{ px}$ in undistorted coordinates).
   - Filter out high spatial depth-gradient regions $|\nabla z_{\text{rel}}|$ and/or compute local surface normals from smoothed $z_{\text{rel}}$ and keep pixels roughly upward-facing (normal within $\sim 25^\circ$ of camera $+Y_{\text{up}}$).
   - Alternatively, run a lightweight 2-step **IRLS / RANSAC** directly on candidate points in the bottom 45% of the frame.
3. **Fit $(s, t)$ + Plane Normal jointly (or Alternating 2-Step):**
   - Because `Depth-Anything-V2-Small` (relative) has an unknown disparity shift $t$, naive 3D back-projection of $1/d_{\text{rel}}$ gives a **curved** ground plane if $t \neq 0$!
   - **Exact algebraic trick (Closed-form plane + affine disparity fit):**
     A physical ground plane $\mathbf{n}^\top \mathbf{P} + h = 0$ (with $\|\mathbf{n}\|=1$, camera height $h=0.24\text{ m}$) satisfies:
     $$z(u,v) = \frac{-h}{n_x \tilde{x} + n_y \tilde{y} + n_z} \implies d_{\text{metric}}(u,v) = \frac{1}{z(u,v)} = -\frac{n_x}{h}\tilde{x} - \frac{n_y}{h}\tilde{y} - \frac{n_z}{h}$$
     where $\tilde{x} = (u - c_x)/f_x,\; \tilde{y} = (v - c_y)/f_y$ are normalized image coordinates!
     Notice that true ground-plane **inverse depth is strictly linear in $(\tilde{x}, \tilde{y})$**:
     $$d_{\text{plane}}(\tilde{x},\tilde{y}) = a \tilde{x} + b \tilde{y} + c, \qquad \text{with } \mathbf{n} = \frac{[a, b, c]^\top}{\|[a,b,c]\|}, \quad h = \frac{1}{\|[a,b,c]\|}$$
     So if you run **RANSAC** on ground pixels relating DAv2's disparity $d_{\text{rel}}(u,v)$ to $(\tilde{x}, \tilde{y})$:
     $$s \cdot d_{\text{rel}} + t \approx a \tilde{x} + b \tilde{y} + c \quad \text{subject to } \|[a,b,c]\| = \frac{1}{h} = \frac{1}{0.24}$$
     Wait—this eliminates the curved-plane bug from $t \neq 0$ completely! In practice:
     - Solve via RANSAC for the minimal plane + $(s, t)$ on ground pixels (4–5 random points per RANSAC hypothesis, constrained so $s > 0$, $\|[a,b,c]\| = 1/0.24$, and roll/pitch within physical rover limits).
     - If using `Metric-Outdoor-Small` (which has small shift), you can simply set $t=0$ (or optimize $(s,t)$ with small regularization on $t$).
4. **Rejecting Bad Frames (Crucial for Pseudo-Labeling & Runtime):**
   Reject (or at runtime fall back to temporal EMA of $(s, t, \mathbf{n})$) if any of these fail:
   - **Inlier ratio < 35–40%** of the lower-half candidate pixels (e.g., rover nose-up against a wall/bush/person).
   - **Estimated pitch or roll out of bounds:** $|\text{pitch}| > 10^\circ$ or $|\text{roll}| > 10^\circ$ relative to nominal mounting ($\mathbf{n}$ deviates too far from $[0, -1, 0]^\top$).
   - **Degenerate scale/shift:** $s \le 0$ or $s \cdot d_{\text{rel}} + t \le 0$ on non-sky pixels.
   - **High residual:** Median absolute disparity/depth error of RANSAC inliers exceeds $0.05\text{--}0.08\text{ m}$ in the $0.6\text{--}1.5\text{ m}$ zone.

---

### 3. Fine-Tuning Recipe for Depth Anything V2 Without Forgetting

Why did your naive fine-tune overfit and forget indoors?
1. Sparse far-range LiDAR gives weak near-field gradients while **full-weight updates with `SiLogLoss`** overwrite the ViT-S backbone's indoor/near-range representations.
2. `Metric-Outdoor-Small` was trained on **Virtual KITTI 2** ($f_y \approx 725\text{ px}$, car-height $1.5\text{ m}$, range $0\text{--}80\text{ m}$), whereas your camera has $h=0.24\text{ m}$, $f_y=286\text{ px}$ at $252\times 448$, and target range $0.3\text{--}4\text{ m}$.

**Recommended Fine-Tuning Setup:**
- **Base Checkpoint:** Start from `Depth-Anything-V2-Metric-Indoor-Small-hf` (`max_depth=20`) or `Depth-Anything-V2-Small-hf` (relative) with a metric head (`max_depth=15` or `20`), rather than `Metric-Outdoor-Small` (`max_depth=80`). Reason: `Sigmoid * 80` allocates too little numerical precision and quantization resolution to `0.3–4 m` compared to `max_depth=20` (and Indoor-Small already matches your 15 indoor frames).
- **Which Layers to Train:**
  - **Best trade-off (1,400 frames):** **Freeze the ViT-S/14 DINOv2 backbone** (or apply **LoRA** rank $r=8$ on backbone `q`/`v` projections if NoIR purple foliage noticeably degrades relative ordering) + **full fine-tuning of the DPT decoder/head** (`lr = 5e-5` on head, `lr = 1e-5` on LoRA if used). Freezing or LoRA-adapting DINOv2 prevents catastrophic forgetting.
  - Note: Check if NoIR color shift breaks the frozen backbone first by inspecting `Depth-Anything-V2-Small-hf` (relative) qualitatively on 20 purple-foliage outdoor frames. If relative depth edges of foliage/rocks look clean, **freeze the backbone completely** and train **decoder-only**!
- **Loss Function:**
  - **On outdoor pseudo-labels (dense teacher aligned by RANSAC):**
    Combine **weighted $\mathcal{L}_1$ in inverse depth (disparity) or log-depth** (emphasizing $0.3\text{--}4\text{ m}$, since inverse depth naturally weights close range over far range!) + **Gradient Matching Loss ($\mathcal{L}_{\text{gm}}$)** from MiDaS / DAv2 ([arXiv:2406.09414](https://arxiv.org/abs/2406.09414)) to keep object edges sharp:
    $$\mathcal{L}_{\text{pseudo}} = \mathcal{L}_{\text{inv-L1}}(d_{\text{pred}}, d_{\text{pseudo}}; w) + 0.5\,\mathcal{L}_{\text{gm}}(d_{\text{pred}}, d_{\text{pseudo}})$$
    Filter out the **top 10% highest-loss pixels** per image (the exact heuristic used in Depth Anything V2's own student training to ignore noisy pseudo-labels) and mask out sky / invalid disparity pixels.
  - **Confidence Weighting ($w$):**
    Weight pixels higher on and near the RANSAC ground inliers ($w=1.0$), moderate on non-sky foreground within $4\text{ m}$ ($w=0.5\text{--}0.7$), and lower ($w=0.1\text{--}0.2$) beyond $6\text{ m}$ or on pixels where the teacher's inverse depth was extrapolated near zero.
  - **On your 15 indoor LiDAR frames (Replay / Anti-forgetting):**
    Mix the 15 indoor frames into **every batch** (e.g., 10–20% sampling probability with heavy geometric/color jitter—random horizontal flip, mild crop/brightness) using **scale-invariant + L1 metric loss** (`SiLogLoss` + $L_1$ on valid LiDAR pixels), and optionally add an **EWC / L2-SP** anchor penalty toward initial weights if tuning any backbone weights.
- **How Many Frames Needed:**
  - Out of 1,400 frames at 2 fps (~11.7 minutes of driving), many are near-duplicates. **Subsample/filter down to 400–700 high-confidence, diverse frames** (rejecting bad RANSAC frames and near-static consecutive duplicates). For decoder-only or LoRA fine-tuning, 400–700 diverse frames + 15 replayed indoor frames is plenty and trains in ~15–30 minutes on a single GPU.

---

### 4. Fine-Tuning vs. Frozen Model + Runtime Ground-Plane Alignment

| Approach | Expected Error ($0.3\text{--}2\text{ m}$) | Expected Error ($2\text{--}4\text{ m}$) | Pros | Cons |
| :--- | :--- | :--- | :--- | :--- |
| **A. Frozen `DAv2-Small` (Relative) + Runtime 2-DOF Ground Alignment $(s,t)$** | **~0.06–0.12 m** (matches your 0.10 m indoor test!) | **~0.18–0.35 m** (degrades if ground occluded) | **Zero training risk**, zero forgetting, handles indoor & outdoor identically, adapts to rover pitch/roll automatically | Needs visible ground (~35%+ lower frame); fails when nose-up against a wall/person unless using temporal fallback $(s,t)$ |
| **B. Fine-tuned `Metric-Indoor-Small` (Decoder/LoRA on RANSAC pseudo-labels + indoor replay)** | **~0.08–0.15 m** | **~0.20–0.40 m** | Works even when ground is completely occluded (close wall/crowd); no runtime RANSAC cost | Bounded by pseudo-label accuracy; must watch out-of-distribution generalization & int8 calibration |
| **C. Hybrid: Fine-tuned Metric Model + Lightweight Runtime Scale Sanity Check** | **~0.06–0.12 m** | **~0.15–0.30 m** | Best accuracy and robustness; fine-tuned model has correct focal-length/height prior, runtime plane fit fixes residual pitch/drift when ground is visible | Slightly more runtime code (~1–2 ms for RANSAC at $252\times 448$) |

**Key insight:** You already observed **~0.10 m error indoors** with frozen `Metric-Outdoor-Small` + 1-parameter scale fit. Upgrading that alignment to **2-DOF affine fit $(s,t)$ in inverse-depth space** on `DAv2-Small` (relative) + **undistortion** + **RANSAC plane fitting** often beats naive fine-tuning in 1 day, and is *also* the exact pseudo-labeler you need if you choose to fine-tune!

---

### 5. Critical Pitfalls for Your Exact Hardware & Software Stack

1. **Wide-Angle Distortion (Undistort First!):**
   - IMX708 Wide ($120^\circ$ DFoV) has substantial barrel distortion. If you feed distorted images directly into DAv2 + pinhole $z = h f_y / (v - c_y)$:
     - Edge pixels bend upward, causing flat ground near the corners to look curved/sloped in RANSAC.
     - Pre-trained DAv2 expects roughly rectilinear geometry.
   - **Fix:** Calibrate $K, D$ (OpenCV `cv2.fisheye` or rational 8-coeff `cv2.calibrateCamera`) at $1536\times 864$ and precompute a static `cv2.initUndistortRectifyMap` lookup table directly outputting the **$252\times 448$** undistorted tensor (cost on Pi 5: **< 2 ms** via `cv2.remap`, zero extra resize step!). Note: verify your target $f_x', f_y', c_x', c_y'$ on the new undistorted $252\times 448$ projection matrix `new_K`.
   - **Focal Length Prior (`Metric3D` insight):** Yin et al. ([arXiv:2307.10984](https://arxiv.org/abs/2307.10984)) showed that metric monocular networks implicitly memorize training focal length ($f_{\text{train}}$) and scale depth linearly with $f_{\text{test}} / f_{\text{train}}$. Your undistorted $f_y' \approx 286\text{ px}$ at $252\times 448$ is much wider than Virtual KITTI 2, which is why unaligned `Metric-Outdoor-Small` systematically overestimates distance indoors until rescaled by the ground plane.

2. **NoIR Purple Foliage Domain Shift:**
   - Chlorophyll strongly reflects NIR ($>700\text{ nm}$), causing leaves/grass in NoIR imagery to blow out or turn magenta/purple, breaking RGB-trained shading/semantic cues.
   - **Mitigation (no retraining needed or before retraining):**
     - **Option 1 (Test first):** Convert to **grayscale (or luminance-weighted $Y$)** duplicated across 3 channels, or apply aggressive **purple/magenta desaturation / white-balance**, then compare DAv2 relative depth quality on outdoor frames. ViT/DINOv2 handles grayscale surprisingly well and eliminates false purple cues.
     - **Option 2 (During fine-tuning):** Use the grayscale/channel-augmented inputs or train with LoRA on the ViT-S backbone so it adapts to NIR foliage brightness.

3. **Int8 ONNX Quantization Effects (Raspberry Pi 5):**
   - **Do NOT quantize the final metric depth head / output projection to int8 if avoidable**, or at minimum use **Static QDQ INT8 with Per-Channel weights** calibrated on 100–200 actual rover frames (not dynamic quantization, and not ImageNet calibration).
   - **Disparity vs. Direct Metric Output:** `Depth-Anything-V2-Small` (relative) predicts disparity, where quantization noise $\Delta d$ translates to metric error $\Delta z \approx z^2 \Delta d$ (small error at $0.3\text{--}2\text{ m}$, larger at far range). `Metric-Outdoor-Small` (`Sigmoid * 80`) quantizes $0\text{--}80\text{ m}$ into 256 bins ($80/255 \approx 0.31\text{ m}$ per step at the output layer if the final layer is quantized!). That single fact can blow past your `<0.15 m` target unless either:
     - the final `Conv`/output node stays in **FP32** (mixed-precision QDQ), OR
     - `max_depth` is lowered to `15`–`20 m`, OR
     - you quantize the **relative** model (see [`onnx-community/depth-anything-v2-small`](https://huggingface.co/onnx-community/depth-anything-v2-small) and [`fabio-sim/Depth-Anything-ONNX`](https://github.com/fabio-sim/Depth-Anything-ONNX)) and apply the float32 affine ground-plane scale+shift outside ONNX.
   - **Pi 5 Latency Note:** On pure Pi 5 CPU (Cortex-A76, `onnxruntime`), `DAv2-Small` int8 at $518\times 518$ runs ~1.5–2.5 FPS (~400–650 ms); at $252\times 448$ (~0.42x the tokens/pixels of $518\times 518$), expect roughly **~150–250 ms/frame (~4–6 FPS)** with XNNPACK/OpenMP (`intra_op_num_threads=4`).

4. **Sky Handling & JPEG Artifacts:**
   - **Sky:** Never include sky pixels in `SiLogLoss` or RANSAC. In relative DAv2, sky pixels can occasionally output near-zero disparity (huge $z$) or erratic positive values; clamp minimum disparity ($d_{\min}$ corresponding to $z_{\max} = 20\text{ m}$) and mask out pixels above the estimated horizon row during pseudo-label supervision.
   - **JPEG:** Standard high-quality JPEG (Q>=85) has negligible impact on depth, though heavy compression (Q<60) on fine sand/dirt blurs micro-texture; avoid double-recompressing training frames.

---

### Ranked 1-Day Implementation Plan & Validation Without Ground Truth

#### Ranked Recommendation (Do in Order)

1. **Rank 1 (Hours 1–3) — Calibration + Undistortion + Frozen `DAv2-Small` (Relative) + 2-DOF RANSAC Ground Alignment**
   - Calibrate the IMX708 Wide lens; build the $1536\times 864 \to 252\times 448$ undistort `remap` table.
   - Test `DAv2-Small` (relative) on both raw purple NoIR and desaturated/grayscale inputs; pick whichever gives cleaner edges on your foliage/rocks.
   - Implement the linear-in-$(\tilde{x},\tilde{y})$ RANSAC disparity plane fit ($s \cdot d_{\text{rel}} + t \approx a\tilde{x} + b\tilde{y} + c$, $\|[a,b,c]\| = 1/0.24$) with temporal EMA fallback when ground inliers $< 35\%$.
   - *Expected accuracy:* **~0.06–0.12 m** ($0.3\text{--}2\text{ m}$), **~0.18–0.32 m** ($2\text{--}4\text{ m}$). Already deployable as `model_int8.onnx` + 20 lines of NumPy RANSAC!

2. **Rank 2 (Hours 4–7) — Fine-Tune `Metric-Indoor-Small` (`max_depth=20`, Frozen Backbone or LoRA) on Filtered Pseudo-Labels + 15 Indoor Replay Frames**
   - Run Rank 1's pipeline offline (using `DAv2-Large` as an even stronger teacher!) over your 1,400 frames; keep the ~500–700 highest-inlier diverse frames.
   - Fine-tune only the DPT decoder of `Depth-Anything-V2-Metric-Indoor-Small-hf` (or `DAv2-Small` + metric head with `max_depth=15`) using confidence-weighted inverse-depth $L_1$ + $\mathcal{L}_{\text{gm}}$ (top-10% loss masked) on outdoor pseudo-labels **mixed with your 15 indoor LiDAR frames in every batch**.
   - *Expected accuracy:* **~0.08–0.14 m** ($0.3\text{--}2\text{ m}$), **~0.18–0.35 m** ($2\text{--}4\text{ m}$), plus resilience when ground is occluded.

3. **Rank 3 (Hours 7–8) — Mixed-Precision Static INT8 ONNX Export + Pi 5 Benchmark**
   - Export to ONNX at $252\times 448$; run static QDQ INT8 calibration on 150 diverse outdoor+indoor rover frames while **keeping the final depth head node in FP32** (critical if exporting a direct metric head).
   - Optionally keep Rank 1's lightweight RANSAC as a runtime scale-refinement check on top of the fine-tuned metric model.

#### How to Validate Accuracy Without Outdoor LiDAR Ground Truth
1. **Hold-out Indoor Split (Mandatory Gate):** Hold out 4–5 of your 15 indoor LiDAR frames (from a distinct location/viewpoint) as a strict zero-leakage test set; confirm MAE stays $\le 0.10\text{ m}$ after outdoor fine-tuning (proving zero forgetting).
2. **Tape-Measured Static Target Test (30 min, Golden Benchmark):** Place 3–4 textured boxes/cones/traffic markers on dirt/sand and grass (purple in NoIR!) at exact tape-measured distances: **`0.5 m`, `1.0 m`, `2.0 m`, `3.0 m`, `4.0 m`**, plus one parked on a slight uphill/downhill slope. Record 10 frames per distance and measure median error & 95th-percentile error on the box face and ground contact row.
3. **Hold-Out Drive Trajectory & Temporal Consistency Checks (Self-Consistency on Unlabeled Drives):**
   - Hold out 1–2 entire outdoor drive segments (~200 frames).
   - **Ground flatness & height consistency:** On held-out frames, measure the std-dev of back-projected floor $Y$ coordinates on clear dirt patches—it should hover near $0.24 \pm 0.03\text{ m}$.
   - **Object-size invariance:** Measure the predicted physical height/width ($H = \Delta v \cdot z / f_y$) of fixed objects (e.g., a wall, tree trunk, or parked rover crate) as the rover approaches from $4\text{ m} \to 1\text{ m}$; true metric depth keeps predicted physical width constant across range, whereas bad shift $t$ causes objects to appear to "shrink" or "grow" as you approach.
   - **FP32 vs. INT8 delta check:** Assert $|\text{INT8} - \text{FP32}| < 0.03\text{ m}$ median difference over $0.3\text{--}4\text{ m}$ on the held-out set before deploying to the Pi 5.
