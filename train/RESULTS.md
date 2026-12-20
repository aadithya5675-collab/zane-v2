# da3_eval: Depth Anything 3 vs the current recipe — 2026-12-20

Script `da3_eval.py` (reviewed by GPT-6.3 Astra via Codex: 4 bugs fixed before running), tables `out/da3/tables.md`.
Same sets, labels and cells as ft4 (n: median abs error m / d<1.25 / share read >10 % too far).
Models: DA3METRIC-LARGE (teacher candidate) and DA3-SMALL (Pi candidate), both Apache-2.0 (DA3-LARGE and MoGe-2 are
non-commercial, not used).

**Verdict: nothing beats the current recipe on the held-out runs.** DA3METRIC-LARGE raw (depth x focal / 300) reads
2-3x too far on the outdoor runs (95-100 % unsafe) but close on lab / bricks — its scale swings with the scene. The
ground 'scale' fit (tuned for DAv2) fails for DA3 beyond 2 m (d<1.25 0.00-0.04). DA3-SMALL + ground fit is the one
good sign: lab < 1 m 0.04 / 0.81 (current 0.12 / 0.47), 1-2 m 0.15 / 0.92 (current 0.40 / 0.39); outdoors < 2 m about
equal. Next: DA3 scale anchored on the frame's own lidar points (fit on half, score on the other half).

| held | current recipe | 51: 0.07 / 0.76 / 39% | 96: 0.39 / 0.33 / 4% | 824: 0.73 / 0.44 / 11% |
| held | DA3METRIC-LARGE raw | 51: 1.12 / 0.00 / 100% | 96: 1.05 / 0.06 / 95% | 824: 1.61 / 0.25 / 97% |
| held | DA3-SMALL + ground scale fit | 51: 0.07 / 0.71 / 33% | 96: 0.44 / 0.29 / 3% | 824: 1.68 / 0.04 / 0% |
| lab | current recipe | 617: 0.12 / 0.47 / 29% | 645: 0.40 / 0.39 / 2% | 220: 0.63 / 0.35 / 10% |
| lab | DA3-SMALL + ground scale fit (92 % scored) | 462: 0.04 / 0.81 / 16% | 645: 0.15 / 0.92 / 1% | 220: 0.66 / 0.41 / 2% |

# ft4: calibration check, IMU pitch, and a lidar + pseudo-label fine-tune — 2026-12-17 afternoon

Script: `ft4.py` (stages in its header). Everything else: `out/ft4/` (`DEPLOY.md`, `tables.md`, `variants.md`, `train_*.txt`,
`export_base_log.txt`, `imu_test.py`, `labels/` = my re-labelling of every run, `ft4_final.pt` = the rejected model).
GPU: RTX 4060, present the whole session, about 1.7 h of training (14 runs of 5-8 min).

**Verdict: keep the current recipe (un-tuned Metric-Outdoor-Small int8 + `ground_align` auto). The fine-tune looked much
better on the validation run but was not better on the held-out runs and read the indoor bricks ~50 % too far. New and
important: the current recipe itself reads the bricks up to 28 % too far, so `out/ft4/DEPLOY.md` adds a x0.8 margin, a
3 m trust range and a "camera may only add obstacles" rule.**

Cells in all tables: `n: median abs error m / d<1.25 / share of labels read more than 10 % too far` (the unsafe side).

## Split (whole runs)
| role | runs | sharp frames | lidar labels <1 / 1-2 / 2-4 m |
|---|---|---|---|
| train | 102035 102153 102330 102749 115840 120209 + lab_01 photos 1-8 | 922 + 8 | 89 / 246 / 1556 (+ lab) |
| validation (selection) | 102935 + lab_01 photos 9-11 | 210 + 3 | 5 / 93 / 604; lab 202 / 78 / 19 |
| test (scored once, at the end) | 103246 103510 120019 | 521 | 51 / 96 / 824 |
| indoor test (untouched) | lidar_points_2026-12-16, 4 bricks | 4 | 1 / 1 / 2 |

101219 is 140 blank frames (unused). On the IMU runs the turn gate is |gyro z| averaged over 0.5 s < 8 deg/s (raw gyro on
dirt is vibration), which keeps 109 / 18 / 21 labelled frames instead of 13 / 8 / 8.

## 1. The ~20 % short reading at 1-2 m is the model, not the calibration
- **Geometry is right.** On the 4 brick photos the floor-contact row predicted from h = 0.24, cy = 452, fy = 982 and the lidar
  distance lands on the brick base (1 m brick: predicted row 683, seen ~690, i.e. h = 0.25), and the lidar row lands on the
  visible laser line. So h, cy, fy, dh and the lidar "truth" agree to about 1 cm / a few pixels.
- **Joint fit** of camera height and horizon pitch to the lidar labels (each label's model value normalised by its own
  frame's ground plane, so 1/z = cos(p)/h * xi - sin(p)/h): every set (train, validation, held, lab_01) runs to the edge of
  the grid, h >= 0.40 m with p = -2.4 to -5.5 deg. That is not a physical camera. Shifting the labels by -0.1 to +0.2 m
  (wrong lidar-camera offset) does not remove it.
- What it means: the model's inverse depth on upright objects is not on the same line as on the ground, and the sign
  changes with the scene. With pitch 0, "apparent camera height" (0.24 = perfect): outdoors 0.22 under 1 m, 0.27-0.33 at
  1-2 m (12-27 % short); lab_01 0.19-0.21 under 0.65 m, 0.37 at 0.65-1.5 m (short); the bricks the other way
  (0.50 -> 0.61, 1.02 -> 1.30: **22-28 % too far**).
- Also: the raw output is ~15x metres and the head is a sigmoid x 80, so nothing can read beyond ~5.3 m.
- The earlier tables showed absolute error only, which hid that the brick errors are on the far (unsafe) side.

## 2. Alignment variants (no training). Not better than `auto`
Development data only (`out/ft4/variants.md`).

| set | method | <1 m | 1-2 m | 2-4 m |
|---|---|---|---|---|
| train | auto (current) | 89: 0.13 / 0.83 / 20% | 246: 0.44 / 0.39 / 19% | 1556: 1.08 / 0.23 / 24% |
| train | auto, median of the last 5 fits | 89: 0.12 / 0.89 / 11% | 246: 0.46 / 0.36 / 17% | 1556: 1.04 / 0.27 / 29% |
| train | scale (t = 0) | 89: 0.33 / 0.03 / 8% | 246: 0.76 / 0.02 / 1% | 1556: 1.73 / 0.00 / 0% |
| validation | auto (current) | 5: 0.11 / 0.60 / 0% | 93: 0.50 / 0.00 / 1% | 604: 0.82 / 0.33 / 44% |
| validation | auto, median of the last 5 fits | 5: 0.12 / 0.60 / 0% | 93: 0.50 / 0.00 / 1% | 604: 0.83 / 0.28 / 39% |

- Temporal smoothing: no gain. `scale` (t = 0) never over-reads the bricks (+10 %, +1 %, -30 %, -29 %) but reads everything
  outdoors about half: too cautious to drive with.
- **IMU pitch (runs 115840, 120209; `out/ft4/imu_test.py`): no gain.** IMU pitch is -4.9 deg median with the rover
  standing (mount offset and/or slope; -9.1 in 120019) and moves 14 deg over a run. It does not follow the pitch the ground
  fit sees (r = -0.34; -0.22 after removing the slow part). `affine` with IMU pitch minus any constant, or high-passed, is
  no better than `auto` (115840, 1-2 m: 0.33 auto vs 0.36-0.93). Gravity pitch is not camera-to-ground pitch on a
  sloping, bumpy yard. IMU roll does match the fit (r = -0.96, opposite sign convention), but roll was already free.

## 3. Fine-tune (rejected)
Student = Metric-Outdoor-Small. Loss = dense log-L1 to ground-aligned pseudo-labels (median fit over +-1.5 s) + 3 x sparse
log-L1 to lidar (weight 2/z) + 0.5 scale-shift-invariant term to the original output; reading too far costs `asym` times
more; flip, photometric jitter, 10 % grey, vertical shift; indoor replay = lab_01 photos 1-8 with lidar (8 % of samples);
AdamW one-cycle, batch 12, 3000 steps. Validation numbers = mean of the last third of each run's evaluations.

| run | change | val 1-2 m | val 2-4 m (too far) | lab 9-11 <1 m (too far) | lab 9-11 1-2 m |
|---|---|---|---|---|---|
| current recipe | - | 0.50 | 0.82 (44 %) | 0.06 (40 %) | 0.45 |
| A | neck + head, asym 2 | 0.13 | 0.57 (47 %) | 0.05 (34 %) | 0.19 |
| C | A without lidar (camera only) | 0.47 | 0.80 (0 %) | 0.06 (21 %) | 0.38 |
| D | A + L2-SP 0.05 | 0.14 | 0.60 (46 %) | 0.05 (36 %) | 0.18 |
| E | A, asym 4 | 0.24 | 0.49 (33 %) | 0.05 (28 %) | 0.21 |
| B | A + last 4 backbone blocks at lr 2e-6 | 0.18 | 0.33 (27 %) | 0.05 (45 %) | 0.24 |
| **F** | **B, asym 4** | 0.23 | 0.33 (17 %) | 0.06 (35 %) | 0.25 |
| F1, F2 | F, seeds 1 and 2 | 0.24, 0.28 | 0.32 (13 %), 0.36 (12 %) | 0.06 (34 %, 35 %) | 0.25, 0.25 |
| G | whole backbone at 2e-6 (stopped at 2700) | 0.28 | 0.54 (51 %) | 0.05 (58 %) | 0.18 |
| H | F, backbone lr 5e-6 | 0.29 | 0.44 (34 %) | 0.05 (47 %) | 0.17 |
| K | F, lidar weight 6 | 0.17 | 0.36 (30 %) | 0.05 (42 %) | 0.25 |

- Camera-only distillation (C) only reproduces its teacher. All of the gain on validation comes from the lidar labels.
- Three seeds of F agree closely, and the mean of their weights scores the same as each one (so one file can be deployed).
- Flip TTA: no consistent gain, twice the CPU. A ground fit on top of the tuned output: worse on validation.
- Not done: a bigger teacher (ft3 already found Small = Base = Large under this alignment, and C shows pseudo-labels are
  not what limits us); LoRA (the low-lr unfreeze of the last 4 blocks took its place); a 6000-step run (lost when a queue died).

Final model = F trained on train + validation + all lab_01, 3 seeds, weights averaged, end of schedule (no step picking).
**Scored once on the test sets:**

| set | method | <1 m | 1-2 m | 2-4 m | >4 m |
|---|---|---|---|---|---|
| held (3 runs) | current recipe | 51: 0.07 / 0.76 / 41% | 96: 0.39 / 0.33 / 4% | 824: 0.73 / 0.44 / 11% | 2837: 3.91 / 0.02 / 0% |
| held (3 runs) | ft4 tuned | 51: 0.12 / 0.67 / 47% | 96: 0.38 / 0.28 / 8% | 824: 0.68 / 0.48 / 18% | 2837: 3.69 / 0.14 / 0% |
| 103246 | current recipe | - | - | 501: 0.66 / 0.48 / 14% | 2517: 4.01 / 0.01 / 0% |
| 103246 | ft4 tuned | - | - | 501: 0.62 / 0.60 / 26% | 2517: 3.77 / 0.15 / 0% |
| 103510 | current recipe | 48: 0.07 / 0.81 / 44% | 81: 0.33 / 0.40 / 5% | 294: 0.80 / 0.41 / 6% | 297: 3.26 / 0.12 / 0% |
| 103510 | ft4 tuned | 48: 0.12 / 0.65 / 50% | 81: 0.38 / 0.26 / 10% | 294: 1.00 / 0.31 / 7% | 297: 3.51 / 0.00 / 0% |
| 120019 (IMU run) | current recipe | 3: 0.22 / 0.00 / 0% | 15: 0.83 / 0.00 / 0% | 29: 1.33 / 0.00 / 0% | 23: 9.89 / 0.00 / 0% |
| 120019 (IMU run) | ft4 tuned | 3: 0.13 / 1.00 / 0% | 15: 0.37 / 0.40 / 0% | 29: 0.67 / 0.24 / 0% | 23: 9.04 / 0.00 / 0% |

| 4 bricks | 0.50 m | 1.02 m | 2.10 m | 3.18 m |
|---|---|---|---|---|
| current recipe (fp32) | 0.61 (+22 %) | 1.30 (+28 %) | 2.02 (-4 %) | 3.54 (+11 %) |
| current recipe (int8) | 0.61 (+22 %) | 1.20 (+17 %) | 2.04 (-3 %) | 3.57 (+12 %) |
| ft4 tuned | 0.52 (+5 %) | 1.55 (+51 %) | 3.14 (+49 %) | 4.74 (+49 %) |

Acceptance: better held-out median and d<1.25 under 1 m and at 1-2 m -> **no** (worse under 1 m, equal at 1-2 m);
no brick more than 10 % too far and not worse than the current recipe -> **no** (three bricks ~50 % too far).
The validation gain (1-2 m: 0.50 -> 0.25) did not carry over to other runs: ~250 lidar labels at 1-2 m from one yard teach
the scene, not the distance. Same lesson as ft2, now with a clean test. The only held-out gain is run 120019.

## 4. What is deployed
`out/ft4/dav2_metric_outdoor_small_int8.onnx` + `ground_align` auto, exactly as ft3, plus the usage rules in
`out/ft4/DEPLOY.md` (x0.8 margin, readings under 3 m only, camera only adds obstacles, what to do on a rejected fit).
- int8 vs fp32 on the held-out runs: <1 m 0.08 vs 0.07, 1-2 m 0.42 vs 0.39, 2-4 m 0.82 vs 0.73. Aligned depth nearer than
  4 m: median 3 % apart, 95th percentile 12-28 %.
- Laptop CPU: fp32 121 ms, int8 86 ms per frame. Fit rejected on 0 % of frames in 103246 and 103510, 31 % in 120019.
- Over-reading of the current recipe on the development data (`ft4.py margin`): reading / truth 90th percentile is 1.02 at
  0.6-1 m, 0.91-1.02 at 1-2 m, 1.05 at 2-3 m, 1.55 at 3-4 m. Under 0.6 m (lab_01) it is 1.46.

## Limits
- One yard, one day. Held-out near range is 51 labels under 1 m and 96 at 1-2 m, almost all from run 103510.
- In 103510 about 1 label in 6 at 0.6-1 m is read many times too far (thin objects, edges, lidar-camera parallax). No
  margin fixes that: the lidar must stay the near-field stop sensor.
- The bricks are 4 points in one room; the x0.8 margin was chosen with them in view.
- `bench/ground_align.py`: only change is that `fit()` also returns `plane` (A, B, C). Self-test passes.

## Data to collect next (this is what limits training, not the GPU)
1. Solid objects at **0.4-2 m** outdoors, many of them, in 3+ different places: boxes, bricks, rocks, a person standing
   still. Drive slowly straight at them and stop; today's training runs have ~340 labels under 2 m in total.
2. Truth that is not on the lidar row: the ToF, or a tape-measured static set (10 placements, 0.5-3 m) per place, indoor
   and on M-sand. That is also the only fair test of any future model.
3. Indoor frames from more than one room (11 photos today), or indoor stops being a requirement.
4. Rover standing level on flat ground for 10 s at the start of each run, to zero the IMU pitch; then IMU pitch can be
   tested again as a change from that zero.

---

# Camera-only metric depth: ground alignment + distillation, no lidar in training — 2026-12-17

Scripts: `../bench/ground_align.py` (numpy only, runs on the Pi, `python ground_align.py` = self-test), `ft3.py align | train |
test | export base|ft|rel`. All rows, logs, files: `out/ft3/` (`tables.md`, `calib.json`, `*_log.txt`, `ft3.pt`).
Lidar was used only to score. Runs 103246 + 103510 were never trained on.

**Verdict: deploy the un-tuned Metric-Outdoor-Small + per-frame ground alignment (`ground_align`, mode auto). The distilled
model is NOT deployed (it reads the indoor bricks 0.4-1 m too far). Nothing passes D6: good under 1 m (median error
6-12 cm), ~0.3-0.5 m at 1-2 m, not usable as a distance beyond ~2 m (reads 20-50 % short).**

## What the ground can and cannot give (the main finding)
A flat ground has inverse depth linear in the picture coordinates, so a plane fitted to the model output on the ground gives
3 numbers. Scale, shift, pitch and roll are 4. **A shift of the model's inverse depth cannot be told from camera pitch.**
- Scale `s` is well fixed: the ground of every model is flat to +-5 % over the whole lower picture (so lens distortion in
  this 76 deg centre crop does not matter; no undistortion).
- Shift `t` needs the pitch. 1 deg of pitch = 0.07 1/m = 0.3 m at 2 m, 1.2 m at 4 m. The rover really tilts outdoors
  (fit reads -2 to -5 deg nose-down in many frames) and the IMU was off.
- So: `affine` (pitch = 0) is best indoors and blows up outdoors; `scale` (t = 0) the reverse. `auto` = affine unless that
  puts the farthest pixel behind infinity, then the farthest pixel is taken as sky. It is the only mode that is never the
  worst. **With the IMU pitch passed in (`GroundAligner(...)(raw, pitch_deg)`), `affine` is exact in the self-test; not
  yet tested on real frames (no IMU data today). This is the cheapest next gain.**
- A bigger teacher does not help: DAv2 Small/Base/Large at 518x924 + the same alignment score the same as Small at 252x448
  (held 2-4 m median error 0.6-0.8 m for all). The limit is the alignment, not the network.
- Grayscale input (NoIR purple leaves): no consistent change. Kept RGB.

## Step 1: un-tuned models + alignment (median abs error m / d<1.25; MAE is in `out/ft3/tables.md`)
MAE is dominated by lidar labels that fall on object edges (e.g. between two legs), so medians are shown.
"held" = 103246 + 103510 (n = 52 / 81 / 582 / 2341 per bin), "other" = 102330 + 102935 (11 / 153 / 1492 / 4820),
lab_01 (617 / 645 / 220 / 414), test4 = the 4 bricks (1 / 1 / 2).

| set | method | <1 m | 1-2 m | 2-4 m | >4 m |
|---|---|---|---|---|---|
| held | (a) relative Small + ground auto | 0.06 / 0.79 | 0.31 / 0.35 | 0.64 / 0.51 | 2.68 / 0.13 |
| held | (b) Metric-Outdoor + old floor_align | 0.08 / 0.81 | 0.42 / 0.12 | 1.10 / 0.24 | 5.01 / 0.00 |
| held | Metric-Outdoor + ground auto  **(deploy)** | 0.06 / 0.83 | 0.33 / 0.38 | 0.67 / 0.49 | 4.08 / 0.02 |
| held | Metric-Outdoor, fixed s,t (no fit) | 0.07 / 0.81 | 0.37 / 0.44 | 0.38 / 0.67 | 2.00 / 0.41 |
| held | (c) Metric-Indoor + ground auto | 0.06 / 0.83 | 0.37 / 0.32 | 0.94 / 0.41 | 1.51 / 0.51 |
| other | (a) relative Small + ground auto | 0.13 / 0.55 | 0.38 / 0.27 | 0.90 / 0.34 | 3.54 / 0.23 |
| other | (b) Metric-Outdoor + old floor_align | 0.07 / 0.91 | 0.45 / 0.00 | 1.53 / 0.01 | 4.00 / 0.00 |
| other | Metric-Outdoor + ground auto  **(deploy)** | 0.11 / 0.55 | 0.52 / 0.01 | 1.05 / 0.29 | 2.21 / 0.30 |
| other | (c) Metric-Indoor + ground auto | 0.12 / 0.55 | 0.17 / 0.93 | 0.85 / 0.41 | 3.29 / 0.20 |
| lab_01 | (a) relative Small + ground auto | 0.15 / 0.47 | 0.29 / 0.64 | 0.54 / 0.29 | 1.30 / 0.46 |
| lab_01 | (b) Metric-Outdoor + old floor_align | 0.21 / 0.22 | 0.57 / 0.03 | 1.00 / 0.04 | 3.05 / 0.00 |
| lab_01 | Metric-Outdoor + ground auto  **(deploy)** | 0.12 / 0.47 | 0.41 / 0.39 | 0.66 / 0.30 | 1.93 / 0.26 |
| lab_01 | (c) Metric-Indoor + ground auto | 0.10 / 0.50 | 0.37 / 0.37 | 0.80 / 0.13 | 2.15 / 0.21 |
| test4 | (a) relative Small + ground auto | 0.06 | 0.11 | 1.06 | - |
| test4 | (b) Metric-Outdoor + old floor_align | 0.12 | 0.17 | 0.56 | - |
| test4 | Metric-Outdoor + ground auto  **(deploy)** | 0.11 | 0.28 | 0.24 | - |
| test4 | (c) Metric-Indoor + ground auto | 0.10 | 0.71 | 3.50 | - |

- Frames rejected by the new fit: held 0/199, other 2/309, lab_01 3/11 (obstacle close), test4 0/4.
- At 1-2 m every model and every set reads about 20 % short (median signed error -0.19 to -0.30). Short = stops early,
  the safe side, but the cause is not found (not distortion; maybe labels 4.8 cm above the lens axis, maybe the models).
- The relative model is as good per frame, but its scale changes x2 between frames (s p10-p90 0.25-0.52) so "keep the
  last good fit" is unsafe when the ground is hidden, and its int8 file read the 1 m brick as 5.9 m. Metric-Outdoor's scale
  is nearly a constant of this camera: s = 15.1 (p10-p90 14.0-17.4 over 917 frames, same indoors). That is why it is the
  deploy model: when the fit is rejected (wall in the face) the last / start (s, t) is still right to ~12 %.

## Step 2: distillation (tried once, rejected)
Student = Metric-Outdoor-Small, backbone frozen, neck + head, AdamW 2e-5, batch 12. Labels = its own output, ground-aligned
per frame (fit ok, inliers >= 0.5, |pitch|, |roll| < 8 deg): 897 frames of the 5 training runs incl. 48 lab_01 replay
pictures (no lidar). Loss = weighted log-L1 (weight 0.3 beyond 4 m) + 0.5 scale-shift-invariant L1 to the original output;
flip, photometric jitter, vertical shift. Early stop on pseudo-label error of held-out run 103510: 2.149 -> 0.183 at step 700.

| set | method | <1 m | 1-2 m | 2-4 m | >4 m |
|---|---|---|---|---|---|
| held | distilled raw (no alignment) | 0.07 / 0.77 | 0.39 / 0.37 | 0.45 / 0.57 | 3.31 / 0.30 |
| held | distilled + ground auto | 0.12 / 0.71 | 0.42 / 0.35 | 1.58 / 0.17 | 2.88 / 0.17 |
| lab_01 (pictures seen, lidar not) | distilled raw | 0.25 / 0.26 | 0.29 / 0.51 | 0.48 / 0.53 | 1.91 / 0.25 |
| test4 (untouched) | distilled raw | 0.37 | 0.97 | 0.84 | - |
| test4 (untouched) | distilled + ground auto | 0.28 | 0.62 | 0.14 | - |

Outdoors the distilled model alone is as good as un-tuned + per-frame fit, without needing to see the ground. But on the
untouched indoor bricks it reads 0.5 m as 0.87 m and 1.0 m as 2.0 m (too FAR = unsafe), and under 1 m on lab_01 it got worse
(0.12 -> 0.25). Rule "no forgetting indoors, near range not worse" fails, so it is not exported. It cannot beat its labels
anyway, and the labels carry the pitch/shift error above. `out/ft3/ft3.pt` kept for reference.
The laptop GPU disappeared from the session right after training (nvidia-smi: insufficient permissions), so test and export
ran on the CPU and no second training run was possible.

## Deploy recipe
- Model: `out/ft3/dav2_metric_outdoor_small_int8.onnx` (27 MB; fp32 99 MB beside it). Un-tuned Metric-Outdoor-Small,
  1x3x252x448, input `pixel_values`, output `predicted_depth`, opset 17, `quantize_dynamic` QUInt8 (weights only, so the
  Sigmoid x 80 head stays float: no 0.31 m steps).
- Runtime: `al = ground_align.GroundAligner('metric', start=ground_align.START['dav2_metric_outdoor_small'])`,
  `depth = al(raw)` per frame (later `al(raw, imu_pitch_deg)`); `al.last['ok']`, `al.stale` say if the fit is fresh.
  Fit time 8 ms on the laptop.
- int8 vs fp32 (both ground-aligned), pixels nearer than 4 m: median difference 2-3 % (0.02-0.04 m), 95th percentile
  10-22 %. Scores against lidar are the same within noise (held <1 / 1-2 / 2-4 m: 0.08 / 0.37 / 0.79 vs 0.06 / 0.33 / 0.67).
- Laptop CPU: fp32 174 ms, int8 153 ms per frame (onnxruntime, default threads). Rough proxy only.
- `bench/live_depth.py` is not changed; wiring `ground_align` into it is a separate, approved step.

## D6 checklist
| check | limit | result | |
|---|---|---|---|
| MAE 0.3-2 m | <= 0.15 m | held: 1.50 (<1 m, edge labels; median 0.06) and 0.41 (1-2 m) | FAIL |
| MAE 2-4 m | <= 0.30 m | held 0.65 | FAIL |
| d<1.25 all ranges | >= 0.90 | 0.83 / 0.38 / 0.49 / 0.02 per bin | FAIL |
| int8 vs fp32 | <= 1.10x | ~1.1x at 1-4 m | borderline |
| live tape check on the Pi | 10 % | not done | - |

## Limits
- Beyond ~2 m the number is not a distance, only "far". Use it for free space under ~1.5 m; order (nearer / farther) is good.
- No outdoor lidar label under 2 m in 103246, 133 in 103510 (one person, one trunk): near-range outdoor accuracy rests on that.
- Uneven sand: the fit assumes one plane under the rover; a mound or crater edge in the lower picture biases the scale, and
  nose-up pitch reads near (safe side), nose-down is handled only when sky or something far is in view.
- h = 0.24 m, fx = 982, cy = 452 are built in (CAM in ground_align.py). The camera mount has moved before: if it moves,
  cy changes and everything beyond 1 m shifts.
- test4 is 4 points in one scene.

---

# Fine-tune 2 on the outdoor drive — 2026-12-17

Scripts: `label_bag.py` (labels from bag + frames), `finetune2.py baseline | train [head] | test | export`. fp32 PyTorch,
252x448. Logs, all table rows and checkpoints: `out/ft2/` (`tables.md`, `baseline_log.txt`, `train_log.txt`,
`train_head_log.txt`, `ft2.pt` = neck+head model, `ft2_head.pt` = head-only model).

**Verdict: not deployable, nothing exported.** The fine-tuned model beats the un-tuned baselines on the test run beyond 2 m,
but it is far from D6, it is worse than the baseline under 2 m on the validation run, it breaks the floor calibration
(floor fit rejected on 32-54 % of outdoor frames, 0 % before) and it forgot indoors (lab_01 + floor 1.18 m -> 2.93 m).
The cause is the labels, not the training recipe: see "Why".

## Labels (`label_bag.py`)
| run | role | frames | turning | blank | duplicate | kept | kept with >=1 label (used) | with >=5 | labels | <1 m | 1-2 m | 2-4 m | >4 m |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 102330 | train | 393 | 146 | 4 | 5 | 237 | 309 (both) | 132 | 3648 | 3 | 57 | 936 | 2652 |
| 102935 | train | 275 | 47 | 47 | 6 | 174 | | 142 | 2828 | 8 | 96 | 556 | 2168 |
| 103510 | validation | 140 | 18 | 2 | 7 | 113 | 68 | 51 | 617 | 52 | 81 | 186 | 298 |
| 103246 | test | 226 | 0 | 1 | 46 | 177 | 131 | 101 | 2439 | 0 | 0 | 396 | 2043 |

Differences from plan D3, forced by the bags:
- **`/imu/data` is frozen in all four runs**: gyro and accelerometer are one constant value for the whole run (gyro z
  0.00078 rad/s, accel -0.61/-0.06/-0.73). `/odometry/filtered` yaw is just that constant integrated (0 -> 8.8 deg in a run
  with many pivots). So: yaw-rate gate from `/cmd_vel` (any commanded turn from 0.6 s before to 0.2 s after the frame);
  near-duplicates from the pictures (64x36 thumbnail difference < 2 grey levels to the last kept frame); the pose stored in
  the npz is not trustworthy.
- No pitch/roll gate: lidar and camera are on the same rigid body, so the pixel a lidar point lands on does not move when
  the rover tilts. Tilt only matters for floor labels, which are not used.
- Range-jump rule: both beams dropped when two valid beams at most 3 beams (1 deg) apart differ by > 0.3 m (strictly
  adjacent valid beams are rare in sunlight).
- No laser line is visible in the outdoor frames: no line mask.
- Floor term dropped (uneven dirt, and level cannot be checked without the IMU).

## Why the labels are weak
- 97.5 % of training labels are beyond 2 m (164 of 6476 under 2 m, 11 under 1 m). The range obstacle avoidance needs is
  almost unlabelled. The test run has no label under 2 m at all, so the D6 "0.3-2 m" check can only be read on validation.
- The lidar only returns from shaded / dark surfaces (green wall, tree trunks, rubble in shade). The sunlit white wall
  gives nothing. Labels sit on one image row band and mostly in the right third of the image (73 % in the train runs).
- All four runs are the same yard on the same morning.

## Baselines (un-tuned) - all fail D6, so fine-tuning was tried
MAE in m / d<1.25. "floor" = per-frame floor calibration (`bench/floor_align.py`).

| method | val 0.35-1 | val 1-2 | val 2-4 | val >4 | val all | test 2-4 | test >4 | test all |
|---|---|---|---|---|---|---|---|---|
| a outdoor raw | 12.46 / 0.00 | 11.49 / 0.00 | 17.37 / 0.00 | 16.90 / 0.00 | 15.96 / 0.00 | 20.65 / 0.00 | 20.35 / 0.00 | 20.40 / 0.00 |
| c outdoor + floor | 0.52 / 0.81 | 0.44 / 0.12 | 1.03 / 0.17 | 4.91 / 0.00 | 2.78 / 0.13 | 0.88 / 0.28 | 4.89 / 0.00 | 4.24 / 0.04 |
| d indoor + floor | 0.55 / 0.83 | 0.37 / 0.35 | 0.43 / 0.77 | 4.42 / 0.06 | 2.36 / 0.38 | 0.76 / 0.43 | 3.71 / 0.16 | 3.23 / 0.21 |
| e outdoor x 0.266 (one scale fitted on the train runs) | 2.76 / 0.00 | 1.96 / 0.00 | 2.39 / 0.01 | 1.66 / 0.54 | 2.01 / 0.27 | 3.17 / 0.00 | 2.19 / 0.29 | 2.35 / 0.25 |

Floor fits failed: c 0/68 and 0/131, d 1/68 and 0/131. With floor calibration both models read far things ~60 % short.

## Training
Train 309 frames (102330 + 102935), validation 68 (103510). Backbone frozen, AdamW 5e-5 / wd 0.01, AMP, batch 12,
flip + photometric jitter + vertical shift +-12 rows (= +-40 px full frame, labels shifted with the image),
loss = log-L1 lidar + 0.5 scale-shift-invariant L1 to the original model. Evaluated every 25 steps, patience 400.

| run | best step | train MAE | val MAE | val / train |
|---|---|---|---|---|
| neck + head | 900 | 0.610 | 1.500 | 2.46 (overfit; plan limit 1.5) |
| head only | 1125 | 1.457 | 1.816 | 1.25 (passes only because it underfits) |

Validation MAE jumps between 1.5 and 2.1 from one evaluation to the next (68 frames, 617 labels): the early-stop pick is noisy.
The neck + head model has the better validation MAE and was the one scored on the test run (once).

## Fine-tuned model (neck + head, step 900)
| set | method | 0.35-1 | 1-2 | 2-4 | >4 | all | floor fits failed |
|---|---|---|---|---|---|---|---|
| test 103246 | raw | - | - | 2.63 / 0.00 | 2.48 / 0.23 | 2.51 / 0.20 | |
| test 103246 | + floor | - | - | 0.42 / 0.78 | 3.39 / 0.32 | 2.91 / 0.40 | 42/131 |
| val 103510 (optimistic) | raw | 2.10 / 0.04 | 0.91 / 0.46 | 0.86 / 0.51 | 1.95 / 0.36 | 1.50 / 0.39 | |
| val 103510 (optimistic) | + floor | 0.93 / 0.33 | 0.65 / 0.19 | 0.87 / 0.25 | 3.56 / 0.05 | 2.15 / 0.15 | 37/68 |
| lab_01 indoor (1896 pts) | raw | 1.59 / 0.00 | 3.69 / 0.01 | 5.77 / 0.00 | 7.32 / 0.03 | 4.04 / 0.01 | |
| lab_01 indoor | + floor | 1.15 / 0.01 | 2.63 / 0.01 | 4.29 / 0.00 | 5.33 / 0.08 | 2.93 / 0.03 | 10/11 |
| test4 indoor (4 pts) | raw = + floor | 1.46 | 3.27 | 5.66 | - | 4.01 / 0.00 | 4/4 |

- Test run, with floor: 2.91 m vs 4.24 (outdoor) and 3.23 (indoor): better, and much better at 2-4 m (0.42 vs 0.88 / 0.76).
- Validation run under 2 m, with floor: 0.76 m vs 0.47 (outdoor) and 0.44 (indoor): **worse where it matters for driving**.
  Raw, it reads things at 0.35-1 m as ~3 m.
- Indoors with floor: lab_01 2.93 m vs 1.18 (2026-12-16 row c); test4 4.01 m vs 0.35. Clear forgetting; the floor fit is
  rejected on almost every indoor frame because the tuned model no longer follows the floor geometry.

## D6 checklist
| check | limit | result | |
|---|---|---|---|
| MAE 0.3-2 m | <= 0.15 m | no test labels; validation 0.76 (+floor), 1.38 (raw) | FAIL |
| MAE 2-4 m | <= 0.30 m | test 0.42 (+floor) | FAIL |
| d<1.25 all ranges | >= 0.90 | test 0.40 (+floor) | FAIL |
| validation / training MAE | <= 1.5 | 2.46 | FAIL |
| int8 vs fp32 | <= 1.10x | not exported | - |
| line test | within 20 % | no line outdoors | n/a |
| live tape check on the Pi | 10 % | not done | - |

## Export
None. Rule: export only if it beats the baseline on the test run without a big indoor regression. It beats the baseline on
the test run but the indoor regression is large and the near range got worse. `out/dav2_metric_outdoor_small_ft_*.onnx`
are still the 2026-12-16 files.

## Caveats
- Labels beyond ~10 m in sunlight may include false returns (1 % are beyond 12 m); not filtered.
- Frame stamps are arrival time (~74 ms late, not known exactly); pivots are excluded so the effect is small.
- 102935: 47 frames dropped as blank (Laplacian variance < 30), more than the ~7 % expected; not inspected one by one.

---

# Fine-tune of Depth Anything V2 Metric Outdoor Small — 2026-12-16

Script: `finetune.py` (run it for baselines + 4-fold CV + final model; `finetune.py export` for ONNX). fp32 PyTorch at 252x448
unless a row says ONNX. torch 2.11.0+cu128, RTX 4060 Laptop. Log: `out/train_log.txt`.

**Verdict: do not deploy as a drop-in replacement yet.** On the frames held out by cross-validation the fine-tuned model is
much better than every baseline (MAE 0.47 m vs 0.90-1.18 m, d<1.25 0.72 vs 0.09-0.28). On the 4 separate lidar_points frames
it is not: 0.54 m raw (reads ~35 % far at 1/2/3 m), 0.36 m with floor alignment, against 0.35 m for the un-tuned
outdoor model + floor alignment. 11 training frames from one room are not enough to fix the scale in a new view.

## Data
- Train / CV: `data/depth/lab_01` 0000-0010, 11 frames, 1896 lidar points (0011, 0012 npz are empty). 0000 and 0001 are
  near-duplicates and fell in different folds, so the CV numbers are a little optimistic.
- Test: 4 frames of `data/depth/lidar_points_2026-12-16`, one point each (one brick stack moved along the same view, so
  really one scene). Patch position recomputed with fx=982, dh=0.048 (the csv used fx=622 and the patch was half off the
  brick at 2-3 m), so numbers differ slightly from the Pi's.
- Floor pseudo-labels: 8 of 11 frames (17-28 k pixels each); 0004, 0008, 0010 have none (floor fit rejected, obstacle close).

## Training
Backbone frozen, neck + head trained, AdamW 5e-5 / wd 0.01, AMP, one step = all training frames with fresh flip + photometric
jitter. Loss: log-L1 lidar + 0.3 log-L1 floor + 0.5 scale-shift-invariant L1 to the original model.
Early stopping per fold at steps 265 / 345 / 695 / 565 -> final model trained on all 11 frames for 455 steps.

| fold | val frames | train MAE | val MAE |
|---|---|---|---|
| 0 | 0004 0006 0007 | 0.228 | 0.170 |
| 1 | 0002 0000 0003 | 0.161 | 0.329 |
| 2 | 0005 0010 0009 | 0.168 | 0.500 |
| 3 | 0008 0001 | 0.117 | 0.726 |

Final model: train MAE 0.175 m vs CV (fixed 455 steps) 0.466 m - a 2.7x train/val gap, i.e. clear overfitting.

## Tables
Rows a-d on lab_01 use all 11 frames (the baselines never saw them). b was fitted on test4, so its test4 row is optimistic.
e is the same kind of linear correction fitted on lab_01 instead (d = 0.1363 raw + 0.097): it does not transfer (1.20 m on
test4), and b does not transfer to lab_01 (1.12 m) - a single global linear correction is not a real calibration.
f picked its stopping step on the val fold (optimistic); g is the honest CV number. h on lab_01 is training error.

| method | set | bin (m) | n | MAE (m) | AbsRel | d<1.25 |
|---|---|---|---|---|---|---|
| a outdoor raw | lab_01 | <1 | 617 | 6.283 | 13.631 | 0.00 |
| a outdoor raw | lab_01 | 1-2 | 645 | 12.796 | 7.974 | 0.00 |
| a outdoor raw | lab_01 | 2-4 | 220 | 19.185 | 6.936 | 0.02 |
| a outdoor raw | lab_01 | >4 | 414 | 23.321 | 4.294 | 0.05 |
| a outdoor raw | lab_01 | all | 1896 | 13.716 | 8.891 | 0.01 |
| b outdoor + Pi linear (fit on test4) | lab_01 | <1 | 617 | 0.296 | 0.608 | 0.14 |
| b outdoor + Pi linear (fit on test4) | lab_01 | 1-2 | 645 | 0.565 | 0.371 | 0.09 |
| b outdoor + Pi linear (fit on test4) | lab_01 | 2-4 | 220 | 1.136 | 0.373 | 0.15 |
| b outdoor + Pi linear (fit on test4) | lab_01 | >4 | 414 | 3.213 | 0.558 | 0.03 |
| b outdoor + Pi linear (fit on test4) | lab_01 | all | 1896 | 1.122 | 0.489 | 0.10 |
| c outdoor + floor (2 fits failed) | lab_01 | <1 | 617 | 0.268 | 0.583 | 0.22 |
| c outdoor + floor (2 fits failed) | lab_01 | 1-2 | 645 | 0.553 | 0.352 | 0.03 |
| c outdoor + floor (2 fits failed) | lab_01 | 2-4 | 220 | 1.291 | 0.428 | 0.04 |
| c outdoor + floor (2 fits failed) | lab_01 | >4 | 414 | 3.453 | 0.602 | 0.00 |
| c outdoor + floor (2 fits failed) | lab_01 | all | 1896 | 1.179 | 0.490 | 0.09 |
| d indoor + floor (3 fits failed) | lab_01 | <1 | 617 | 0.184 | 0.423 | 0.50 |
| d indoor + floor (3 fits failed) | lab_01 | 1-2 | 645 | 0.501 | 0.309 | 0.13 |
| d indoor + floor (3 fits failed) | lab_01 | 2-4 | 220 | 1.219 | 0.410 | 0.06 |
| d indoor + floor (3 fits failed) | lab_01 | >4 | 414 | 3.487 | 0.604 | 0.00 |
| d indoor + floor (3 fits failed) | lab_01 | all | 1896 | 1.133 | 0.422 | 0.21 |
| a outdoor raw | test4 | <1 | 1 | 8.056 | 16.112 | 0.00 |
| a outdoor raw | test4 | 1-2 | 1 | 15.243 | 14.914 | 0.00 |
| a outdoor raw | test4 | 2-4 | 2 | 26.102 | 9.912 | 0.00 |
| a outdoor raw | test4 | all | 4 | 18.876 | 12.713 | 0.00 |
| b outdoor + Pi linear (fit on test4) | test4 | <1 | 1 | 0.019 | 0.038 | 1.00 |
| b outdoor + Pi linear (fit on test4) | test4 | 1-2 | 1 | 0.218 | 0.213 | 1.00 |
| b outdoor + Pi linear (fit on test4) | test4 | 2-4 | 2 | 0.235 | 0.091 | 1.00 |
| b outdoor + Pi linear (fit on test4) | test4 | all | 4 | 0.176 | 0.108 | 1.00 |
| c outdoor + floor (0 fits failed) | test4 | <1 | 1 | 0.123 | 0.246 | 1.00 |
| c outdoor + floor (0 fits failed) | test4 | 1-2 | 1 | 0.168 | 0.165 | 1.00 |
| c outdoor + floor (0 fits failed) | test4 | 2-4 | 2 | 0.560 | 0.212 | 0.00 |
| c outdoor + floor (0 fits failed) | test4 | all | 4 | 0.353 | 0.209 | 0.50 |
| d indoor + floor (0 fits failed) | test4 | <1 | 1 | 0.130 | 0.260 | 0.00 |
| d indoor + floor (0 fits failed) | test4 | 1-2 | 1 | 0.362 | 0.354 | 0.00 |
| d indoor + floor (0 fits failed) | test4 | 2-4 | 2 | 0.464 | 0.170 | 1.00 |
| d indoor + floor (0 fits failed) | test4 | all | 4 | 0.355 | 0.239 | 0.50 |
| e outdoor + linear fit on lab_01 | test4 | <1 | 1 | 0.763 | 1.526 | 0.00 |
| e outdoor + linear fit on lab_01 | test4 | 1-2 | 1 | 1.291 | 1.264 | 0.00 |
| e outdoor + linear fit on lab_01 | test4 | 2-4 | 2 | 1.373 | 0.525 | 0.00 |
| e outdoor + linear fit on lab_01 | test4 | all | 4 | 1.200 | 0.960 | 0.00 |
| e outdoor + linear fit on train folds (CV) | lab_01 | <1 | 617 | 0.521 | 1.209 | 0.05 |
| e outdoor + linear fit on train folds (CV) | lab_01 | 1-2 | 645 | 0.520 | 0.322 | 0.41 |
| e outdoor + linear fit on train folds (CV) | lab_01 | 2-4 | 220 | 0.864 | 0.315 | 0.50 |
| e outdoor + linear fit on train folds (CV) | lab_01 | >4 | 414 | 2.083 | 0.353 | 0.30 |
| e outdoor + linear fit on train folds (CV) | lab_01 | all | 1896 | 0.901 | 0.617 | 0.28 |
| f fine-tuned, early-stopped on the val fold (CV, optimistic) | lab_01 | <1 | 617 | 0.150 | 0.366 | 0.54 |
| f fine-tuned, early-stopped on the val fold (CV, optimistic) | lab_01 | 1-2 | 645 | 0.118 | 0.085 | 0.94 |
| f fine-tuned, early-stopped on the val fold (CV, optimistic) | lab_01 | 2-4 | 220 | 0.494 | 0.166 | 0.82 |
| f fine-tuned, early-stopped on the val fold (CV, optimistic) | lab_01 | >4 | 414 | 1.146 | 0.192 | 0.71 |
| f fine-tuned, early-stopped on the val fold (CV, optimistic) | lab_01 | all | 1896 | 0.396 | 0.209 | 0.75 |
| g fine-tuned, fixed 455 steps (CV) | lab_01 | <1 | 617 | 0.149 | 0.352 | 0.52 |
| g fine-tuned, fixed 455 steps (CV) | lab_01 | 1-2 | 645 | 0.152 | 0.108 | 0.93 |
| g fine-tuned, fixed 455 steps (CV) | lab_01 | 2-4 | 220 | 0.562 | 0.196 | 0.80 |
| g fine-tuned, fixed 455 steps (CV) | lab_01 | >4 | 414 | 1.375 | 0.233 | 0.62 |
| g fine-tuned, fixed 455 steps (CV) | lab_01 | all | 1896 | 0.466 | 0.225 | 0.72 |
| h fine-tuned on all 11, 455 steps (TRAIN error) | lab_01 | <1 | 617 | 0.040 | 0.085 | 0.97 |
| h fine-tuned on all 11, 455 steps (TRAIN error) | lab_01 | 1-2 | 645 | 0.061 | 0.039 | 0.99 |
| h fine-tuned on all 11, 455 steps (TRAIN error) | lab_01 | 2-4 | 220 | 0.298 | 0.097 | 0.90 |
| h fine-tuned on all 11, 455 steps (TRAIN error) | lab_01 | >4 | 414 | 0.491 | 0.084 | 0.96 |
| h fine-tuned on all 11, 455 steps (TRAIN error) | lab_01 | all | 1896 | 0.175 | 0.070 | 0.97 |
| h fine-tuned on all 11, 455 steps | test4 | <1 | 1 | 0.072 | 0.144 | 1.00 |
| h fine-tuned on all 11, 455 steps | test4 | 1-2 | 1 | 0.411 | 0.402 | 0.00 |
| h fine-tuned on all 11, 455 steps | test4 | 2-4 | 2 | 0.834 | 0.320 | 0.00 |
| h fine-tuned on all 11, 455 steps | test4 | all | 4 | 0.538 | 0.296 | 0.25 |
| i fine-tuned + floor | test4 | <1 | 1 | 0.016 | 0.032 | 1.00 |
| i fine-tuned + floor | test4 | 1-2 | 1 | 0.302 | 0.296 | 0.00 |
| i fine-tuned + floor | test4 | 2-4 | 2 | 0.563 | 0.213 | 1.00 |
| i fine-tuned + floor | test4 | all | 4 | 0.361 | 0.188 | 0.75 |
| fine-tuned fp32 onnx | lab_01 (TRAIN frames) | <1 | 617 | 0.040 | 0.084 | 0.97 |
| fine-tuned fp32 onnx | lab_01 (TRAIN frames) | 1-2 | 645 | 0.061 | 0.039 | 0.99 |
| fine-tuned fp32 onnx | lab_01 (TRAIN frames) | 2-4 | 220 | 0.298 | 0.097 | 0.90 |
| fine-tuned fp32 onnx | lab_01 (TRAIN frames) | >4 | 414 | 0.491 | 0.084 | 0.96 |
| fine-tuned fp32 onnx | lab_01 (TRAIN frames) | all | 1896 | 0.175 | 0.070 | 0.97 |
| fine-tuned fp32 onnx | test4 | <1 | 1 | 0.072 | 0.143 | 1.00 |
| fine-tuned fp32 onnx | test4 | 1-2 | 1 | 0.410 | 0.401 | 0.00 |
| fine-tuned fp32 onnx | test4 | 2-4 | 2 | 0.833 | 0.319 | 0.00 |
| fine-tuned fp32 onnx | test4 | all | 4 | 0.537 | 0.296 | 0.25 |
| fine-tuned int8 onnx | lab_01 (TRAIN frames) | <1 | 617 | 0.047 | 0.095 | 0.94 |
| fine-tuned int8 onnx | lab_01 (TRAIN frames) | 1-2 | 645 | 0.068 | 0.045 | 0.99 |
| fine-tuned int8 onnx | lab_01 (TRAIN frames) | 2-4 | 220 | 0.257 | 0.084 | 0.92 |
| fine-tuned int8 onnx | lab_01 (TRAIN frames) | >4 | 414 | 0.575 | 0.098 | 0.92 |
| fine-tuned int8 onnx | lab_01 (TRAIN frames) | all | 1896 | 0.194 | 0.077 | 0.95 |
| fine-tuned int8 onnx | test4 | <1 | 1 | 0.061 | 0.121 | 1.00 |
| fine-tuned int8 onnx | test4 | 1-2 | 1 | 0.246 | 0.241 | 1.00 |
| fine-tuned int8 onnx | test4 | 2-4 | 2 | 0.918 | 0.361 | 0.00 |
| fine-tuned int8 onnx | test4 | all | 4 | 0.536 | 0.271 | 0.50 |

## ONNX
Exported anyway to check the path works (opset 17, input `pixel_values` 1x3x252x448, output `predicted_depth` 1x252x448):
`out/dav2_metric_outdoor_small_ft_fp32.onnx` (99 MB), `out/dav2_metric_outdoor_small_ft_int8.onnx` (27 MB, quantize_dynamic QUInt8).
int8 vs fp32 MAE: 1.11x on the lab_01 training frames (just over the 10 % flag, worst beyond 4 m), 1.00x on test4.

## Caveats
- The lidar's red line is visible in every photo and every lidar label sits on it; the line's row encodes distance
  (v = 452 - 47/z). The model may partly be reading the line. Labels off the line (ToF, other heights) are needed to tell.
- test4 is 4 points in one scene; lab_01 CV is 11 frames in the same room. Neither says anything about M-sand / the arena.
