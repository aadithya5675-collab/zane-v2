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
