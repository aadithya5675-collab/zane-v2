# Depth model speed on the Pi 5 (2026-12-22)

All on the rover's Pi 5, ONNX Runtime 1.31 CPU (no other provider in this build), 2 threads (brown-out limit),
median of 15 after warm-up. Accuracy: ft4's sets and lidar labels, current recipe (ground_align 'auto'), scripts
`train/depth_res_eval.py`, tables `train/out/depth_opt/tables.md`. The 448x252 row reproduces ft4 exactly.

| Model / input | Pi ms | held < 1 m | held 1-2 m | held 2-4 m |
|---|---|---|---|---|
| DAv2 metric small int8, 448x252 (today) | 907 | 0.07 / 0.76 / 39% | 0.39 / 0.32 / 4% | 0.73 / 0.44 / 11% |
| same, 392x224 | 640 | 0.18 / 0.49 / 20% | 0.41 / 0.20 / 5% | 0.99 / 0.27 / 8% |
| **same, 336x182** | **380** | 0.19 / 0.43 / 16% (ONNX int8: 0.15 / 0.51 / 12%) | 0.37 / 0.38 / 8% | 1.23 / 0.21 / 2% |
| same, 280x154 | 253 | 0.12 / 0.71 / 25% | 0.57 / 0.09 / 19% | 1.70 / 0.09 / 3% |
| 336x182 **static** int8 | 267 | 0.10 / 0.78 / **29%** | 0.54 / 0.25 / **16%** | — rejected (unsafe side) |
| DA3-Small int8, 448x252 | 1093 | (accuracy: RESULTS.md da3_eval) | | |
- Threads: 2 is fastest (3: 952 ms, 4: 1004 ms); graph optimisation 'all' (default) beats 'basic' (1079 ms).
- **Best trade: 336x182 dynamic int8 — 2.4x faster (380 ms), 1-2 m as accurate as today, 2-4 m reads short (2 % too
  far: the safe side), < 1 m worse (0.15-0.19 m vs 0.07 m).** Static int8 is 1.4x faster still but reads too far on
  up to half the close labels: rejected. DA3-Small is 20 % slower than today.
- The v2 rover does not run the depth model yet (lidar only); this is ready for when the camera joins.
