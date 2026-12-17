# Camera depth for obstacle avoidance: deploy sheet (ft4, 2026-12-17)

**The recipe is unchanged from ft3: un-tuned Depth-Anything-V2-Metric-Outdoor-Small + per-frame ground alignment.**
The ft4 fine-tune was not better on the held-out runs and read the indoor bricks about 50 % too far, so it is not deployed.
New here: the recipe over-reads some near objects, so a x0.8 margin and a trust range are added (below).

## Files
- Model: `train/out/ft4/dav2_metric_outdoor_small_int8.onnx` (27 MB). Same network as `out/ft3/`, re-exported.
  `..._fp32.onnx` (99 MB) is beside it for comparison only.
- Input `pixel_values` float32 1x3x252x448. Output `predicted_depth` 1x252x448, in model units (about 15x metres).
  Opset 17, `quantize_dynamic` QUInt8 (weights only).
- Aligner: `bench/ground_align.py` (numpy only; `python ground_align.py` = self-test).
- Not for deploy: `ft4_final.pt` (the rejected fine-tune, kept for reference).

## Preprocessing (must match exactly)
1. Frame 1536x864 from the same camera mode as the calibration (fx = fy = 982, cx 768, cy 452). BGR -> RGB.
2. `float32 / 255`, then `cv2.resize(img, (448, 252))` (bilinear, the default).
3. `(img - [0.485, 0.456, 0.406]) / [0.229, 0.224, 0.225]`, HWC -> CHW, add the batch axis.

## Runtime
```python
import ground_align as ga
al = ga.GroundAligner('metric', start=ga.START['dav2_metric_outdoor_small'])   # once; mode auto
depth_m = al(raw)             # per frame, raw = predicted_depth[0]; metres, clipped at 20
fresh = al.last['ok']         # False = fit rejected, the last good (s, t) was used
age = al.stale                # frames since the last good fit
```
- Camera constants in `ga.CAM`: h 0.24 m, level, cy 452. If the camera mount moves, re-measure cy first.
- Do **not** pass the IMU pitch and do **not** smooth (s, t) over frames: both were tested today and neither helped.
- Fit time 8 ms on the laptop. Model: 86 ms (int8) / 121 ms (fp32) per frame on the laptop CPU; the Pi is not measured.

## Expected accuracy (held-out outdoor runs 103246 + 103510 + 120019, lidar as truth, int8 file)
| true distance | labels | median error | within 25 % | read more than 10 % too far |
|---|---|---|---|---|
| under 1 m | 51 | 0.08 m | 78 % | 37 % |
| 1-2 m | 96 | 0.42 m | 33 % | 4 % |
| 2-4 m | 824 | 0.82 m | 35 % | 7 % |
| over 4 m | 2837 | 4.1 m | 1 % | 0 % |

- 1-4 m: reads short (typically 20-35 % short). Short = stops early = the safe side.
- Under 1 m: the median is good, but about 1 label in 6 at 0.6-1 m in run 103510 was read many times too far. These are
  thin things and object edges (the lidar sits 0.23 m behind and 4.8 cm above the lens, so part of this is the label,
  part is the camera really missing thin objects).
- Indoor bricks (4 photos, int8): 0.50 -> 0.61 m (+22 %), 1.02 -> 1.20 (+17 %), 2.10 -> 2.04 (-3 %), 3.18 -> 3.57 (+12 %).
  So this recipe can read a solid object up to ~28 % too far (fp32: 1.02 -> 1.30).
- Run 120019 (steep, bumpy; fit rejected on 31 % of frames): everything read about half the true distance. Safe but useless.

## How to use it in obstacle avoidance
1. **Margin:** use `0.8 x depth_m` as the obstacle distance. On the development data this leaves 2-5 % of readings more
   than 10 % too far between 0.6 and 3 m, and it covers the bricks (1.30 x 0.8 = 1.04 for 1.02 m). The margin was chosen
   with the bricks in view, so it is not independently tested.
2. **Trust range:** use the camera as a distance only for readings **under 3 m** (after the margin: 2.4 m). Beyond that
   treat the pixel as "far", not as a number (true 3-4 m is read anywhere from 0.3x to 1.6x).
3. **The camera may add obstacles, never remove them.** Per bearing take the nearer of lidar and camera. Under 1 m the
   lidar stays the stop sensor: the camera misses thin objects, and it cannot see the ground nearer than 0.57 m.
4. **Per bearing, not per pixel:** take a low percentile (about the 10th) of `depth_m` over a small column band above the
   ground rows, not a single pixel.
5. **Rejected fit (`fresh` False):** usually something fills the lower picture (a wall or obstacle close ahead) or the
   rover is pitching hard.
   - `al.stale` <= 4 frames (2 s at 2 fps): keep using `depth_m` with a x0.7 margin.
   - `al.stale` > 4, or no good fit since start: do not use camera distances to clear a path; treat "fit rejected" itself
     as "something may be close" and let the lidar decide.
6. **Old frames:** drop a depth map older than 1 s, and any frame taken during a pivot (yaw rate > 10 deg/s): the map is
   then not where the rover is.

## Limits
- All outdoor numbers come from one yard on one day; near-range labels are few (51 under 1 m, 96 at 1-2 m).
- Indoor check is 4 points in one room.
- Uneven sand, mounds and crater edges in the lower picture bias the fit. Nose-up reads near (safe); nose-down is only
  handled when sky or something far is in view.
- int8 vs fp32 (aligned, pixels nearer than 4 m): median 3 % apart, 95th percentile 12-28 %; int8 reads more than 10 %
  farther than fp32 on 2-8 % of pixels. The margin above is meant to cover this too.
