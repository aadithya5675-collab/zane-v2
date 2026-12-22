# Camera hazards: tuning on sand, run by run (2026-12-22)

One change per run. Plan from Fable 5.2 (advisor), numbers from GPT-6.3 / agy (docs/research/*camera_hazards*).

**Model since the evening of 2026-12-22: Depth Anything 3 Small, 336x182, lens baked in, not trained** (`train/export_da3.py`): 2.5 frames/s live,
frame age 0.6 s. On 135 hand-labelled frames: obstacles 75 of 77 in the right place, clear lanes 47 of 47 left alone, **craters 0 of 11: it reads
a pit as flat ground. No drops, stairs or pits on the course until a ToF is fitted.** The old model stays available for comparison:
`camera_model:=/home/zane/models/dav2_metric_outdoor_small_448x252_mm.onnx` (1.2 frames/s, 73 of 77, 12 false alarms of 47, notices 10 of 11 pits).

**Settings, no code:** detector thresholds and camera pose in `~/.zane/cam_tune.json`, e.g. `{"rock_h": 0.06, "pitch_deg": 13}`
(names: `CFG` in `cam_detect.py`; a typo stops the camera node, so the rover stands still). Driving in `~/.zane/run_args`:
`camera:=true`, `camera_speed:=0.25`, `min_us:=145` (x0.7 in the steer zone must stay above the ~93 us stall), `escape:=false`. Both are read at the next run start.

**Tilt first (2026-12-22): the camera was really 22.9 deg down while the setting said 14**, so things were seen late and placed too far out and too far to the
side (`docs/ANALYSIS_runs_2026-12-22_camera.md`). The mount moves: check the tilt against the lidar after every knock, never with a depth model alone. Quick check,
standing on a level floor: `fit.seen` in the frame's .json must read about -(tilt + 5); more than 2.5 deg off = the mount has moved. 2 deg of error is
tolerable, 4 deg is not.

**After each run:** `python3 ~/zane-v2/bench/cam_summary.py`, then try other thresholds on the same frames:
`python bench/cam_replay.py bags/run_X/camera --set rock_h=0.06 --sheet out.jpg` (seconds, no model).

| Step | Do | Look at | Change |
|---|---|---|---|
| A | motors off, bare sand, `bash ~/zane-v2/bench/cam_check.sh` | usable >= 90 %, no rocks / craters | "near ground not flat": `near_mad_h` 0.04. "ground fit rejected": tell Claude (`min_inliers`) |
| B | motors off, tilt checked against a lidar wall: 10 cm rock at 0.6 / 1.0 / 1.4 m from the bumper, then a dug crater, then the rover's shadow | logged "nearest" - 0.31 = tape | `pitch_deg` until 0.6 and 1.0 agree within 5 cm (about 8 cm per degree at 1 m) |
| C | camera off, clear lane, 3 m | does it move at about 127 us? real speed | `camera_speed` = lowest us that moves reliably x 0.00197; `min_us` = stall us + 15 |
| D | camera on, empty lane, 3 runs | any turn = false hazard, open its `_ov.jpg` | false rocks: `rock_h` 0.06, `rock_p90` 0.075. False craters: `jump_cols` 10 |
| E | one rock on the line, then one crater, 3 runs each from 3 m | first-seen and turn distance | missed rock: `rock_p90` 0.05, `face_slope` 0.35. Missed crater: `crater_h` 0.03, `jump_cols` 4 |
| F | after E passes | mixed obstacles | `escape:=true` |

**Known limits.** Objects under ~7 cm are often missed. Craters need the ToF. The camera adds hazards to the lidar's, it never removes one. "BLOCKED: no ground in
view" = something fills the picture: it turns away; after 3 s of that the camera counts as not ok and only the lidar steers. Nothing here has seen sand.
