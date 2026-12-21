# Camera hazards: tuning on sand, run by run (2026-12-22)

One change per run. Plan from Fable 5.2 (advisor), numbers from GPT-6.3 / agy (docs/research/*camera_hazards*).

**Settings, no code:** detector thresholds and camera pose in `~/.zane/cam_tune.json`, e.g. `{"rock_h": 0.06, "pitch_deg": 13}`
(names: `CFG` in `cam_detect.py`; a typo stops the camera node, so the rover stands still). Driving in `~/.zane/run_args`:
`camera:=true`, `camera_speed:=0.25`, `min_us:=110`, `escape:=false`. Both are read at the next run start.

**After each run:** `python3 ~/zane-v2/bench/cam_summary.py`, then try other thresholds on the same frames:
`python bench/cam_replay.py bags/run_X/camera --set rock_h=0.06 --sheet out.jpg` (seconds, no model).

| Step | Do | Look at | Change |
|---|---|---|---|
| A | motors off, bare sand, `bash ~/zane-v2/bench/cam_check.sh` | usable >= 90 %, no rocks / craters | "near ground not flat": `near_mad_h` 0.04. "ground readable to only 0.9 m" on open sand: `ratio_near` 0.7 (right when something spans the whole view). "ground fit rejected": tell Claude (`min_inliers`) |
| B | motors off: 10 cm rock at 0.6 / 1.0 / 1.4 m from the bumper, then a dug crater, then the rover's shadow | logged "nearest" - 0.31 = tape | `pitch_deg` until 0.6 and 1.0 agree within 5 cm (about 8 cm per degree at 1 m) |
| C | camera off, clear lane, 3 m | does it move at about 127 us? real speed | `camera_speed` = lowest us that moves reliably x 0.00197; `min_us` = stall us + 15 |
| D | camera on, empty lane, 3 runs | any turn = false hazard, open its `_ov.jpg` | false rocks: `rock_h` 0.06, `rock_p90` 0.075. False craters: `jump_cols` 10 |
| E | one rock on the line, then one crater, 3 runs each from 3 m | first-seen and turn distance | missed rock: `face_dx` 0.14. Missed crater: `crater_h` 0.03, `jump_cols` 4 |
| F | after E passes | mixed obstacles | `escape:=true` |

**Known limits.** Frames take ~1.2 s and are ~1.3 s old when used. Craters are the weak side: with depth smoothed as the
model tends to, the simulation finds 3 of 8 shadowed and 0 of 8 evenly lit craters; treat crater avoidance as unproven.
On 176 yard frames of 12-17: 127 usable, craters reported in 16 (mostly shadow and kerb edges). Nothing here has seen sand.
