# Camera hazards: tuning on sand, run by run (2026-12-22)

One change per run. Plan from Fable 5.2 (advisor), numbers from GPT-6.3 / agy (docs/research/*camera_hazards*).

**Network since 2026-12-23: Depth Anything 3 Small, fine-tuned on hollows and low rocks** (`train/ft_craters.py`), 336x182, 2.5 frames/s, its answer
0.6 s old. Craters and low rocks come from its depth picture alone: `hazard_map.py` reads them off the heights, lays them on the ground and votes over the
pictures; the map is `/camera/map` and, after a run, `map.png` and `map.json` in the run's folder. No second network, no classifier, no ToF (event
rules). Learned from 16,000 rendered sand scenes and the yard pictures of 2026-12-17; **no picture of the arena**. On the rover:
`camera_model:=/home/zane/models/da3s_336x182_half_all12_mm.onnx`. Without a fine-tuned network there is no crater map (the untuned one reads a pit as flat).

**What it can do** (`bench/cam_approach.py`: rendered drives straight at a crater 20-50 cm wide or a rock 6-18 cm high, shapes and sands it never saw;
the exported network gives the same numbers). Share of them on the map at the moment the bumper is still so far away:

| Camera, speed, `pit_deep` / `pit_edge` | 60 cm | 40 cm | 20 cm | at it | stops for nothing |
|---|---|---|---|---|---|
| craters, level (1 deg down), 0.42 m/s, 0.045 / 0.02 | 3 % | 18 % | 33 % | 53 % | 3 in 142 m |
| level, 0.42 m/s, 0.025 / 0.012 | 17 | 40 | 62 | 78 | 11 |
| level, 0.28 m/s, 0.035 / 0.015 | 20 | 53 | 72 | 82 | 4 |
| **level, 0.28 m/s, 0.025 / 0.012 (chosen)** | 42 | 65 | 83 | 88 | 11 |
| the same, 40 other drives | 38 | 45 | 85 | 88 | 13 in 93 m |
| the same, 40 others, daylight only | 28 | 68 | 75 | 82 | 12 in 92 m |
| those 40 at dusk, as dark as the arena pictures | 32 | 52 | 68 | 70 | 13 in 92 m |
| level, 0.21 m/s, 0.025 / 0.012 | 52 | 77 | 87 | 90 | 12 |
| 17 deg down, 0.28 m/s, 0.025 / 0.012 | 37 | 63 | 90 | 97 | 37 |
| 17 deg down, 0.28 m/s, 0.045 / 0.02 | 8 | 28 | 62 | 92 | 8 |
| **the same settings with the votes and the ground of 24 December (as built)** | 52 | 65 | 88 | 92 | 14 in 93 m |
| 60 other drives | 50 | 72 | 88 | 92 | 18 in 95 m |
| **two sets of 40 drives, a crater must be closed all round, 0.018 (as built now)** | 49 | 69 | 84 | 86 | 11 in 94 m |
| **low rocks, level, 0.28 m/s** | 88 | 95 | 98 | 98 | 15 in 94 m |
| low rocks, 24 December with the old crater rule | 88 | 95 | 98 | 98 | 30 in 93 m |
| **low rocks, as built now** (12 cm and higher: 100 % throughout; the old rule caught some lower ones as craters) | 82 | 90 | 92 | 92 | 23 in 93 m |
| boulders 30-40 cm; heaps of sand (each 30 drives) | 100 | 100 | 100 | 100 | 18 and 22 in 70 m |
| the same, 40 other drives | 82 | 92 | 92 | 95 | 17 in 95 m |
| 40 others, daylight only | 85 | 95 | 98 | 98 | 16 in 94 m |
| those 40 at dusk | 82 | 88 | 90 | 90 | 12 in 94 m |

- Craters 8 cm and deeper: 80-97 % on the map 20 cm before the bumper; it is the shallow ones that are missed. Placed within 7 cm along and 5 cm sideways,
  the width within 9 cm. Rocks within 5 cm, drawn about 10 cm too wide.
- Only the front of a rock is in view, so the map draws it round, as deep as it is wide, and keeps it 60 s (`hazard_map.whole`): with the front alone the
  rover swung its side into the rest. In the arena everything the camera maps also gets a ring of `camera_grow_m`, because the position wanders 10-20 cm until it turns there.
- The rendered sand is full of footprints up to 4 cm deep; most stops for nothing are those. On the 352 pictures of the arena runs (54 m) it has a crater in the stop zone on
  71 pictures, about 10 of them on open sand; the rest at the foot of banks, walls and big stones, which the lidar sees anyway. 9 craters are on the seven final maps.
- An error of the position while it drives (as the simulator has it) hardly changes this table: craters 88/92 % at 20 cm and at the bumper, 17-22 stops for nothing in 93-95 m.
- Four room runs of 2026-12-22 (259 pictures, seen by no training): no crater anywhere; the "rocks" were a pipe valve and table legs that really stood there.
- **Light helps.** The arena pictures of 2026-12-22 are nearly black (sand at 8-20 of 255). Rendered that dark (5-17), 7-8 of 100 fewer craters and rocks are
  on the map 20 cm before the bumper (40 drives each, so only a hint); craters 8 cm and deeper 80 % both ways.
- **Speed counts more than tilt**: `camera_max_speed` 0.355 in the arena file is 0.28 m/s in sand. Tilting the camera down does not help at the same number
  of stops for nothing: leave it nearly level (0-5 deg down) as it was in the arena, but fixed so that it cannot move, without roll.
  Nearly level it reads its own tilt within 1 deg (arena, against the lidar line); at the 22.9 deg of the room runs 5-6 deg too flat, so a thing at 57 cm would be put at 76.
- Real photos never trained on (`train/crater_ring_test.py`, AUC: 1 = perfect, 0.5 = guessing). Craters: 0.92 on the set used to choose the network (untuned 0.78), but
  0.51 and 0.67 on two others (sandbox seen from above, faint Moon craters). The set kept locked to the end turned out to hold rocks only: 0.986, untuned 0.992;
  with 1 false alarm in 100 it finds 76 % of them, untuned 98 %. For big rocks the tuning made it worse; those the lidar sees.
- Hand-labelled own pictures, locked to the end and never trained on (`train/crater_eval.py --parts test`): craters 8 of 11 (untuned 2), obstacles 49 of 52 (51),
  clear lanes 41 of 44 (38). The 11 craters are large pits from a single older run with the old webcam.
- Real holes in front of the camera it has now, with measured distances: not tested yet. The first thing to do on sand is step B below with dug holes and a tape measure.

**Settings, no code:** detector thresholds and camera pose in `~/.zane/cam_tune.json`, e.g. `{"rock_h": 0.06, "pitch_deg": 13}`
(names: `CFG` in `cam_detect.py`; a typo stops the camera node, so the rover stands still). Driving in `~/.zane/run_args`:
`camera:=true`, `camera_speed:=0.25`, `min_us:=145` (x0.7 in the steer zone must stay above the ~93 us stall), `escape:=false`. Both are read at the next run start.

**New on 24 December** (parameters of `camera_hazards`; research note `docs/research/arena_round2_2026-12-23.md`):
- `pit_span`, `pit_deep`, `pit_rim`, `pit_area`: a crater is closed all round. On every line through it there is higher ground on both sides within `pit_span` (0.70 m; the rulebook's
  are 50 cm at most), so a slope, the ground behind a crest, a valley between heaps and a wide dip are none. `pit_deep` (0.018 m) is its depth below the lowest of these rims in the
  network's answer, which shows about 40 % of the true depth at 0.4-0.7 m and 20 % at 1 m. Not lower: from 0.015 on the flat sand beside a heap becomes a crater. Until 24 December everything
  below the ground plane was one: on the 352 arena pictures 4.7 % of the ground was blocked for nothing, now 1.1 %, and stops for nothing on empty sand fell from 15 to 8 in 93 m.
- `bare_votes`, `bare_side`, `pit_sure`: how much a picture with bare ground at a place takes off the map there. Little from far away (nothing at 1.4 m, where craters are seldom
  seen), and only within the middle of the view. A hollow deeper than 3.5 cm counts fully. Before, pictures from too far off wiped craters away again.
- Ground beside a heap: a row's usual ground comes from the sectors that agree with the one nearest to the ground plane (`prof_same`, 10 %), not from the middle of all nine.
- The ground plane remembers the usual tilt and scale of the last 40 good pictures, so the slope of a heap is not taken for the ground. After a knock it is right again after 20 pictures.
- For dusk, not tried on the rover yet: `meter_ground:=true` (exposure measured on the ground, not on the whole picture), `shutter_ms:=40.0` (twice the light, more blur).

**Tilt (untuned networks only; the fine-tuned one reads it off every picture): on 2026-12-22 the camera was really 22.9 deg down while the setting said 14**, so things were seen late and placed too far out and too far to the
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
| D | camera on, empty lane, 3 runs | any turn = false hazard, open its `_ov.jpg` | false rocks: `rock_h` 0.06, `rock_p90` 0.075. False craters: `pit_deep` 0.025 |
| E | one rock on the line, then one crater, 3 runs each from 3 m | first-seen and turn distance | missed rock: `rock_p90` 0.05, `face_slope` 0.35. Missed crater: `camera_speed` lower |
| F | after E passes | mixed obstacles | `escape:=true` |

**Known limits.** Objects under ~7 cm are often missed. The camera adds hazards to the lidar's, it never removes one. "BLOCKED: no ground in
view" = something fills the picture: it turns away; after 3 s of that the camera counts as not ok and only the lidar steers. A
`cam_tune.json` from before 2026-12-24 may hold `pit_area` in pixels (60; it is m2 now: 0.010) or names that are gone (`pit_core`, `crater_deep_h`, `crater_x`, `jump_*`, `dark_*`, `step`): the camera node then stops at once,
delete them.

**26 December 2026, mount 13 degrees down:** `own_tilt` is off, the measured tilt counts (docs/ARENA_TESTS.md, two faults). The network reads 13 degrees as 3 to 8.
