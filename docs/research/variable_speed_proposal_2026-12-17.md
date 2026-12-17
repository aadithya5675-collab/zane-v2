# Variable speed: proposal for the operator's OK (Fable 5.2 + agy research, 2026-12-17)

Nothing here is built. No code, config or Pi was touched. Each lettered item is a separate approval, and each one is
**off by default**: with the defaults, the rover drives exactly as today (straight = 178 µs offset = 1322 µs whenever
the strip ahead is clear, pivots at 236 µs, never reverses).

Sources: agy's research `agy_variable_speed_2026-12-17.md`; our code `zane_drive/avoid.py`, `forward_avoid.py`,
`esc_driver.py`, `mixing.py`, `config/esc.yaml`, `config/forward_avoid.yaml`; `PI_SETUP_LOG.md` §21, §25–28;
`train/RESULTS.md` (camera depth); `docs/PLAN_camera_avoid.md`. `train/out/ft4/DEPLOY.md` does not exist yet.

## 0. The one number everything depends on: how fast is 178 µs?
It has never been measured. The only measured speed is **0.078 m/s at 90 µs** (floor, run 20:27:57, §27).
Extrapolating that line gives roughly **0.15–0.25 m/s at 178 µs** (0.15 if speed is proportional to the offset, 0.22 if
it is proportional to the offset above the 40 µs deadband). This is an extrapolation, not a measurement; the ESC curve
may bend. `esc.yaml` itself says `max_wheel_speed_mps: 0.15  # ESTIMATE`.

Stopping check, with reaction time `t` and coast deceleration `a` (unmeasured):

    travel after an obstacle appears = v·t + v²/(2a)   must be ≤ stop_distance − margin = 0.60 − 0.15 = 0.45 m

| Sensor that sees it | t (s) | made of | highest v that fits, a = 1.5 | a = 0.5 (long coast) |
|---|---|---|---|---|
| Lidar | ≈ 0.25 | 73 ms revolution + ~75 ms 3-scan median + 2 ms decide + ≤ 20 ms pulse frame | 0.85 m/s | 0.56 m/s |
| Camera only | ≈ 0.9 | frame up to `camera_max_age` 0.8 s old + one scan tick | 0.43 m/s | 0.36 m/s |

So **if 178 µs is really 0.15–0.25 m/s, today's 0.60 m stop zone already has 2–4× margin, even on the camera alone**,
and no speed reduction is needed for safety. If the measurement comes out above ~0.35 m/s, item C becomes necessary
before camera-only driving in sun.

## 1. What agy got right and wrong for this rover
**Right (kept):**
- The stopping formula `v·t + v²/(2a) + margin` and the point that the camera's risk is its delay, not its accuracy.
- Never ramp a stop: slow-downs and stops must reach the ESC at once. Only speed-ups may be ramped.
- Camera + lidar merged by "nearest wins"; the camera reading short at 1–2 m is the safe direction.
- Without encoders, a forward stall on open sand cannot be told from normal driving. Only a stuck *pivot* is detectable (gyro).
- Measure first: speed, coast, delay, lowest offset that still moves on sand.

**Wrong or not for us:**
- **Cruise guessed at 0.9–1.1 m/s** — 4–6× above our extrapolation. Its conclusions "0.60 m is tight" and "camera-only must
  be capped to 0.67 m/s" follow from that guess, not from our rover. `a_coast` 1.3–1.5 m/s² is also a guess.
- **Lidar delay 0.12–0.16 s** leaves out our 3-scan median filter (~75 ms); use ~0.25 s.
- **"Must run on a fixed-rate 20–50 Hz timer"**: not needed. `forward_avoid` already publishes one command per scan
  (~13 Hz, and scans keep arriving when the lidar is sun-blind), `esc_driver` writes on each command, and its 10 Hz
  watchdog already repeats the frame to the STM32 (300 ms failsafe). A ramp stepped at 13 Hz moves 14 µs per step; smooth enough.
- **"Reverse pulse to get unstuck"**: breaks the never-reverse rule (crash run §21). Not proposed.
- **Speed table (`np.interp`), battery-voltage compensation, stiction kick, tilt and vibration scaling, jerk limiting,
  `nav2_collision_monitor`**: extra layers with no measured problem behind them. We command µs directly; none needed now.
- **`u_max` 200 µs, `d_slow` 1.4 m, `d_stop` 0.75 m**: change what the operator called perfect. Not proposed.
- **Turn scaling with 50°/30° hysteresis**: we already have the equivalent (steer zone, then a pivot that holds its
  direction until the strip is clear 0.15 m further). See D.
- **Confidence = share of valid beams**: on open ground a healthy lidar also returns nothing, so a low share does not
  prove blindness. C below treats "no returns and no camera" as "unknown" and says so.
- Rover length 0.86 m: the code outline is 0.83 m (−0.52 … +0.31). No effect.

## 2. Recommended changes, smallest first

How speeds become pulses today (`mixing.speed_to_pulse`): `offset_us = 50 + 128 · min(|wheel speed| / 0.15, 1)`.
So a straight-line speed factor `k` gives `50 + 128·k` µs on both sides: k = 1 → 178, k = 0.7 → 140.
Today's steer zone (v = 0.7 × 0.15, w = 0.3 rad/s) comes out as **178 µs outer wheel / 93 µs inner wheel**: the outer
wheel is clipped at full, and the inner wheel is already at about the slowest offset known to move (90 µs). So the steer
zone cannot be made slower than 0.7 without stalling the inner wheel; there is only room to make its *entry* smoother.

### A. Steer-zone ramp (1 parameter, ~3 lines in `avoid.decide`)
Today the speed steps from 1.0 to 0.7 the moment anything enters the steer zone (1.2 m past the bumper). Ramp it instead,
using the zone distances that already exist:

    d = (nearest strip point in the steer zone).x − (front_x + stop_distance)        # 0 … steer_distance
    k = steer_speed_factor + (steer_far_factor − steer_speed_factor) · d / steer_distance
    v = forward_speed · k                                                             # w unchanged

- New parameter `steer_far_factor`, **default 0.7 (= `steer_speed_factor`) → identical to today**. Value to try: 1.0.
- With 1.0: at 1.2 m the wheels are 178 / 131 µs (gentle curve), sliding to today's 178 / 93 µs at the stop-zone edge.
  The rover is never slower than today and never faster than cruise.
- Where: the `if ahead.any():` branch of `decide()`; the parameter in `forward_avoid.py` defaults and `forward_avoid.yaml`;
  `CFG` in `test_avoid.py` gets the new key plus one test (factor at both ends of the zone).
- Never-reverse: k is between 0.7 and 1, v stays ≥ 0. Pivots: untouched. STM32: untouched.
- Honest size of the gain: small. It removes one step change; it does not make the rover safer.

### B. Start-up ramp (1 parameter, one pure function + ~6 lines in `esc_driver`)
Limit how fast a wheel's offset may *rise*; falls and stops stay instant.

    new_offset = min(target_offset, max(previous_offset, min_offset_us) + ramp_up_us_per_s · dt)   # rising, same direction
    new_offset = target_offset                                                                      # falling, stop, pivot

- New parameter `ramp_up_us_per_s`, **default 0 → off, identical to today**. Value to try: 180 (50 → 178 µs in 0.7 s).
- Where: `esc_driver`, not `forward_avoid`. It is the one place every command passes (simple run, Nav2, dashboard) and the
  only place that works in µs. Pure helper in `mixing.py` with a test in `test_mixing.py`; called in `_on_cmd` after
  `_pulses()`, with `dt` from the time of the last command. No new timer.
- **Pivots are exempt** (v ≈ 0 branch): small pulses do not turn this rover (§25: 11 % of the rotation asked), and a
  ramped pivot would leave one side pushing forward toward the obstacle while the other ramps.
- Never-reverse: it only limits the size of an offset, never its sign. Watchdog neutral and shutdown neutral bypass it.
- STM32: frames are still repeated at 10 Hz by the existing watchdog. After an STM32 failsafe the Pi does not know the
  pulses went neutral, so the first frame after it is a step; acceptable. (Later the ramp could live in the STM32, which
  makes the pulses; not now.)
- Only worth doing if the gearboxes clunk or the wheels dig in at start. Nobody has reported that. Ask the operator.

### C. Low-confidence cap (2 parameters, ~8 lines in `forward_avoid._scan`) — only after `PLAN_camera_avoid` step 3
When neither sensor can confirm the strip ahead, drive slower instead of at full cruise.

    ratio = valid beams within ±30° of straight ahead / all beams in that sector      # finite and > range_min
    blind = ratio < min_valid_ratio  and  no camera points younger than camera_max_age
    if blind and v > 0:  v = v · blind_speed_factor                                   # after decide(), pivots untouched

- `min_valid_ratio` **default 0.0 → never blind, identical to today**; `blind_speed_factor` default 0.7 (→ 140 µs both
  sides, 1360 µs). Do not go below ~0.35 (≈ 95 µs): lower offsets may not move on sand.
- Value to try for `min_valid_ratio`: 0.15 (sun gave 5–12 %). The indoor/shade value must be read from a bag first (M5).
- Limit: open ground with nothing in range also reads "blind" when the camera is off, so lidar-only outdoor runs would
  cruise at 140 µs. With the camera on and fresh, cruise stays 178 µs.
- If the measured cruise is above the camera row of the table in §0, add a second factor for "camera fresh but lidar
  blind". Not proposed until the measurement says so.
- Never-reverse: scales v down toward 0 only. STM32: untouched.

### D. Turn scaling — recommend **no change**
Already there: steer zone (curve at reduced speed), then a pivot with direction memory and a 0.15 m release margin.
agy's version needs an "arc toward the gap" mode that `decide()` does not have; adding it is new logic, not tuning.
If turns ever feel too sharp or too lazy, `steer_rate` and `steer_speed_factor` are the existing knobs.

### E. Stuck-pivot warning (1 parameter, ~12 lines + an IMU subscription in `forward_avoid`) — last
    if turning ≠ 0 for longer than stuck_time_s  and  mean |gyro z| over that time < 0.05 rad/s:  log "pivot stuck"

- `stuck_time_s` **default 0 → off**. Value to try: 2.0. (At 120 µs the rover pivoted at 0.19 rad/s; 236 µs is faster.)
- Action: **log line only**, shown on the dashboard. No wiggle, no reverse, no direction flip — those are new behaviour
  and need their own approval after we see how often it fires.
- Needs `/imu/data` to be live. It was frozen (one constant value) in this morning's four training runs
  (`train/RESULTS.md`); check M6 first or E would fire on every pivot.
- A forward stall is not detected (no encoders). That stays an operator call.

### Not proposed
Faster than 178 µs when the way is clear (operator: speed is perfect; the lidar cannot confirm "clear" in sun), speed
tables, voltage compensation, tilt/vibration scaling, a separate safety node.

## 3. Measurements needed first

| # | What | How | Motors |
|---|---|---|---|
| M1 | Speed at 178 µs | 3 m between two tape marks after a 1 m run-up; phone video; v = 3 / t. Three passes | yes |
| M2 | Coast distance | Operator presses Stop as the bumper crosses a mark; tape from mark to bumper at rest. a = v² / (2·coast) | yes |
| M3 | Lidar delay | From the same bag: time from a point entering the stop strip in `/scan_raw` to `esc/pulse_us` changing | bag only |
| M4 | Lowest offset that moves on sand | Only if A/C values below 0.7 are ever wanted. Not needed for the values proposed | yes |
| M5 | Forward valid-beam share, shade vs sun | Count on `/scan` in existing bags (indoor run and a sun run) | no |
| M6 | Gyro z during a pivot | `/imu/data` in a bag: non-zero and changing while `esc/pulse_us` shows a pivot | no |
| M7 | Camera frame age at merge | Log `now − stamp` when `/scan_camera` points are appended (after PLAN_camera_avoid step 3) | no |

M3, M5, M6 need no driving and may already be answerable from today's bags.

### 20-minute test (M1 + M2), only after the operator says "run motors"
Shade or indoors, flat, a straight 6 m lane cleared, nothing within 1 m of either side, soft box (cardboard) at the far
end, one person at the dashboard Stop, one filming from the side. Config exactly as today; nothing new enabled.
1. (3 min) Tape marks at 0 m (start, bumper on it), 1 m, 4 m, and the box at 6 m. Rover square to the lane.
2. (2 min) Motors off: Start run in dry mode, check the log shows `clear: forward` and `esc/pulse_us` 1322/1322.
3. (6 min) Three passes with motors: Start run, film the bumper passing the 1 m and 4 m marks, press **Stop as the
   bumper crosses 4 m**, do not touch the rover until it rests, tape from the 4 m mark to the bumper. Carry it back.
4. (4 min) One pass without pressing Stop: let it meet the box by itself; tape the closest the bumper came before the
   pivot started (should be ≈ 0.60 m minus the travel in §0).
5. (5 min) Read the video times → v; fill §0's table with the real v, coast and a. Bag saved as usual.
Abort: Stop at once if it drifts toward a lane edge, or if anything reverses.

## 4. Risks
- **The speed is unknown.** Every "no cap needed" statement above assumes ≤ 0.35 m/s. M1 decides it.
- A: with `steer_far_factor` 1.0 the rover enters the steer zone faster than today (178/131 instead of 178/93 µs), so it
  turns away later. It still reaches today's values at the stop-zone edge, and the stop zone is unchanged.
- B: a ramp in `esc_driver` also slows the start of Nav2 / dashboard driving, not just the simple run. Pivots must stay
  exempt or avoidance turns get weaker. Step size depends on the command rate (fine at 13 Hz, coarse below 5 Hz).
- C: "blind" cannot be told from "open ground" on lidar alone; the cap is only as good as the camera's freshness stamp.
  A camera frame the aligner rejects publishes nothing (by plan), which correctly counts as not fresh.
- E: a frozen IMU makes it fire always; a pivot against a soft mound may still turn slowly and not fire.
- All items: floor measurements do not carry to M-sand; repeat M1/M2 on sand before trusting margins there.
- Every new parameter is one more thing to mis-set. If A–E are all approved, that is 5 parameters; A alone is 1.
