# agy (Gemini) on the four camera runs of 2026-12-22 (raw answers; round 1 was written before the tilt finding)

Checked and wrong: turn_extra_deg is 0.0 in the used settings, not 5.0; going straight does not fail the curve check (it looks 0.37 m ahead, the steer zone starts at 0.60 m).

## Round 1

### 1) Ranking (Benefit vs Risk), Smallest Change, What Could Go Wrong

1. **A — Tune detector for DA3** (Highest benefit, lowest risk)
   - *Change:* In the camera detector config (outside the four Python files here), set `rock_h` 2.5–3.0 cm, tight row correction, `range` 2.2 m.
   - *Risk:* False positives on floor texture/seams or far-edge depth tilt (±7% at 2 m = ±14 cm), causing unnecessary stops.

2. **B — Look before driving on** (High benefit, low risk)
   - *Change:* [forward_avoid.py:678-683](forward_avoid.py#L678-L683) — record `turn_done_t` in `_on_turn_done`; while `now - turn_done_t < wait_s` (or until a camera frame captured *after* `turn_done_t` arrives), publish `Twist()` and return.
   - *Risk:* Adds ~0.6–0.8 s pause per turn; if camera stalls (`camera_stale_s = 3.0` at [forward_avoid.py:68](forward_avoid.py#L68)), `cam_block` already holds it.

3. **C — Never turn blind** (High benefit, medium risk)
   - *Change:* [avoid.py:29-42](avoid.py#L29-L42) (`find_gap`) / [forward_avoid.py:706-707](forward_avoid.py#L706-L707) (`turn_angle`) — cap single turn or bias toward seen sector.
   - *Risk:* In narrow corridors, capping turns can cause multiple stop-look-turn cycles or oscillation if `turning` direction isn't preserved.

4. **D — "Not moving" = touched something / enable escape** (High benefit, medium risk)
   - *Change:* [forward_avoid.py:57](forward_avoid.py#L57) (`escape:=true`), or in [forward_avoid.py:759-767](forward_avoid.py#L759-L767) trigger a 0.3 m reverse + turn when `stuck_steps > 0`.
   - *Risk:* Reversing without a rear sensor (`back_x = -0.54` m, bucket behind) can back into unseen low obstacles.

5. **I — Dedicated 5 V supply for Pi** (High reliability benefit, zero software risk)
   - *Risk:* Hardware wiring change only; prevents brownouts like the 2 undervoltage events in Run 3.

6. **E — More side room (`side_margin`: 0.05 → 0.08–0.10 m)** (Medium benefit, low risk)
   - *Change:* [forward_avoid.py:42](forward_avoid.py#L42) (note `log.txt:8` shows `side_margin: 0.0`, `body_margin: 0.0` were actually used in these runs!).
   - *Risk:* Tighter gaps become impassable, increasing turns.

7. **H — Keep sensors/model warm while idle** (QoL only, low risk).

---

### 2) Which of A–I Would You NOT Do, and Why?
- **F (Faster: 0.25 → 0.35 m/s):** Do **not** do this yet. At 0.35 m/s with 0.65 s frame age, the rover travels **0.23 m** before a frame is even processed, plus braking distance, leaving almost no margin inside the 1.2–1.6 m effective camera range (and `camera_max_speed = 0.25` at [forward_avoid.py:68](forward_avoid.py#L68) exists for this exact reason).
- **G (Return to start direction / route mode):** Do **not** enable for basic obstacle-avoidance testing. It adds goal-vs-avoid ping-pong complexity (`_committed`, `goal_away_s`) before the base reactive loop is safe.

---

### 3) What Is Missing That Will Bite Next?
1. **`turn_extra_deg = 5.0` stacks on top of STM32 overshoot:** [forward_avoid.py:707](forward_avoid.py#L707) adds ±5° to `turn_angle`, while `log.txt` shows the STM32 already overshoots by 3–5° (asked -25° → turned -28°/-30°; asked -65° → turned -68°). Total error is 8–10°.
2. **`camera_max_speed` silently kills `stuck_push`:** [forward_avoid.py:756-757](forward_avoid.py#L756-L757) clamps `v` to `0.25 m/s` (127 µs) *after* `_plan_speed()` ([forward_avoid.py:744-745](forward_avoid.py#L744-L745)), so `stuck_push_1` (260 µs) and `stuck_push_2` (290 µs) in `log.txt:87,92` never reach the wheels.
3. **`min_valid_ratio = 0.3` disables stuck detection on indoor floors:** `log.txt:9,19,43` show `lidar valid 19%–25%`, which is below `0.3` ([forward_avoid.py:47](forward_avoid.py#L47)). `SpeedPlanner.step()` ([speed_plan.py:34,47,53](speed_plan.py#L34-L53)) treats `valid_ratio < 0.3` as `blind=True`, disabling both ramp-up and `can_push`.
4. **`side_margin` and `body_margin` were `0.0` in the recorded runs:** `log.txt:8` shows `side_margin: 0.0, body_margin: 0.0` (overriding defaults `0.05` / `0.03`), explaining the 1–6 cm table-leg grazes in Run 3.
5. **Camera points under the body are dropped:** `_camera_points()` ([forward_avoid.py:216-218](forward_avoid.py#L216-L218)) deletes points inside `(back_x, front_x) x (-half_width, half_width)`. If the rover turns onto a low rail, those points vanish.

---

### 4) Exact Rules for B, C, D & Scenes to Simulate
- **B (Look before driving):** After `_on_turn_done`, hold `cmd_vel = 0` until a camera frame with `capture_stamp > turn_done_t` arrives (timeout `1.0 s`, fallback to `cam_block` if stale).
- **C (Never turn blind):** Cap single `turn_angle` at **±30°** (`max_turn_deg = 30.0` per step when `use_camera=True`), or prefer the side within `±38°` camera FOV already seen in the last `1.0 s` if its gap is within `20°` of the blind side.
- **D (Touched something):** If `moved is False` for `1.5 s` (`stuck_window_s`) while `v > 0`, **do not** push harder: inject a virtual obstacle at `x = front_x + 0.05 m` (`0.36 m`), back off **0.30 m** at `-0.12 m/s` (`2.5 s`, straight), then re-run `decide()` (or enable `escape:=true` in [forward_avoid.py:57](forward_avoid.py#L57)).
- **Scenes to simulate:** (1) Table legs + 6–10 cm low rail (Run 3); (2) Pipe/rock forcing a turn toward a nearby wall/rail (Run 4); (3) Narrow 0.70 m gap; (4) Dead-end pocket requiring reverse + turn.

---

### 5) Camera Chain Optimisation
**Good enough for now—do not optimise DA3 or threading.** At `0.25 m/s`, `2.5 Hz` (0.4 s period) and `0.55–0.65 s` age mean `0.15 m` travel per frame, well within a `2.2 m` detection range once A and B are fixed.

---

### Verified vs Assumed
- **Verified in files:** All line numbers, parameter values (`side_margin: 0.0`, `turn_extra_deg: 5.0`, `min_valid_ratio: 0.3`, `camera_max_speed: 0.25`), `lidar valid 19–25%`, `stuck_push_1/2` clamping, and Run 3/4 timelines in `log.txt`, `run3_table.txt`, `run4_table.txt`, `jam.jpg`, `height.jpg`, `top.jpg`.
- **Assumed:** Camera detector config parameters (`rock_h`, row correction) live in a separate node not in this folder; `0.30 m` straight reverse is safe enough for workshop tests without rear ToF.

## Round 2

**1. What in `sim.py` is too kind or wrong enough to change the ranking**
- **Perfect escape pose & zero yaw/odom lag (`sim.py:115, 156`):** `gp()` uses exact `p[2]` (no gyro drift or `yaw_timeout_s` lag) and `est` integrates `v*f*DT` without the `±10%` slip noise applied to `q` (`sim.py:157`). `campts()` (`sim.py:83-86`) also places camera memory using ground-truth `p`, not drifting `/odom_yalio`.
- **No `cam_block` (`sim.py:116-120` vs `forward_avoid.py:224-228`):** `sim.py` never stalls forward driving when camera frames are stale/invalid, and `turn` steps cleanly at `1.0 rad/s` without `turn_still_s` coasting or `turn_wait_s` timeouts.
- **Lidar-only collision monitor (`sim.py:156`):** By default `monitor()` only sees `L` (tall objects), and returns a smooth `0..1` slowdown over `0.8 s` (`sim.py:66-71`).
- **Optimistic camera (`sim.py:53, 95-107`):** Fixed `60%` rail / `92%` rock detection, `0` false positives, and immediate marking for `x < 0.75 m`.

**2. What will break on the real rover with `escape: true` + camera**
- **`cam_block` deadlocks escape drives (`forward_avoid.py:391-394, 417-419`):** If `_camera_ok()` is false during an escape `drive` (`v > 0`), `_escape()` publishes `Twist()` (`0, 0`), `self.pose` stops advancing, and it sits until `now >= give_up` (`3 * dur + 0.5`, `forward_avoid.py:415`).
- **`self.pose` freezes without pulses (`forward_avoid.py:330-338, 588-590`):** If `real_speed` is `0` (e.g. `move_min_us: 80.0` or no `esc/pulse_us`), `self.pose` never moves, stacking `grid.mark()` obstacles at `(0, 0)`.
- **Ghost camera cells (`escape.py:72-78`):** `grid.mark()` sets cells to `1.0`. Lidar rays (`grid.update()`) look *over* low obstacles, so camera cells only clear by `half_life_s=5.0` decay (~`6.6 s` to drop below `0.4`).
- **Drop-and-replan loop (`forward_avoid.py:595-601`):** A camera point within `front_x + 0.25 m` drops `self.move` and returns `Twist()`; the next scan re-plans on the same `1.0`-marked grid.

**3. `arc_check: true` traps (`avoid.py:157-168`, `forward_avoid.yaml:44-45`)**
With `real_speed_scale: 2.33` and `arc_horizon_s: 1.5`, `v_real = 0.245 m/s` checks `0.37 m` ahead of `front_x` (`0.68 m` from `base_link`). In narrow lanes, `w = ±0.3` and `±0.15` swing `back_x` (`-0.54 m`) into side walls, while `w = 0.0` hits the steer-zone obstacle. `decide()` then falls back to `_turn_to_gap()` early—turning on the spot even when `stop_distance` (`0.60 m`) is clear, or returning `0, 0, 0` (standing still / triggering `escape`).

**4. Tilt self-check: (a) or (b)?**
**(a) Warn only if `> 2.5 deg` off** (against `pitch_deg + 5.1 = 28.0 deg`). DA3's floor pitch has a `+5.1 ± 0.8 deg` bias (`-26.7` to `-28.8 deg` on the same mount), and starting on a slope or cluttered floor would make (b) silently corrupt the geometry.

**5. Order of floor trials & pass marks**
1. **Static check (`pitch_deg: 22.9`):** Flat floor + 1 box/rail at `0.7–1.5 m`. Pass: distance within `±5 cm`, `0` bare-floor false alarms, self-check within `±2.5 deg` of `-28.0 deg`.
2. **Drive with `arc_check: true, escape: false`:** Simple obstacles + narrow lane. Pass: `0` touches, no repeated stop-turns in clear lanes.
3. **Add `escape: true`:** Confined table-rail scene. Pass: exits wedged state without `cam_block` stalls, `0` touches.

*Verified in `BRIEF2.md`, `sim.py`, `forward_avoid.py`, `avoid.py`, `escape.py`, and `forward_avoid.yaml`. Assumed `camera_hazards.py` and `stm_link` behave as documented in `forward_avoid.py` comments (not read).*
