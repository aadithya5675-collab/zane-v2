# Fable 5.2 (adviser) on the four camera runs of 2026-12-22 (raw answers)

## Round 1 (written before the tilt finding)

**Advisor round 6: improvements after the four DA3 runs (read-only; nothing run)**
  
  V = verified in the brief folder's files; J = judgement. File references are to the copies in `runs4/brief/`.
  
  ## Things in the recordings that are not in your list
  
  - **Side margin is 0, not 5 cm (V):** `log.txt:9` prints `'side_margin': 0.0`. That is why table legs passed 1–6 cm away. Candidate E starts from a wrong premise.
  - **Turns are chained without a look (V):** the −65° turn was ordered 58 ms after the −10° finished (`log.txt:81-82`). In run 4 the gaps were 10 ms and 30 ms (`:194-195`, `:198-199`).
  - **The log overstates the push (V):** it prints 260/290 us while the wheels got R+124 L+130 (`run3_table.txt`, 31.8–35.4 s).
  - **Stuck detection was nearly off (V):** lidar valid share was 30–33 % during the jam, against a 30 % limit below which there is no stuck check at all.
  - **One wheel drops below stall (V):** on a "straight" the heading hold drifts steadily from 127/127 to 147/107 us (`run4_table.txt`, 8.6–23.0 s). In curves a wheel gets 68–84 us, under the ~93 us stall. The speed floor is applied to the mean, not to the slow wheel.
  - **Frames taken mid-pivot enter memory (J):** in run 4 the camera points jump from 7 to 32 during a turn.
  
  ## 1. Ranking (benefit against risk)
  
  1. **A, detector set for DA3.** Without it B and C still miss the rail: `jam.jpg` #62–63 show it in view after the turn, and the row correction erased it.
  2. **I, separate 5 V supply.** No logic risk; two undervoltage events.
  3. **B, look before driving on.**
  4. **C, as a 30° turn cap.**
  5. **D, as a short back-off**, not the escape planner.
  6. **H, G:** later.
  
  ## 2. Would not do
  
  - **F (faster):** results are 0.6 s old and the supply already dips.
  - **E at 8–10 cm:** first set 0.05 and simulate; 10 cm will close the table gaps.
  - **D by switching escape on:** its moves are uncapped and it brings the tabu logic back.
  - **G now:** a separate job.
  
  ## 4. Exact rules for B, C and D (J)
  
  - **B:** after "turn done", hold v = 0 until two valid frames captured at least 0.1 s after the turn ended (two, because of the two-frame confirmation). Time out at 2 s and treat that as camera not ok. Drop frames captured during a pivot. Hook: `_on_turn_done` and `_camera_ok` (`forward_avoid.py:233-237`).
  - **C:** clamp each avoid turn to ±30° (inside the ±38° view), then apply B, then continue the same way. Hook: where `turn_angle` is published.
  - **D:** with the camera on, do not push. After one 1.5 s stuck window:
    - write a hazard line across the bumper (y ±0.24 m, kept 10 s);
    - reverse at most 0.25 m, only back along the rover's own track;
    - re-plan;
    - after two attempts, stop and report.
  - **Scenes to simulate:** empty lane; box; pipe then table rail (run 4); leg gap with rail (run 3); 0.6 m aisle of table legs; dead end.
  
  ## 5. Camera chain
  
  Good enough (J). Do not chase frame rate. The only changes worth making are A, rejecting pivot frames, and publishing the capture time.
  
  ## Adviser 1: if only three changes, in this order
  
  | Order | Change | Pass mark before the rover moves |
  |---|---|---|
  | 1 | A | Rail found in the lane in at least 90 % of recorded frames where it is visible (#62, #63, #69 and after); 0 confirmed false alarms on run 1; labelled set no worse than 75/77 and 47/47 |
  | 2 | B | Replay of runs 3 and 4: no forward command before two post-turn frames; the run-3 jam does not happen; the run-2 box is still passed with at least 15 cm; at most 1.2 s added per turn |
  | 3 | C | No turn over 30°; in the leg-gap scene the rail is never under 0.24 m ahead unseen; box scene at most 3 s slower; no standstill over 5 s |
  
  ## Adviser 2: conflicts and how to test for them
  
  - **A's lower height and longer range fight each other:** ±7 % depth tilt at 2 m is about 2 cm of height, close to a 2.5–3 cm threshold. Use 3 cm to 1.2 m and 5 cm beyond, or keep 1.6 m.
  - **A + B + C:** more hazards, each turn costing about a second, gives a crawl. Adding E leaves no gap, and `avoid.py` then returns "wait" for ever with escape off.
  - **B + two-frame confirmation:** one post-turn frame confirms nothing, hence two.
  - **D + never-forget-near memory:** bumper hazards would persist and wall the rover in, hence the 10 s limit.
  - **D's reverse + C:** the ground behind is unseen, hence own-track only.
  
  Test all chosen changes together, not one at a time, on the six scenes:
  - 0 contacts;
  - no standstill over 5 s (the dead end must end in "stopped, no way", not a loop);
  - at least 70 % of today's distance in 60 s;
  - replays of runs 1 and 2 show no new stops.
  
  Not checked: `escape_sim.py`, `memory.py`, `ground_align.py`, the `a3`/`a4`/`height` pictures, and the firmware's heading hold.

## Round 2 (tilt 22.9, simulation)

**Advisor round 7: attack on brief 2 (read-only; nothing run)**
  
  V = verified in `runs4/brief2/` files; J = judgement.
  
  **Does this change my mind on escape? Yes: switch it on.** My objection was for straight tuning runs, where a stall at capped speed would trigger it falsely. Run 3 showed the alternative, the push/give-up loop, never frees the rover, and 30 % to 7 % is too large to be an artefact. D was my substitute for it; existing code wins. Conditions are in section 2.
  
  ## 1. Where the simulation is too kind
  
  - **Rail misses are independent per frame (V, `sim.py:61`).** On the rover they are correlated: the same view misses repeatedly. This flatters two-frame confirmation and memory.
  - **Camera poses are exact (V, `:51-62`, `:98-101`).** A pivot only halves detection; nothing is ever misplaced, and there is no odometry drift. Idea B exists to fix misplaced points and chained turns, so "B adds nothing" is not shown.
  - **Stuck is ground truth (V, `:163-170`).** The rover needs the lidar check, which sat at 30–33 % valid against a 30 % limit in run 3.
  - **Motion is ideal (V, `:95-96`, `:154-158`).** No coasting, no stalled wheel in curves (the recordings show 68–84 us), exact escape distances.
  - **"Needs help" ignores wandering (V, `:176-178`).** Spinning for 60 s or heading 85° off, as in run 4, passes. Add a progress mark.
  - **No supply dips (J).**
  
  Ranking most at risk: the escape row and the B row.
  
  ## 2. What breaks with escape plus camera
  
  - **Escape drives are not speed-capped (V in the earlier copy of `_escape`; J that it is unchanged).** They use `escape_speed` 0.12, about 142 us, above the camera cap. Set it to 0.107.
  - **Escape's position estimate runs ~20 % long (V for the numbers, J for the effect).** It uses 0.00197 m/s per us; the measured 0.19–0.21 m/s at 127 us is about 20 % less, so moves end short and the grid smears.
  - **Reverses go bucket-first over ground nothing has seen (J).** Ask the simulation what share of the 7–8 % are rear touches.
  - **More 236 us pivots (J).** Both undervoltage events in run 3 were at a pivot or a stall.
  - **10 s cooldown after a failed escape (V, `escape.py`).** The rover stands with pushes still capped.
  
  ## 3. Trap in arc_check
  
  - V (`avoid.py:165-168`): the fallback order is curve, half curve, straight, then pivot. Straight nearly always passes a 1.5 s check, so in narrow lanes it drives straight at the hazard and pivots at the stop zone. Expect more stop-turns, not collisions.
  - V: the check uses 0.245 m/s against a real 0.20 (slightly cautious) and zero body margin.
  - J: camera points within 0.9 m are never forgotten, so points beside the body will veto curves for a long time.
  - Find out why the operator switched it off on 12-19.
  
  ## 4. Tilt self-check
  
  (a), and make it hold AUTO until acknowledged, not only warn. The +5.1° offset comes from six recordings on one floor at one input size, and the offset changed with size before. Log the reading every start; move to (b) after about 20 starts on three surfaces agree within 1°.
  
  ## 5. Floor trials, one setting at a time
  
  | Step | Setting | Pass mark |
  |---|---|---|
  | 1 | Tilt 22.9 only | Empty 3 m: 0 turns. Box at 0.5 and 1.0 m by tape: reported within 5 cm, sideways within 5 cm; first seen at least 1.2 m before the bumper |
  | 2 | + arc_check | Offset box and pipe passed with at least 15 cm; 0.8 m aisle with at most one stop; no wheel under 93 us for over 0.5 s |
  | 3 | + escape | Staged run-3 rail: escape within 3 s of the stall, free within 15 s, at most two entries, no rear touch, no undervoltage |
  | 4 | All three | Five mixed 60 s runs: at most one takeover; count turns ordered under 0.4 s after the previous one |
  
  Not checked: `escape.py` grid marking, `collision_monitor_simple.yaml`, GPT's and agy's answers.
