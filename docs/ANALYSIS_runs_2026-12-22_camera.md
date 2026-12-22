# The four camera runs of 2026-12-22 (04:49-04:53) and what to change

Recordings `bags/run_20261222_044945 / _045043 / _045153 / _045316`, code 6b2c585, `camera:=true camera_speed:=0.25 escape:=false min_us:=145`.
Nothing below has been applied: settings and logic wait for the operator.

## What happened
| Run | Result |
|---|---|
| 044945 | empty floor, 2.4 m straight at 0.21 m/s, no false alarm |
| 045043 | low box avoided with one turn, 2.0 m |
| 045153 | low box avoided, table legs passed 1-6 cm from its side, then a 65 deg turn into the gap between two table legs. The low rail between them was outside the picture: stuck 19 s, pushing at 124-133 us (camera cap), escape off, operator took over. 4.8 m |
| 045316 | pipe avoided, four turns, then about 85 deg off the start direction; operator took over near the cabinet. 3.3 m |

Turns go 3-5 deg too far. The Pi reported undervoltage twice in run 3 (during the 65 deg turn and while stuck).

## Main cause: the camera tilt setting was wrong
Setting 14 deg, real 22.9 deg. Lidar wall points dropped to the floor and drawn into the pictures: 3751 points, 29 frames, 0.7-3.0 m, median error 2.5 px at
22.9 deg, 164 px at 14 deg; the same tilt at every distance; roll about 3 deg. The 14 deg came from a depth-model fit and had never been checked against the lidar.

| Same pictures, same model | 14 deg | 22.9 deg |
|---|---|---|
| Low box reported within 30 cm of its real place (runs 2 and 3) | 9 of 37 frames | 37 of 37 |
| Pipe, the same (run 4) | 5 of 18 | 13 of 18 |
| Reported distance of a box really 1.0 m from base_link | about 1.7 m | within 3 cm |
| Low rail marked across the lane, 8 frames before the jam | 0-28 % | 42-71 % |
| Labelled set | 75/77, 47/47 clear | 75/77, 47/47 clear |
| False alarms on bare floor | 0 of 157 | 0 of 157 |

Sideways it was wrong too: 20 cm beside the centre line was reported as about 40 cm at 0.76 m from the camera, so outside the rover's path. With 22.9 deg the inner
edges of things agree with the lidar within 0.2 cm (median, 29 edges, not turning).

## Simulation (`bench/camera_sim.py`)
The rover's own decide / turn_angle / escape planner; the lidar sees only tall things; camera with its view, 0.6 s delay, confirmation and memory, misses that last
3 s, hidden things, position slips while turning. "Needs help" = touched something or stayed on one spot over 10 s, in 60 s.

| Setting | Tables with low rails | Rock field | Room run 2 | Room run 3 | Room run 4 |
|---|---|---|---|---|---|
| As it ran | 66 % | 72 % | 28 % | 95 % | 98 % |
| Tilt 22.9 | 34 % | 42 % | 22 % | 88 % | 22 % |
| **Tilt 22.9 + `escape:=true`** | **6 %** | **4 %** | **5 %** | **20 %** | **5 %** |
| The same without the curve check | 14 % | 12 % | | | |
| The same at 0.28 / 0.35 m/s | 14 / 22 % | 20 / 34 % | | | |

50 scenes of 60 s per cell, rooms 40 tries of 45 s. A tilt still 2 deg wrong: 7-16 %, 4 deg wrong: 13-36 % (45 scenes, slightly kinder version).
Limits: the rooms are copies from the recordings, exact to 2-3 cm (run 3 passed legs by 1-6 cm, so its jam is not replayed exactly); nothing about sand, slopes or
craters. In lanes only 60-80 cm wide the right tilt with escape makes the rover more careful: through in 30 % instead of 60 %, but it touches in 3 % instead of 47 % (30 scenes).

## Curve check: the setting is never read
`arc_check: false` (operator, 2026-12-19) is not in forward_avoid's parameter list, so decide() uses its default True: the check has been on in every run since. Proof in
run 3: half-rate curves (0.15 rad/s) only exist with it on. Found by GPT-6.3. The simulation says keep it on.

## Tried and not worth it
Lower height threshold (3.5 / 3 / 2.5 cm: nothing gained, first false alarm at 3 cm), range 2.2 m, half the delay, 20 s memory, waiting for a fresh picture after each turn,
turns limited to 30 deg, 5 cm side room (it turns back at tight gaps), camera points in the collision monitor, lidar points instead of the camera's where both see a thing.

## Order (one change per run, as all three advisers ask: tilt alone first, on an empty 3 m lane and then with a box; escape after that)
1. Tilt 22.9 (`~/.zane/cam_tune.json`), after checking it against a wall with the motors off; mount fixed so that it cannot move.
2. `escape:=true` (`~/.zane/run_args`). It backs up to 60 cm and cannot see low things behind it.
3. `arc_check: true` in the file, so that it says what happens.
4. Own 5 V supply for the Pi. Later: a start check that warns when the tilt reads more than 2.5 deg off (new code; all three advisers: warn, do not correct).

Advisers: `docs/research/{fable52,gpt63,agy}_camera_runs_2026-12-22.md`.
