# Sand arena: why it got confused on 2026-12-22, and what was changed (2026-12-24)

Everything here is switched on by `run.launch.py arena:=true` (`packages/zane_drive/config/forward_avoid_arena.yaml`). Without it the driver gives the
same command as before in every one of 11,276 replayed steps (floor, floor with camera, floor route, sand with yesterday's settings).

## Why it travelled well in the room and badly in the arena

1. **It took wide open places for tight ones.** The check "is this a tight spot?" added up the two turns that get it past an obstacle. An obstacle that is
   easy to pass needs only small turns, so the easier it was, the tighter the spot looked. Then it went into escape mode: 45-60 deg turns, undone at once by
   the turn back to the waypoint. In the arena logs 7 of 11 avoidance decisions were such "tight spots" (window 40-55 deg); in the room 1 of 11, 13 of 45,
   0 of 11 and 0 of 17. On all 15 arena recordings: 184 scans in which it has to turn away, 38 called tight, **0 of them really tight**.
   The mistake came in on 2026-12-19, when the search for a gap was made to stop at the first gap. It is there indoors too, and unchanged there.
2. **A waypoint passed 30-40 cm to the side never counted as reached**, so it turned round to go back to it.
3. **It planned 1.2 m ahead only**, so it turned back to the rock it had just avoided: 1189 deg of turns on a route that needs 360.
4. **Sand needs more power.** It stood still 62 % of the time at 80-130 us, 8 % at 130-180 us, 1 % from 212 us. Sand needs about 104 us before anything
   moves (floor: 63), then 0.0037 m/s per us.
5. **The position (yalio) jumped**: few walls, half of the beams come back empty, the rover rocks. In the room it is good.
6. **The scan plane rocks with the rover**: now and then it touches the sand ahead (a wall for a moment) or passes over a low rock.

## What is new (only with `arena:=true`)

| New | What it does | Setting |
|---|---|---|
| `gyro_odom.py` | position from the gyro's heading, matching scans and the middles of rocks, heaps and posts as landmarks (`use_marks`), without yalio, EKF or SLAM; says when it is lost | launch file |
| tight-spot check | tight is only where the body cannot swing round | `open_ground` |
| waypoints | driving past within 0.5 m counts; 0.8 m if something stands on it. Never at an excavate or dump waypoint | `goal_pass_m`, `goal_give_m` |
| route planner (`goal.py plan_grid`) | the quickest free way to the waypoint round everything it remembers, on a grid; it keeps its way unless another is clearly quicker | `route_plan` |
| memory | what was there for 1 s, seen from two places 25 cm apart, stays an obstacle for a minute; sand seen for a moment or from one place only does not; it looks round 1.5 s before it moves | `world_memory`, `wm_*` |
| not moving | two stronger pushes (240, then 290 us); if they fail, it backs out (beside a rock straight back) and keeps the place as an obstacle for a minute. The same for a turn that is blocked | `push_first`, `stuck_steps`, `bump_keep_s` |
| waypoint inside a heap | given up when it gets no nearer for 8 s, it goes to the next | `goal_give_m` |
| clearance | 15 cm to the side, 9 cm when turning; it turns round a point 12 cm behind base_link | `side_margin`, `body_margin`, `pivot_x` |
| power | at least 180 us | `min_us` |
| safety | the lidar sees nothing at all: it stands still. A turn before digging that was blocked or not reported: it does not dig | - |

Tried and dropped, because none was better on new arenas: a filter for the tilted scan plane, planning while curving, three small pushes, backing out without a push, wider rings
round what the camera sees, a price per turn, driving slower, a wider least width for craters. The full list: `docs/research/arena_round2_2026-12-23.md`.

## On the 15 real arena recordings
- `gyro_odom` against the arena walls (a yardstick for the check only): after 10 s of driving 5 cm off (median), 16 cm (90 %); before the landmarks 9 and 52 cm.
- Decisions with the final settings (`bench/arena_replay.py`, 3.5 min of driving): **1 stop for nothing** (170619; 0-2 from one replay to the next), 0 curves for nothing. Something
  real stood in the stop zone for 0.6 s in all; for a quarter of that it did not stop yet.
- Route planner, a waypoint 3.5 m ahead every 4 s: 679 plans in 208 s of driving, always a way, its mind changed by more than 20 deg 4 times. 9 ms a plan on the laptop (worst 22);
  on the Pi not measured yet, it warns above 120 ms.
- The committed package ran through 174203 in ROS without an error, an earlier state of it through 171238 and 174038 too.

## In simulated arenas (`bench/arena_sim.py`)
The real driver, planner, position and camera map run on simulated scans and a simulated camera that misses craters and stones as often as the real network does on
drawn pictures (but reports too few false craters, see the second table). Sand fitted to the arena runs (point 4), rocking 1.7 deg, waves of 8 cm, the lidar 27 cm high and level as it is mounted. Every row is on arenas that were
never used to choose a setting. 10 x 7 m: 5 rocks 15-40 cm high, 2 heaps, 4 thin posts, and 3 low stones and 3 craters that only the camera can see; three waypoints, about 13 m, 240 s at most.
**Nothing of this has been driven yet.**

![one arena, three versions](arena_paths_2026-12-24.png)

One arena, three versions: 22 December not finished after 240 s (8 m, 40 turns), 23 December 120 s (19 m, 29 turns), 24 December 73 s (15 m, 13 turns).

Clean: no rock or stone touched and no wheel more than 3 cm past the rim of a crater.

| | routes | clean | arrived | time | rocks touched | low rocks touched | craters driven into | turns | driven |
|---|---|---|---|---|---|---|---|---|---|
| this version | 144 | 87 % (±3) | 99 % | 86 s | 0.01 | 0.04 | 0.08 | 10.8 | 17.7 m |
| version of 23 December | 144 | 67 % (±4) | 86 % | 139 s | 0.03 | 0.16 | 0.17 | 20.0 | 24.1 m |
| version of 22 December | 72 | 4 % (±2) | 17 % | 221 s | 0.89 | 0.61 | 0.25 | 24.3 | 8.6 m |
| only part of a crater on the map | 72 | 88 % (±4) | 100 % | 80 s | 0.01 | 0.04 | 0.07 | 9.2 | 16.6 m |
| four times as many false craters | 36 | 94 % (±4) | 100 % | 84 s | 0.00 | 0.03 | 0.03 | 10.2 | 17.5 m |
| ten times as many false craters | 36 | 81 % (±7) | 100 % | 97 s | 0.03 | 0.14 | 0.08 | 14.5 | 19.5 m |
| turns round a point 20 cm behind, not told | 14 | 57 % (±13) | 100 % | 76 s | 0.00 | 0.29 | 0.14 | 7.1 | 16.3 m |
| rough sand, version of 23 December | 36 | 58 % (±8) | 78 % | 150 s | 0.08 | 0.19 | 0.28 | 20.8 | 26.0 m |
| arena as in the rulebook, 9x5 m | 72 | 83 % (±4) | 100 % | 86 s | 0.00 | 0.11 | 0.10 | 10.5 | 17.2 m |
| the same, without landmarks | 72 | 81 % (±5) | 100 % | 86 s | 0.01 | 0.11 | 0.08 | 11.5 | 17.1 m |
| the same, version of 23 December | 36 | 69 % (±8) | 86 % | 125 s | 0.03 | 0.11 | 0.19 | 14.8 | 22.3 m |
| the same, version of 22 December | 24 | 0 % (±0) | 29 % | 189 s | 0.96 | 0.83 | 0.42 | 12.7 | 9.0 m |

**With a camera that also makes the real one's false craters** (`EYES=shape`, `bench/arena_shape.py`: the true shape of the sand, blurred as the network's answers are, goes through the
rover's own camera program). 8.3 x 6.6 m, fewer things than above. This version of the driver in every row, only the crater rule differs:

| | routes | clean | arrived | time | rocks touched | low rocks touched | craters driven into | turns | driven |
|---|---|---|---|---|---|---|---|---|---|
| sand as in the arena, old crater rule | 10 | 100 % (±0) | 100 % | 104 s | 0.00 | 0.00 | 0.00 | 15.9 | 20.8 m |
| the same, **new rule** | 10 | 100 % (±0) | 100 % | 77 s | 0.00 | 0.00 | 0.00 | 9.1 | 15.8 m |
| rougher sand, old rule | 18 | 89 % (±7) | 61 % | 178 s | 0.00 | 0.00 | 0.11 | 31.5 | 31.8 m |
| the same, **new rule** | 18 | 89 % (±7) | 89 % | 119 s | 0.00 | 0.00 | 0.11 | 18.8 | 21.9 m |
| sand as in the arena, other arenas, old rule | 12 | 83 % (±11) | 83 % | 137 s | 0.00 | 0.00 | 0.17 | 22.8 | 25.7 m |
| the same, **new rule** | 12 | 75 % (±12) | 100 % | 95 s | 0.00 | 0.08 | 0.17 | 13.7 | 19.4 m |

- The old rule took everything below the ground plane for a crater, also slopes, valleys and wide dips. On rough sand these joined to walls across the arena, and it turned to and fro.
- All three pairs together, 40 routes each: 38 instead of 31 arrive, 35 instead of 36 are clean. So it gets there more often and faster, and touches things about as often.
- "Sand as in the arena" has the tilt and relief that the camera measured in the recordings of 2026-12-22; the rougher sand about 1.5 times that. On sand twice as rough (8 cm waves) the new rule did not arrive either
  (0 of 4 routes in 240 s; the old rule 0 of 4 with drawn pictures and the real network).

- The version of 22 December is the one that drove in the arena (lidar only, 150 us), here even with the new position. Its result fits what was seen: it stands and turns.
- Until 24 December the simulator took craters for walls. The older tables in the research note are from before that and do not compare with this one.
- What it still touches (0.01 rocks, 0.04 low rocks and 0.08 craters a route) are mostly shallow craters and low stones the camera had in view and did not report, then things beside it while it turns, about 1 cm deep.
  Better depth from the camera helps more than anything in the driving: with a perfect camera 88 %, with a perfect position 86 %.
- Not in the simulator: sinking in, a wheel that slides back into a crater, sunlight on the lidar, people. A wheel in a crater costs nothing afterwards.
- In the arena of the rulebook the landmarks make the position better (more than 10 cm off after 10 s: 11 instead of 17 %), but the routes are as clean without them.

## Low rocks and craters: the camera's job
The lidar cannot see them, and rocks up to 27 cm pass under its beam now and then. `docs/CAMERA_TUNING.md` has what the detector itself can do.
Drawn drives straight at the thing, share on the map 60 / 40 / 20 / 0 cm before the bumper: low rocks 82 / 90 / 92 / 92 % (12 cm and higher 100 %), boulders and heaps 100 %, craters 49 / 69 / 84 / 86 %
(7 cm and deeper and 30 cm and wider: 72 / 82 / 98 / 98 %). The shallow and narrow ones are missed. **No real crater has been tested yet.**

## Rules
Arena walls may not be used for navigation. `gyro_odom` uses only short pieces of contour: of the points on walls 1 % are left in simulated arenas, on average 3 % of
the points it uses (90 % of the scans: under 13 %). The avoidance still turns away from a wall it sees. Ask the organisers whether that is allowed.

## Lidar mount
**It stays 27 cm high and level** (operator 2026-12-23: no room to lower or tilt it), so the camera has to be on in the arena. Nothing in the lidar's view; a bracket at most
3 cm wide. Measure its angle, position and height again after the rebuild.

## Before and at the first drive
1. Motors off, after the rebuild: measure the lidar's angle, position and height (four sides against a wall) and the camera's position and tilt. Nothing of the new mechanism may stand
   in the lidar's view outside x -0.535 to 0.325 m, y +-0.245 m. A changed outline goes into the settings.
2. Motors off, everything running: `/odom_gyro` at 12 a second or more, `/camera/status` ok, no "route planner took" warning, processor and voltage with the camera on.
3. Motors off, camera: about 30 pictures of two to four dug holes (20 cm wide and 8 deep, 40 and 15, 15 and 5), of footprints and of a 10 cm stone at 0.5, 1.0 and 1.4 m by tape measure.
   This is the only thing that can tell how well it sees real craters.
4. First drive: 4 m straight on over open sand, somebody at the transmitter, nobody else near. Passed: no `stuck_push` or `escape` in the log while it moves, `/odom_gyro` within 10 % of the
   tape measure. Then stones without waypoints, then a route.
5. Whoever walks beside it takes its position along: nobody in the arena while it drives by itself.
6. The new mechanisms move the weight back, and with it the point it turns round (now taken as 12 cm behind base_link; the front corners then swing 49 cm). After some 20 turns,
   best in a room: `python bench/turn_centre.py bags/run_...` and put the first number into `pivot_x` (the room runs from before: -0.12, twice, from 88 turns).
