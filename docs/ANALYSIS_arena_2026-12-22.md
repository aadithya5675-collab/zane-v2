# Sand arena: why it got confused on 2026-12-22, and what was changed (2026-12-24)

Everything here is switched on by `run.launch.py arena:=true` (`packages/zane_drive/config/forward_avoid_arena.yaml`). Without it the driver gives the
same command as before in every one of 11,120 replayed steps (floor, floor with camera, floor route, sand with yesterday's settings).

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
The real driver and `gyro_odom`, uneven sand, rocking as measured (1.7 deg), rocks 15-40 cm high, a turning centre that wanders. The sand was fitted to the
table of point 4. **None of this has been driven yet.** About 3 of 48 runs is chance.

Routes of about 13 m with three waypoints and at least 360 deg of turns, 180 s at most, lidar 22 cm high and 2 deg nose-down unless it says otherwise:

| | routes | no contact | arrived | time | turns | longest on one spot (median / 90 % / worst) |
|---|---|---|---|---|---|---|
| final settings | 96 | 86 | 96 | 76 s | 13.3 | 7 / 12 / 20 s |
| yesterday's settings | 96 | 20 | 48 | 112 s | 29.1 | 51 / 146 / 180 s |
| final, lidar 27 cm level (as now) | 96 | 70 | 96 | 65 s | 9.9 | 7 / 12 / 67 s |
| final, heavier sand (0.0028 m/s per us from 110 us) | 96 | 82 | 91 | 92 s | 15.0 | 8 / 13 / 17 s |
| final, rougher sand (waves 11 cm) | 96 | 83 | 65 | 118 s | 33.8 | 10 / 15 / 22 s |
| final, lighter sand (0.0045 from 95 us) | 96 | 86 | 96 | 65 s | 12.5 | 6 / 11 / 17 s |
| final, nearly empty 9x5 m arena | 96 | 90 | 96 | 64 s | 9.3 | 7 / 9 / 18 s |
| room floor, indoor settings | 96 | 16 | 41 | 83 s | 25.9 | 75 / 158 / 177 s |

"Arrived" allows for passing within 0.5 m of a waypoint, or 0.8 m if something stands on it: the end was 44 cm off (median), 120 cm at worst. Yesterday's settings do not have that
rule, and they were given the new position tracker, not yalio. The last row says that the indoor settings are no better in such a full arena: the room was easier.
**Weak point: much rougher sand** (waves of 11 cm instead of 8): a third does not arrive in time.

No route, just drive and avoid, 60 s:

| | runs | no contact | driven | turns | powered but not moving | longest on one spot |
|---|---|---|---|---|---|---|
| final settings | 120 | 117 | 15.5 m | 8.1 | 0.5 s | 5 / 8 / 12 s |
| yesterday's settings | 120 | 57 | 11.6 m | 4.9 | 3.5 s | 10 / 35 / 56 s |

What still touches: rocks 20-24 cm high, at or just under the scan plane, mostly while it turns beside them.

## Low rocks and craters: the camera's job
The lidar cannot see them. Simulated routes with six of them each and at most 240 s; the simulated camera misses some, as the real detector does:

| 96 routes each | no contact with high things | low things hit per route | routes that hit none | arrived | time |
|---|---|---|---|---|---|
| no camera | 78 | 3.18 | 18 | 94 | 115 s |
| camera, rocks as their front line, kept 6 s | 85 | 1.59 | 40 | 87 | 124 s |
| rocks whole, kept 60 s, the planner knows them | 91 | 1.29 | 46 | 90 | 117 s |
| **the same and an 8 cm ring round them (final)** | 94 | 0.88 | 55 | 90 | 133 s |
| 15 cm ring (95 routes) | 86 | 0.94 | 52 | 74 | 140 s |

So 41 of 96 routes still hit a low rock or crater. More than half of those hits are things the camera had not found, most of the rest are turns on the spot beside
something it saw a while ago. Routes that did not arrive ran out of time.

`docs/CAMERA_TUNING.md` has what the detector itself can do.

## Rules
Arena walls may not be used for navigation. `gyro_odom` uses only short pieces of contour: of the points on walls 1 % are left in simulated arenas, on average 3 % of
the points it uses (90 % of the scans: under 13 %). The avoidance still turns away from a wall it sees. Ask the organisers whether that is allowed.

## Lidar mount
Realistic sand, contact-free runs without a route (of 55) and with one (of 33):

| Height, tilt | no route | route |
|---|---|---|
| 27 cm, level (as now) | 47 | 21 |
| 27 cm, 2 deg nose-down | 48 | 27 |
| 22 cm, level | 53 | 27 |
| 22 cm, 1 deg | 51 | 30 |
| **22 cm, 2 deg** | 55 | 30 |

Lower would be better, but **the mount stays at 27 cm and level** (operator 2026-12-23: no room to lower or tilt it). Rocks up to about 27 cm then pass under the scan
plane, so **the camera has to be on**. Final settings on this mount, 96 routes each:

| | no contact with high things | low things hit per route | arrived | time |
|---|---|---|---|---|
| camera off | 70 | 0.31 | 96 | 65 s |
| **camera on** | 87 | 0.05 | 96 | 81 s |
| camera on, six low rocks and craters more | 79 | 0.62 | 93 | 106 s |

Simulated camera, not driven. Nothing in the lidar's view; a bracket at most 3 cm wide. Measure its angle, position and height again after the rebuild.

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
