# The bucket test and the five arena tests

28 December 2026. Tests 4 and 5 have driven the whole practice way on sand that day (8 m, dig, 4 m aside, dump, back): five of nine runs to the end, three were switched off by hand, one only turned (the collision guard had not started). **The way below, after the rulebook of 28 December
and again and again until CH6 leaves AUTO, has only run in the simulator** (29 December: installed on the rover; the operator tried the new dig and dump: works).

| Test | What it does | What is on | Put into the arena | Command on the Pi |
|---|---|---|---|---|
| 0 | bucket only: dig, then dump, where it stands | lidar runs but steers nothing | nothing, 2 m free behind it | `bash ~/zane-v2/bench/arena_test.sh 0` |
| 0, repeated | dig, dump, dig, dump ... until CH6 leaves AUTO | the same; nothing looks behind it | nothing, and up to 2.1 m more behind it for every round (sand, 28 December) | `bash ~/zane-v2/bench/arena_test.sh 0 '' loop:=true` |
| 1 | forward round obstacles, no goal | lidar alone | tall obstacles (35 cm or higher) | `bash ~/zane-v2/bench/arena_test.sh 1` |
| 2 | the whole sequence | lidar alone | tall obstacles | `bash ~/zane-v2/bench/arena_test.sh 2` |
| 3 | forward round obstacles, no goal | camera alone (the lidar and craters are only recorded) | tall and small obstacles | `bash ~/zane-v2/bench/arena_test.sh 3` |
| 4 | the whole sequence | lidar and camera together | tall and small obstacles | `bash ~/zane-v2/bench/arena_test.sh 4` |
| 5 | the whole sequence | lidar and camera together | tall, small and craters | `bash ~/zane-v2/bench/arena_test.sh 5` |

**The sequence** (tests 2, 4 and 5), seen from the start, which is the middle of the start zone, facing the excavation zone:

1. 7.2 m straight on, into the excavation zone (the last 1.5 m of the arena).
2. Turn 90 to the left, dig. The bucket is at the back, so it digs and backs up along the end wall, not against it.
3. To the construction zone beside the start, turn, dump: the sand lands 3.25 m to the right of the start, the middle of the berm.
4. Straight back to the start, round what stands in it. Then again from 1.

**It has no time limit** (operator, 29 December): it starts the next round until CH6 leaves AUTO. When the judges call the end, CH6 out of AUTO; a dig or a dump stops at once then.

The way is `'7.2,0,E90;0,-2.85,D-112;0,0'`: metres ahead and to the left of the start; `E` digs, `D` dumps; the number is the turn before it, + left, counted from the direction of the leg that leads there.
**The rulebook gives the exact places on the day: put them in then.** The old practice way, once:

    bash ~/zane-v2/bench/arena_test.sh 5 '8,0,E180;8,-4,D180;0,0' loop:=false

**The AUTO switch starts it.** The command only writes down what the next run does; it stays set until the next command, also after a restart of the Pi. CH6 to AUTO: the rover waits about 10 s, then goes. CH6 out of AUTO: it stops. Every switch to AUTO starts the test again from the beginning, and the place where it stands then is the new start.

A shorter way for tests 2, 4 and 5, here 5 m:

    bash ~/zane-v2/bench/arena_test.sh 5 '5,0,E90;0,-2.85,D-120;0,0'

## Changing values: the dashboard (laptop)

    python bench/dashboard.py

Opens `http://127.0.0.1:8790`, runs only on the laptop. Pages: **Run** (what AUTO does, the points: drag them on the map), **Dig and dump** (the poses, **Read** takes one from the rover, the steps in order,
Play shows them), **Logic** (switches, only for what is new or still being tried), **Live** (battery, gyro, bucket, serial monitor, transmitter), **Sensors and values** (wall test, TF-Luna test, and the values that still need tuning), **Runs** (Fetch bag, map, report). All other values stay in their config files. **Undo all** takes back what is not set yet.
**Set values** saves them into the config files and `firmware/stm32_esc/src/sequences.h`, checks them, copies all to the Pi and says when BOOT0 and reset are needed (only when dig, dump or a hand-driving value
changed) or AUTO has to be off. It never drives: that is the AUTO switch. Test: `python bench/test_dashboard.py`.

Set values also copies the program itself, so the rover always runs what is on the laptop, and checks that it starts.

**After a run:** AUTO off, wait 5 s, Runs, Fetch bag. It copies the new recordings to `bags/` and makes a map and a short brief of each (`bench/run_report.py`). What fails, and faults found in a run, are in `bench/dashboard.log` (FAILED, PROBLEM).

## Before the first drive

1. **Install** (laptop, Pi on): **Set values** in the dashboard. It copies the program and the settings, and drives nothing.
2. **Lift position, at every start of the STM32.** Transmitter off, then:

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lift_pose.py

   The travel fits into one turn (4096 counts of the encoder). The value it prints must fit the poses in `bench/dashboard.json`. If it does not, leave the transmitter off: driving the lift would run it past its end.
   **The rope slipped or the number is wrong:** untick "CH3 stops at the ends", Set values, bring the arms to dig start, press "The arm is at dig start", Set values.
   **New pulley:** bring the arms to every pose in MANUAL and press Take there in the dashboard, all of them without a reset in between, then Set values: it builds and flashes.
   **In MANUAL too the lift stops at its ends** (`lift_min`, `lift_max` in bench/dashboard.json) (CH3 sets the place: up = top, middle = half way, down = bottom; tilt on CH5. Nothing moves until CH3 is moved). Between the ends the number is the same after every start.
   **Before AUTO put the bucket into the carrying pose.** AUTO holds tilt and lift where MANUAL left them until the first dig.
3. **Lidar check in the sun** (one minute, motors off):

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lidar_modes.py

   One obstacle 1 m ahead, one 2 m ahead. Then the same with a board held over the lidar so that its head is in the shade.
4. **CH6 out of AUTO**, then `sudo systemctl start zane-run`.
5. **Test 0 with the wheels off the ground**, then on sand. It drives by itself: backwards for 12 s while it digs (0.85 and 1.35 m on 22 December), and forwards for 4 s while it dumps.
6. **4 m straight on open sand**, measured with a tape, once with each:

       bash ~/zane-v2/bench/arena_test.sh 2 '4,0'
       bash ~/zane-v2/bench/arena_test.sh 4 '4,0'

   Good: 3.6 to 4.4 m by tape. If only the second one is wrong, the height of the camera lens is set wrong: 1 cm too much or too little makes about 4 %. It goes into `~/.zane/cam_tune.json` as `h`.
7. **Camera check on bare sand, motors off, before test 3:**

       bash ~/zane-v2/bench/cam_check.sh 60

   Live picture: `http://<pi ip>:8080/`. Bare sand must stay free of marks. Then put a stone 1 m ahead: it must be marked, at about the right distance. Then dig a hole for test 5: the same. The new mount (28 December) looks 10 degrees down, lens 22.5 cm above the ground. Measure the angle once it is screwed on (`bench/cam_laser_calib.py`): 2 degrees wrong are fine, 4 are not. It goes into `~/.zane/cam_tune.json` as `pitch_deg`.
   If bare sand shows holes, leave test 5 out.
8. **Processor check** after the first run with the camera: `vcgencmd get_throttled` must say `0x0`. Tests 3 to 5 measure the way with the camera too (fusion), and that has never run on the Pi. If it says something else, add `fusion:=false` after the way.

What can be added after the way: `fusion:=`, `craters:=`, `lidar_mode:=`. Power, camera speed and memory come from `packages/zane_drive/config/forward_avoid_arena.yaml`.

**These tests are set for sand.** On a hard floor the rover is much faster (at least 180 us, about 0.4 m/s) and pushes harder when it thinks it is stuck.

## Test 3, camera alone

- The camera sees about 1.5 m ahead, nothing to the side and nothing behind.
- The last-resort brake works with the lidar, so in this test there is none. **Keep a hand on the transmitter.**
- It sees a wall: five pictures of a cupboard from 26 December, 1.0 to 1.4 m away, came out at 1.05 to 1.15 m. Whether the rover then turns away in time has not been tried. Start it with at least 10 m free ahead.

## The lidar in the sun

This is the weak point of the whole plan. On 17 December the same lidar got 64 % of its beams back in the room and 4 to 15 % outside, minutes later.

- Sunlit obstacles may only show up when they are about a metre away or nearer.
- With no echo at all, tests 1 and 2 stand still and stay there. The log says `the lidar sees nothing at all: standing still`.
- Tests 4 and 5 then go on slowly with the camera alone: `the lidar sees nothing at all: slowly on with the camera alone`. The camera only sees ahead, about 1.5 m far. To the side and behind, the rover then only knows what it saw earlier. If the camera fails too, it stops.
- Because of that, tests 4 and 5 also go on driving when the lidar is covered or broken. Keep a hand on the transmitter.
- So run tests 1 and 2 first in the shade, under cloud or late in the day. In open sun keep a hand on the transmitter.

If another mode sees more in step 3, use it like this:

    bash ~/zane-v2/bench/arena_test.sh 1 '' lidar_mode:=Stability

## Room it needs

- The arena of the rulebook, 9 m by 5 m: 8 m ahead of the start, 4 m to its right, 1 m to its left and behind it.
- 1 m free all round the points where it digs and dumps, and 2 m to the right of the dig point: it looks for a free turn first, but the backing up while it digs does not look at obstacles.
- Nobody inside while it drives by itself.

## Was the fusion really on in tests 3 to 5?

The log has to show `camera way: 11 of 12 pictures measured, ... ms each` every 5 s, and more than half of the pictures must be measured while it drives. If the line is missing or says 0, only the lidar measured the way.

## Glass walls, white boards, dig point (29 December, simulated only)

The lidar does not see glass, so in the simulator the rover drives into the walls. Three switches in `forward_avoid_arena.yaml` (dashboard: Logic), all off, only with a route (`arena.py`):

- `fence`: keeps `fence_m` (20 cm since 30 December) inside the walls, by the arena's size and the rover's own position. For a dig or dump point nearer to the wall than its front may come (`fence_stop_m`) it stops at the nearest place it can get to. Set `arena_back` and `arena_left`: from the rover's middle at the start to the wall behind it and to the wall at its left. It must start facing the excavation zone.
- `board_fix`: corrects the position by four flat white boards, 25 x 25 cm, their middle 27 cm above the sand (the lidar's height), two on the wall behind the start and two on the wall at its left. Measure each from the corner to its middle (`board_back_1` ...). Nothing 12 to 35 cm wide should stand within 60 cm of a board.
- `dig_pick`: digs at the given point as long as there is room to turn and to back up `dig_back_m`, else at the nearest place in the excavation zone that has it, facing the other way if need be.
- **They need the boards to be seen.** 16 simulated runs each, runs with three wall hits or more: all off 14, all three on 1, all three on but no board seen 6. So check first that the lidar sees them in the sun.
- Use all three together. Fence alone, 5 of 16 simulated runs of 10 minutes still hit a wall three times or more and one finished no round.
- The emergency brake does not know the fence: it only sees what the lidar sees. While it digs, the STM32 drives by itself and nothing looks at the fence.

**The setup of 30 December (all three on, `fence_m` 0.2):** two boards 35 x 20 cm. Board 1 stands 54 cm in front of the wall behind and 31 cm behind the bucket, board 2 stands 19 cm from the left wall and 42 cm beside the wheel. `board_back_off` and `board_left_off` are those distances from the walls, a `board_..._2` of 0 means there is none. `board_back_1` 0.75 and `board_left_1` 0.94 are read from a picture, not measured. With two boards only the place is corrected, the heading stays with the gyro. Simulated, 6 runs of 5 minutes: 9.8 wall contacts a run without, 0.7 with all, 0.8 when no board is seen.

First check, motors off: does the lidar see the boards in the sun from 1, 2 and 4 m? The log says `boards: start moved by ...` when they are used.

## After each run, write down

- test number, sun or shade, time
- back at the start or not, what it touched, which crater it drove into
- tape: how far from the planned point it dug and dumped

Then copy the recordings before the battery goes. Every run is in `~/bags/run_<date>_<time>`.

## If it stands still

| Log line | What it means | What to do |
|---|---|---|
| `the lidar sees nothing at all: standing still` | no echo (and in tests 4 and 5 no working camera), too much sun or nothing near | shade the lidar, or place obstacles closer together |
| `route: no position for ...` | the position is not known for the moment | wait 3 s; if it stays, CH6 out of AUTO |
| `camera` ... not ok | the camera program has no picture | CH6 out of AUTO and back starts everything again |

## What the simulator says (28 December, code of that day)

28 drives for each line, the whole sequence with the new rover. False craters as many (one for every 4 m) and as large (half of them wider than 50 cm) as the recordings of
27 December show. The camera is an assumed one with measured error rates. With 28 drives a figure moves by a few drives by chance.

| Arena | Code | finished | touched nothing tall | low stones and craters hit, per drive | time |
|---|---|---|---|---|---|
| 13 x 12 m, 6 boulders, 3 low stones, 3 craters, 60 cm apart | 27 December, craters off | 27 of 28 | 26 | 0.54 | 131 s |
| | now, craters on (test 5) | 28 of 28 | 28 | 0.11 | 161 s |
| 9 x 5 m as in the rulebook, column, 3 rocks, 3 craters | now, craters off (test 4) | 28 of 28 | 27 | 1.82 | 118 s |
| | now, craters on (test 5) | 26 of 28 | 23 | 0.82 | 160 s |

- **So test 4 first, then test 5 if bare sand shows no craters.** In a small arena false craters as large as those of 27 December leave too little room. With few and small ones all 28 finished
  there with craters on too.
- It ends about 45 cm from the start in good light, 50 cm in the sun (typical).
- What was still touched stood behind the rover while it backed up to dig, or beside it in the turn before that. Keep 2 m free beyond the dig point and 1 m round it where you can.

The new way, 10 minutes, 9 x 5 m as in the new rulebook, **walls the lidar can see** (glass: see "Glass walls" above, far worse), 3 rocks and 3 craters, craters on (test 5), gyro creeping 0.3 deg a minute, 12 arenas it was not tried on before:

| rounds in 10 minutes | touched rocks or walls | craters crossed, per run | sand dumped off the middle of the berm | back at the start |
|---|---|---|---|---|
| 5 (least 4) | 0 of 12 runs | 1.2 | 17 cm typical, 9 of 10 under 36 cm | 16 to 35 cm off after each round |

## Changed on 1 January (simulated, not driven yet)

- **In every run since 31 December 18:07 the direction of the lidar was wrong.** In the evening that alone spoiled the place; by midday, when the camera counts most of the way, it is a part of it. The lidar was turned by 90 degrees that day. The wall test on the page then gave -0.112 rad, 16.5 degrees wrong: it had taken the rover's own rear parts, 4 to 20 cm from the lidar, for the wall. So from 31 December 18:07 on the lidar counted the way and saw the boards turned by 16 degrees. Right is **`lidar_yaw` -0.400 (-22.9 degrees)**:

| | -0.112, as it was | -0.400 |
|---|---|---|
| the rover's own rear parts in the scans, against 28 to 30 December | | moved by 90.5 degrees, so -22.4 |
| driving straight, 31 December 19:23 (28 m): the lidar says it goes | 15 to 16 degrees to the left | 0 to 1 degree |
| 1 January 11:29, second dump beside the first, counted again (76 cm by the pictures) | 14 cm | 62 cm, and 74 with the camera's correction below |
| 1 January 10:47, the same (62 cm by the pictures) | 21 cm | 41 cm, and 40 |

  The wall test is repaired (`bench/raw_wall_fit.py`), and the brief of a run now says when driving straight looks like going sideways. That check finds the four evening runs of 31 December and none of 28 to 30 December. By midday it stays silent: the camera counts most of the way then.
- **The light comes on top.** By midday the lidar gets 0 to 6 % of its echoes back (36 to 54 % in the evening) and sees neither the walls nor the boards, so 15 to 26 % of the way is only guessed. The right direction alone does not repair the midday runs: one board in the pictures, used as a ruler, came out 29 cm off its middle before and 30 cm after (18 looks in four runs). By midday the tags have to do it.
- **The camera counted the way 10 % short** in every run since its mount of 28 December. `way_h` (0.25 m, page Sensors and values) is the lens height for that count alone; craters and rocks keep `cam_h` (0.225 m). With 0.25 for the craters too, the recordings of 1 January give 25 marks instead of 19. Measure sand to lens with a tape before changing that one.

| 32 simulated drives at midday, a tag on each of the two boards | counted 10 % short | now |
|---|---|---|
| rounds | 83 | 90 |
| craters driven into | 32 | 13 |
| touches of glass or rocks | 77 (34 in one drive) | 6 |
| place wrong along the arena at the dig end, middle / 9 of 10 | 27 / 89 cm | 12 / 34 cm |

- **ArUco tags on the boards** (`tag_cm`, page Logic, off until the boards carry them): number 21 on the left board, 11 on the board behind the start, black square 18 cm (`docs/ARUCO_A4.pdf`, print at 100 %). Allowed only on the two walls of the start zone, one on each board, matt, shown to the judges at inspection. The program reads a tag up to 5 m away and, drawn into real pictures, up to 73 degrees from the side.
- **Both boards need a tag. The left one stands best 1.6 m from the corner; the one behind can stay at 0.75 m.** At 0.6 m the left tag is at the edge of the picture when the rover dumps, and 4 of 10 stops would miss it; at 1.6 m none. It stays clear of the way there (22 cm or more in 9 of 10 drives; the lidar does not see it by midday). Type the new place on the page Sensors and values only when the board stands there. Not tried: the evening, when the lidar sees the boards too. Simulated at midday with the bucket turn below, 32 drives each:

| boards with a tag, m from the corner | sand off its place, middle / 9 of 10 under | from one dump to the next | rounds | craters driven into | touches |
|---|---|---|---|---|---|
| none | 36 / 91 cm | 27 / 51 cm | 85 | 41 | 80 |
| left 0.6 alone | 23 / 52 cm | 18 / 64 cm | 90 | 22 | 34 |
| left 1.6 alone | 25 / 38 cm | 19 / 39 cm | 81 | 18 | 24 |
| left 0.6, behind 0.75 (1 January) | 13 / 45 cm | 12 / 53 cm | 88 | 22 | 18 |
| **left 1.6, behind 0.75** | **11 / 18 cm** | 10 / 25 cm | 87 | 17 | 7 |
| both 1.6 | 10 / 24 cm | 13 / 32 cm | 86 | 28 | 2 |

- **The bucket is turned on to the dump point** (`dump_aim_deg` 8, page Logic, acts only with the tags on). After the dump turn the rover sees the tag and knows better where it stands, mostly beside its place, and it can only go ahead and back. Now it turns a little more (at most 35 degrees, only if it is more than 8 off), so that the bucket points at the place. In the recordings 34 such small turns (7 to 13 degrees) on sand were off by 3 degrees at most. Simulated, 32 drives each: the sand lies 2 to 7 cm beside the place instead of 11 to 23; from one dump to the next 16 cm instead of 20 (middle), 9 of 10 under 33 instead of 49. The time for a round stays the same.
- **TF-Luna against false craters: no clear gain, its switch stays off.** With many false craters, 16 simulated drives each:

| | rounds | time for a round | craters driven into | touches |
|---|---|---|---|---|
| camera alone | 43 | 123 s | 13 | 7 |
| the TF-Luna takes craters off the map | 43 | 119 s | 10 | 0 |
| it also waits for the beam | 44 | 119 s | 11 | 11 |

  On 1 January its line would have met 3 of 13 marks: it looks at one line straight ahead. Record it on real sand first.
- **Out of the program:** crossing the start zone without stopping, dumping wherever it stands, the guide lines in the picture, the servo and the XIAO of the TF-Luna (all in git, `7787684`).

## Changed on 31 December (simulated, not driven yet)

- **The dump point is where the sand lands**, not where the rover stands: `dump_behind_m` (0.55 m) behind the lidar. Measure one real heap and set it. It drives up to 25 cm before a dump to bring the heap on to the point, and may dump up to 25 deg turned.
- **A crater stays on the map for the whole run** (`keep_craters`), its own tracks are no exception any more. A wheel that drops into one (tilt of `felt_deg` 12 deg or more in the obstacle zone, by the gyro board) puts it on the map too.
- **Speed: unchanged in round 1** (`camera_max_speed` 0.355). Simulated, 12 runs of 10 minutes: at 0.42 everywhere 61 instead of 53 rounds, but 25 instead of 14 craters and low stones driven into. Faster only from round 2 on, where an earlier round drove over no crater and nothing is near (`known_speed` 0.45, switch on the page Logic, **on** since 2027-01-01): 32 runs of 10 minutes each, midday and evening, never helped by a board: 134 rounds instead of 127, craters crossed at 24 places instead of 30, touches at 47 instead of 44. While faster than 0.38 m/s it crossed one crater and touched nothing. It is that fast about 6 % of the time only. Not driven yet.
- **The distance sensors** (`tof`, `luna`): how deep the spot lies under the sand at the wheels, with the tilt of the gyro board taken off. A crater is a hole of `beam_hole_cm` under one beam, or a dip of `beam_dip_cm` where the camera sees a small dip too. Only one ToF sees it: it is put on that side, a small turn is enough; both: in the middle. With `beam_act` off they are only recorded, and the report of the run says for every crater who saw it and how far before the bumper. First a few runs like that, then the limits, then on.
- **The three beams look at the middle 22 cm only, the wheels run 40 cm apart.** A crater at one side is the camera's job alone.
- **Keep `beam_act` off. Simulated with it on (31 December, whole runs, 24 of 10 minutes, sand as uneven as the tilt of 30 December says):**

| | craters driven into | rounds |
|---|---|---|
| camera alone | 17 | 111 |
| with the sensors, the rule as built | 40 | 95 |
| with the sensors, only holes of 8 cm and more, all craters 12-30 cm deep | 22 | 105 |

  What they find lies 10 cm (ToF) or 33 cm (TF-Luna) before the bumper: too late for a small turn. The rover backs out and turns on the spot, three times as often, and gets into other craters. Four of five marks were no crater. Of the 17 craters they would have seen 12 % in time (24 % if deep; 33 % with the ToFs 12 cm left and right).
- **The gyro is what makes these sensors usable** (simulated, sand of 30 December): with its tilt taken off 2 false holes per 100 m, without it 17; driving over a stone of 4 to 8 cm reads as a hole in 3 % of the cases, without it in 60 %. What it cannot do is let them look further ahead or to the side.
- **The TF-Luna stays at 25 degrees.** Flatter it looks further ahead, but finds fewer deep craters (25 deg: 19 %, 20: 10 %, 16: 7 %, 13: 3 %) and more false ones (1.3, 3.3, 5.5, 7.0 per 100 m).
- **Why the camera alone still drove into 17 craters in 24 runs:** 9 of them were on the map already, 5 the camera had found in too few pictures, 3 never. 8 of the 17 came within 12 s of "the craters leave no way, driving across" (said 37 times in the 24 runs), when all craters are ignored.
- **Standing 1.3 s after every big turn, so that the camera can look first, does not help:** 15 craters instead of 17, 107 rounds instead of 111. Not built in.
- **Only the switch ends a run.** Programs that end start again and go on in the same round; a dig, dump or turn that was cut off is done once more; 15 s without a camera (`camera_wait_s`), then on without it. After a power cut of the Pi it waits until CH6 was moved out of AUTO and back: put the rover to the start first.
- **Boards** are matched strictly: a wrong correction is worse than none. Measure them in to 1 cm.
- **Craters are counted from 1.2 m** (`act_near_m`, was 0.75, from the rover's middle). On 30 December a quarter of them were known only 5 cm before the bumper, with 1.2 it is 26 cm. It costs a few false ones: 50 marks instead of 42 in the recordings of 28 and 29 December. Not in the simulator.
- **Big, deep craters:** rendered pictures through the real camera program, 50 drives each at 0.3 m/s. 35 to 50 cm wide and 20 to 40 cm deep: 90 % on the map 20 cm before the bumper, all of them at the bumper. 20 to 50 cm wide, usual depth: 64 and 80 %. Real deep ones were never tried: dig one.

**Simulated on 12 arenas that were not used for tuning, 10 minutes each**, with the heading drift of 30 December (1.4 deg a minute) and boards measured in to 1.5 cm. "Before" is the program that was on the rover on 30 December, with its two boards:

| | before, two boards | now, two boards | now, four boards |
|---|---|---|---|
| rounds in all | 53 | 56 | 55 |
| touches of glass or rocks | 23 | 0 | 0 |
| runs without a touch | 2 of 12 | 12 of 12 | 12 of 12 |
| craters and low stones driven into | 20 | 7 | 10 |
| sand off the middle of the berm, typical / 9 of 10 | 42 / 85 cm | 12 / 20 cm | 9 / 15 cm |

The simulator does not know `act_near_m`, sand that gives way, or the distance sensors.

## Changed on 30 December (simulated and replayed with that day's recordings, not driven yet)
- **Dump (operator, 31 December):** the arm goes up while the bucket tips, every dump of an AUTO run 50 higher than the one before (2897, 2947 ... at most 3200): the berm grows. Then it drives away for 1.5 s at 180 us, still tipped, and only then the bucket goes back to idle: at 95 us it had stood still on sand and scraped the berm. The count begins again 3 s after AUTO is off; a radio gap of up to a minute does not reset it. That drive does not look at obstacles. Not driven yet.
- **Sand is no wall any more while it stands at the start.** Standing still, the lidar met the sand 2.8 m ahead and the planner turned away from it: 40 deg at 16:53, 70 deg at 17:33. A lidar point now counts for the plan when it was seen from two places or from nearer than 1 m.
- **Nothing behind the glass counts** (`fence`): people and things outside the arena are no hazards.
- **Later rounds follow the way of the first one** where it is free (`first_way`). A crater it knows of still counts there.
- **Shorter back-outs:** it tries 10, 20 and 35 cm first and backs out 50 cm (`back_out_m`, the same most as before) only where nothing shorter opens a way; before it was 20, 35, 50. And it stops 8 cm early because it rolls on. With that day's recordings the final program leaves out 5 of the 19 back-outs and asks for 18 cm on average in the other 14; on the day it asked for 25 and drove 30. At most 35 was tried too: at 16:53 it stood at the first crater and needed 50, with less it drives across. The moves of escape mode (25 to 60 cm, when it is stuck) are not changed.
- **The dump point:** the front may come to 25 cm from the fence (`fence_stop_m`) where the bucket works; the way back to the start ends as far from the wall as before. It stops where the turn on the spot carries it on to the point: it turns round a point 12 cm behind the lidar.
- **Each dig 50 cm from the pits before** (`dig_step_m`), standing on none of them, on the same side while there is room. Simulated, a pit is 50 cm from the nearest earlier one in the middle case and closer than 30 cm in one of six (before: half of them): it stops up to 25 cm short, and a degree of heading is 12 cm at 7 m. `dig_pick` now asks for 70 cm behind it (`dig_back_m`): it backs up 30 to 51 cm with the present steps. Once chosen, the place changes only for one that is clearly better, and never back to one it left: it jumped between two places 62 times in a run of 29 December. A single echo further than 1.2 m off no longer moves it.
- **The emergency brake starts itself.** At 16:52 the program that starts it lost one answer and nothing drove.
- **A turn it stopped for is made.** It stopped for a turn of 15 deg, a moment later the way was a degree less off, and it drove on: 40 of the 84 stops of the day (19 of 23 at 17:33). Each costs a stop, and in the simulator most escapes for "not moving" came right after one.
- **The heading is corrected by the boards** (`board_fix`), slowly, between the rounds too: the gyro drifted 1.1 to 1.4 deg a minute at 17:33.
- **Taken out again (operator, 1 January):** crossing the start zone without a stop, and dumping turned the way it goes next. Between two rounds it drives back to the start point and turns to the start heading; at the dump it turns by the angle of the route. When no turn is free it dumps the way it stands.
- **Beside the fence:** a turn at the dump is checked against the glass (20 cm behind the line), the boards and all it knows, not against the line: with the dump point nearer to the fence, 20 to 50 % of the simulated dumps were crooked by more than 15 deg because of that. And shut in between craters and the line it turns round when 5 cm to the glass are left; it went back and forth there, once for 7 minutes (simulated). The line itself is no longer remembered as a thing: it stayed at its old place when the boards moved the start.

**Simulated on 12 arenas that were not used for tuning, 10 minutes each** (curves turn only 0.35 of what is asked, as measured on 30 December). "Before" is the program that is on the rover:

| | like 30 December: before | now | random arenas: before | now |
|---|---|---|---|---|
| rounds a run | 4.3 | 4.8 | 4.7 | 4.5 |
| one round, middle (slowest tenth) | 113 (155) s | 111 (129) s | 113 (146) s | 111 (133) s |
| from the dump to the start zone, with the turn there | 13 s | 9 s | 13 s | 9 s |
| touches of glass or rocks a run | 0.17 | 0 | 0.33 | 0.17 |
| craters and low stones driven into a run | 0.5 | 0 | 0.83 | 0.33 |
| sand off the middle of the berm: middle, worst tenth, worst | 61, 76, 126 cm | 20, 46, 50 cm | 55, 85, 131 cm | 21, 52, 84 cm |
| driven backwards a run | 2.9 m | 1.3 m | 3.7 m | 1.8 m |
| needless stops a minute | 1.2 | 0 | 0.7 | 0 |

The number of rounds is the same within chance (54 and 56 in all): 4 s less in the start zone, but the ways to the new dig places are longer.

## Changed on 28 December
- **Round after round** until CH6 leaves AUTO (`loop:=true`, see the sequence).
- **The turn before the bucket works counts from the planned leg**, not from the way it came round an obstacle: in the simulator the dump places were 46 cm off before, 17 cm after.
- **Its own pit and heap are no obstacle:** what the camera marks within 60 cm of where its bucket worked does not count. What the lidar sees there still does. Since 31 December only inside the start and digging zones and within 60 cm of a dig or dump point of the route: it forgot real craters beside its pit and drove into them (96 simulated runs of 10 min: 59 instead of 77 craters, 432 instead of 434 rounds, no touch in either).

- **Gaps:** any gap under 83 cm cost the planner five times the way, so it went round. Now the cost grows as the gap narrows.
- **Putting a turn off:** "a bit further, then turn" won again and again, 3 m the wrong way in run 175202. The bonus for the heading it has now ends 1 m after a turn.
- **Before the bucket works:** it looks for the turn nearest to 180 that touches nothing and leaves 1.6 m behind it (90 cm if there is none), up to 60 degrees off, moves the point up to 60 cm when there is no room to turn, and a blocked turn no
  longer ends the route: it digs or dumps the way it stands, or leaves the digging out when there is something behind it. The log says so (`route: no room to turn`, `turn blocked`).
- **Starting from standing on sand:** a third push before it gives up.
- **Craters:** when they leave no way at all, not even after backing out, it drives across for 12 s (`route: the craters leave no way`). A crossed crater costs 20 points, standing there the run.

## Two faults found on 26 December

- **The arena settings did not count.** In a real launch the usual settings won: 110 instead of 180 us, and no memory of obstacles, so no planned way either. The simulator reads the settings file itself and did not show it. `test_launch_settings.py` now goes through the launch file.
- **The camera's tilt.** The program read the tilt from the picture. For a steeper mount that comes out 5 to 10 degrees too flat, and a wall 1.1 m away was put at 3 m and ignored. It now uses the measured angle (9.6 degrees since 28 December, `~/.zane/cam_tune.json`). After any knock the tilt has to be measured again.
