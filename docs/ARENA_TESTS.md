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

Opens `http://127.0.0.1:8790`, runs only on the laptop. Three pages: **Run** (what AUTO does, the points: drag them on the map), **Dig and dump** (the poses, **Read** takes one from the rover, the steps in order,
Play shows them), **All values** (every driving value; "Different from tested" lists what was changed). **Undo all** takes back what is not set yet.
**Set values** saves them into the config files and `firmware/stm32_esc/src/sequences.h`, checks them, copies all to the Pi and says when BOOT0 and reset are needed (only when dig, dump or a hand-driving value
changed) or AUTO has to be off. It never drives: that is the AUTO switch. Test: `python bench/test_dashboard.py`.

Set values also copies the program itself, so the rover always runs what is on the laptop, and checks that it starts.

**After a run:** AUTO off, wait 5 s, Runs, Fetch bag. It copies the new recordings to `bags/` and makes a map and a short brief of each (`bench/run_report.py`). What fails, and faults found in a run, are in `bench/dashboard.log` (FAILED, PROBLEM).

## Before the first drive

1. **Install** (laptop, Pi on): `bash train/out/install/deploy_arena.sh <pi ip>`. It stops the rover program and does not start it again. It sets test 0.
2. **Lift position, at every start of the STM32.** Transmitter off, then:

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lift_pose.py

   The travel fits into one turn. The count it prints must fit what you see: 0 dig start, 314 idle, 251 end of the dump, 335 start of the dump (poses of 29 December, `bench/dashboard.json`). If it does not, leave the transmitter off: driving the lift would run it past its end.
   **New pulley or magnet:** transmitter off, arms by hand in the excavate position, cable just tight. Then in the dashboard "Read from rover" at dig start, the same at every other pose, and Set values: it builds and flashes.
   With the old firmware (0 to 344) and the new pulley the lift would wind 60 mm of cable instead of 45: do not drive it before.
   **In MANUAL the lift has no end stops** (CH3 up = arms up, middle = stop, CH3 down = arms down; tilt on CH5). It counts the turns only while the board has power: bring the lift back between dig and idle before you switch
   the power off, or AUTO is a whole turn wrong afterwards.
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
8. **How the board sits in the rover, for the tilt** (once, `zane-run` stopped, nothing moves): `python3 ~/zane-v2/bench/tilt_check.py` on a level floor, again with 3 to 5 cm under both front wheels, again under both left wheels.
   It prints the two settings for `packages/zane_drive/config/stm.yaml`. The dashboard does the first part: All values, Roll filter, Read the level; the direction (145.8) is already in. Every run records the tilt. `level:=true` after the way takes the lidar's echoes of the sand out with it; it is off, and in the simulator it made no difference.
9. **Processor check** after the first run with the camera: `vcgencmd get_throttled` must say `0x0`. Tests 3 to 5 measure the way with the camera too (fusion), and that has never run on the Pi. If it says something else, add `fusion:=false` after the way.

What can be added after the way: `fusion:=`, `craters:=`, `lidar_mode:=`, `escape:=`. Power, camera speed and memory (`min_us:=`, `camera_speed:=`, `memory:=`) do nothing in these tests: they come from `packages/zane_drive/config/forward_avoid_arena.yaml`.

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

The lidar does not see glass, so in the simulator the rover drives into the walls. Three switches in `forward_avoid_arena.yaml` (dashboard: All values, Arena), all off, only with a route (`arena.py`):

- `fence`: keeps 30 cm inside the walls (at the far one, behind the excavation zone, it stops 60 cm short), by the arena's size and the rover's own position. Dig and dump points nearer than it can get to are moved inside: with the usual way the dig point to 7.03 m ahead, 0.27 m right, the dump to 0.27 m ahead, 2.73 m right. Set `arena_back` and `arena_left`: from the rover's middle at the start to the wall behind it and to the wall at its left. It must start facing the excavation zone.
- `board_fix`: corrects the position by four flat white boards, 25 x 25 cm, their middle 27 cm above the sand (the lidar's height), two on the wall behind the start and two on the wall at its left. Measure each from the corner to its middle (`board_back_1` ...). Nothing 12 to 35 cm wide should stand within 60 cm of a board.
- `dig_pick`: digs at the given point as long as there is room to turn and to back up 1.5 m, else at the nearest place in the excavation zone that has it, facing the other way if need be.
- **They need the boards to be seen.** 16 simulated runs each, runs with three wall hits or more: all off 14, all three on 1, all three on but no board seen 6. So check first that the lidar sees them in the sun.
- Use all three together. Fence alone, 5 of 16 simulated runs of 10 minutes still hit a wall three times or more and one finished no round.
- The emergency brake does not know the fence: it only sees what the lidar sees. While it digs, the STM32 drives by itself and nothing looks at the fence.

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
- `level:=true`: no difference in good light, position 15 cm worse in the sun. That is why it is off.

The new way, 10 minutes, 9 x 5 m as in the new rulebook, **walls the lidar can see** (glass: see "Glass walls" above, far worse), 3 rocks and 3 craters, craters on (test 5), gyro creeping 0.3 deg a minute, 12 arenas it was not tried on before:

| rounds in 10 minutes | touched rocks or walls | craters crossed, per run | sand dumped off the middle of the berm | back at the start |
|---|---|---|---|---|
| 5 (least 4) | 0 of 12 runs | 1.2 | 17 cm typical, 9 of 10 under 36 cm | 16 to 35 cm off after each round |

## Changed on 28 December
- **Round after round** until CH6 leaves AUTO (`loop:=true`, see the sequence).
- **The turn before the bucket works counts from the planned leg**, not from the way it came round an obstacle: in the simulator the dump places were 46 cm off before, 17 cm after.
- **Its own pit and heap are no obstacle:** what the camera marks within 60 cm of where its bucket worked does not count. What the lidar sees there still does.

- **Gaps:** any gap under 83 cm cost the planner five times the way, so it went round. Now the cost grows as the gap narrows.
- **Putting a turn off:** "a bit further, then turn" won again and again, 3 m the wrong way in run 175202. The bonus for the heading it has now ends 1 m after a turn.
- **Before the bucket works:** it looks for the turn nearest to 180 that touches nothing and leaves 1.6 m behind it (90 cm if there is none), up to 60 degrees off, moves the point up to 60 cm when there is no room to turn, and a blocked turn no
  longer ends the route: it digs or dumps the way it stands, or leaves the digging out when there is something behind it. The log says so (`route: no room to turn`, `turn blocked`).
- **Starting from standing on sand:** a third push before it gives up.
- **Craters:** when they leave no way at all, not even after backing out, it drives across for 12 s (`route: the craters leave no way`). A crossed crater costs 20 points, standing there the run.

## Two faults found on 26 December

- **The arena settings did not count.** In a real launch the usual settings won: 110 instead of 180 us, and no memory of obstacles, so no planned way either. The simulator reads the settings file itself and did not show it. `test_launch_settings.py` now goes through the launch file.
- **The camera's tilt.** The program read the tilt from the picture. For a steeper mount that comes out 5 to 10 degrees too flat, and a wall 1.1 m away was put at 3 m and ignored. It now uses the measured angle (9.6 degrees since 28 December, `~/.zane/cam_tune.json`). After any knock the tilt has to be measured again.
