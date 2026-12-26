# The bucket test and the five arena tests

26 December 2026. All of this ran in the simulator and in a dry launch without motors. None of it has driven on the rover yet.

| Test | What it does | What is on | Put into the arena | Command on the Pi |
|---|---|---|---|---|
| 0 | bucket only: dig, then dump, where it stands | lidar runs but steers nothing | nothing, 1.5 m free behind it | `bash ~/zane-v2/bench/arena_test.sh 0` |
| 1 | forward round obstacles, no goal | lidar alone | tall obstacles (35 cm or higher) | `bash ~/zane-v2/bench/arena_test.sh 1` |
| 2 | the whole sequence | lidar alone | tall obstacles | `bash ~/zane-v2/bench/arena_test.sh 2` |
| 3 | forward round obstacles, no goal | camera alone (the lidar and craters are only recorded) | tall and small obstacles | `bash ~/zane-v2/bench/arena_test.sh 3` |
| 4 | the whole sequence | lidar and camera together | tall and small obstacles | `bash ~/zane-v2/bench/arena_test.sh 4` |
| 5 | the whole sequence | lidar and camera together | tall, small and craters | `bash ~/zane-v2/bench/arena_test.sh 5` |

**The sequence:** 8 m straight, turn 180, dig, 4 m to its left, turn 180, dump, back to the start. "Its left" is after the first 180 turn, so seen from the start the dump point is 4 m to the **right**.

**The AUTO switch starts it.** The command only writes down what the next run does; it stays set until the next command, also after a restart of the Pi. CH6 to AUTO: the rover waits about 10 s, then goes. CH6 out of AUTO: it stops. Every switch to AUTO starts the test again from the beginning, and the place where it stands then is the new start.

A smaller way for tests 2, 4 and 5, here 6 m and 3 m:

    bash ~/zane-v2/bench/arena_test.sh 2 '6,0,E180;6,-3,D180;0,0'

## Before the first drive

1. **Install** (laptop, Pi on): `bash train/out/install/deploy_arena.sh <pi ip>`. It stops the rover program and does not start it again. It sets test 0.
2. **Lift position, at every start of the STM32.** Transmitter off, then:

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lift_pose.py

   It must say `OK: close to dig`, `dump` or `idle`. The encoder knows one turn only: anywhere else the STM32 may count one turn wrong and run the lift past its end. On 26 December it was switched off at 351 degrees, which is no pose. If it says `NOT IN A POSE`, leave the transmitter off and ask Claude first. A magnet gain of 128 means the magnet is too far away or has slipped; then the three poses have to be set again.
3. **Lidar check in the sun** (one minute, motors off):

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lidar_modes.py

   One obstacle 1 m ahead, one 2 m ahead. Then the same with a board held over the lidar so that its head is in the shade.
4. **CH6 out of AUTO**, then `sudo systemctl start zane-run`.
5. **Test 0 with the wheels off the ground**, then on sand. It drives by itself: backwards for 12 s while it digs, up to 0.9 m, and forwards for 4 s while it dumps.
6. **4 m straight on open sand**, measured with a tape, once with each:

       bash ~/zane-v2/bench/arena_test.sh 2 '4,0'
       bash ~/zane-v2/bench/arena_test.sh 4 '4,0'

   Good: 3.6 to 4.4 m by tape. If only the second one is wrong, the height of the camera lens is set wrong: 1 cm too much or too little makes about 4 %. It goes into `~/.zane/cam_tune.json` as `h`.
7. **Camera check on bare sand, motors off, before test 3:**

       bash ~/zane-v2/bench/cam_check.sh 60

   Live picture: `http://<pi ip>:8080/`. Bare sand must stay free of marks. Then put a stone 1 m ahead: it must be marked, at about the right distance. Then dig a hole for test 5: the same. The camera looks 13 degrees down since the rebuild and the network was tuned with a level one. On old sand pictures turned to 13 degrees it saw holes where there are none, but part of those pictures was made up. If bare sand shows holes, leave test 5 out and tell Claude.
8. **Processor check** after the first run with the camera: `vcgencmd get_throttled` must say `0x0`. Tests 3 to 5 measure the way with the camera too (fusion), and that has never run on the Pi. If it says something else, add `fusion:=false` after the way.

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

- 11 m free ahead of the start and 6 m to the side for the long way. About 9 m by 5 m for the short one.
- 1 m free all round the points where it digs and dumps, and 1.5 m beyond the dig point. The turn there and the backing up while it digs do not look at obstacles. If that turn is blocked, it stops for good and does not dig.
- Nobody inside while it drives by itself.

## Was the fusion really on in tests 3 to 5?

The log has to show `camera way: 11 of 12 pictures measured, ... ms each` every 5 s, and more than half of the pictures must be measured while it drives. If the line is missing or says 0, only the lidar measured the way.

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

## What the simulator says

16 drives for each figure, 5 boulders 15 to 20 cm in radius in 13 m by 10 m, tests 4 and 5 with 4 small stones or 6 stones and craters more. The camera is an assumed one with measured error rates. The sun is modelled after the yard recordings of 17 December. With 16 drives a figure moves by about 10 % by chance.

| Test | Good light: no tall thing touched / whole sequence done | Sun: the same |
|---|---|---|
| 1 (90 s forward) | 16 of 16 / no goal | 16 of 16 / no goal, stands without a position for 36 s on average |
| 2 | 13 / 15 of 16 | 14 / 9 of 16, the others stood still |
| 4 | 13 / 14 of 16 | 14 / 14 of 16 |
| 5 | 14 / 15 of 16 | 14 / 15 of 16 |

- It ends about 40 cm from the start in good light, 60 to 70 cm in the sun (typical).
- Small stones and craters were hit about once in 8 to 16 drives.
- The touches looked at one by one: a rock behind it while it backs up to dig, a rock beside it in the turn before the bucket, and one scraped on the way back. So keep those places free.
- Test 3: 10 of 12 drives of 90 s with few obstacles touched nothing, 8 of 16 drives of 45 s with many. The simulated camera does not see walls, so walls are among those touches.
- Test 0: digs first, then dumps, and does not drive forward before that.

## Two faults found on 26 December

- **The arena settings did not count.** In a real launch the usual settings won: 110 instead of 180 us, and no memory of obstacles, so no planned way either. The simulator reads the settings file itself and did not show it. `test_launch_settings.py` now goes through the launch file.
- **The camera's tilt.** The program read the tilt from the picture. For the new mount (13 degrees) that comes out 5 to 10 degrees too flat, and a wall 1.1 m away was put at 3 m and ignored. It now uses the measured 13 degrees. After any knock the tilt has to be measured again.
