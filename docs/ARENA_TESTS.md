# The four arena tests

Written 24 December 2026. All of this was tried in the simulator, on old recordings and on drawn pictures. None of it has driven on the rover yet.

| Test | Put into the arena | What is on | Command on the Pi |
|---|---|---|---|
| 1 | tall obstacles only (35 cm or higher) | lidar alone | `bash ~/zane-v2/bench/arena_test.sh 1` |
| 2 | tall and small obstacles | lidar and camera | `bash ~/zane-v2/bench/arena_test.sh 2` |
| 3 | tall, small and craters | lidar and camera | `bash ~/zane-v2/bench/arena_test.sh 3` |
| 4 | the same as 3 | lidar and camera, and the camera also measures the way driven (fusion) | `bash ~/zane-v2/bench/arena_test.sh 4` |

The way is 8 m ahead, then 4 m to the side. Add `bucket` for the whole sequence: 8 m, turn, dig, 4 m, turn, dump.

    bash ~/zane-v2/bench/arena_test.sh 3 bucket

Another way, for a smaller arena: 6 m ahead, 3 m to the side.

    bash ~/zane-v2/bench/arena_test.sh 3 '6,0;6,-3'

The command only writes down what the next run does. The rover drives when CH6 goes to AUTO, and each switch to AUTO starts a new run.

## Before the first drive

1. **Install** (laptop, Pi on): `bash train/out/install/deploy_arena.sh <pi ip>`. It stops the rover program and does not start it again.
2. **Measure after the rebuild.** The old numbers are wrong as soon as something was moved:
   - lidar: height, place, angle (four-wall test as before)
   - camera: height of the lens over the ground, how far it is in front of the turning centre, tilt
   - outline and weight
3. **Lidar check in the sun** (one minute, motors off):

       sudo systemctl stop zane-run
       python3 ~/zane-v2/bench/lidar_modes.py

   One obstacle 1 m ahead, one 2 m ahead. Then the same with a board held over the lidar so that its head is in the shade.
4. **CH6 out of AUTO**, then `sudo systemctl start zane-run`.
5. **Processor check** (still motors off, after the first run with the camera): `vcgencmd get_throttled` must say `0x0`. With fusion the Pi has one more busy program, and its load has not been measured yet.
6. **First drive: 4 m straight on open sand**, nobody near, one person at the transmitter. Measure the way with a tape, once with each:

       bash ~/zane-v2/bench/arena_test.sh 1 '4,0'
       bash ~/zane-v2/bench/arena_test.sh 4 '4,0'

   Good: 3.6 to 4.4 m by tape. If only the second one is wrong, the height of the camera lens is set wrong: 1 cm too much or too little makes about 4 %. It goes into `~/.zane/cam_tune.json` as `h`.

## The lidar in the sun

This is the weak point of the whole plan. On 17 December the same lidar got 64 % of its beams back in the room and 4 to 15 % outside, minutes later.

- Sunlit obstacles may only show up when they are about a metre away or nearer.
- With no echo at all, test 1 stands still and stays there. The log says `the lidar sees nothing at all: standing still`.
- Tests 2 to 4 then go on slowly with the camera alone: `the lidar sees nothing at all: slowly on with the camera alone`. The camera only sees ahead, about 1.5 m far. To the side and behind, the rover then only knows what it saw earlier. If the camera fails too, it stops.
- Because of that, tests 2 to 4 also go on driving when the lidar is covered or broken. Keep a hand on the transmitter.
- So run test 1 first in the shade, under cloud or late in the day. In open sun keep a hand on the transmitter.

If another mode sees more in step 3, use it like this:

    bash ~/zane-v2/bench/arena_test.sh 1 '' lidar_mode:=Stability

## Room it needs

- 11 m free ahead of the start and 6 m to the side for the long way. About 9 m by 5 m for the short one.
- About 1 m free around the points where it digs and dumps: the turn before the bucket does not look at obstacles.
- Nobody inside while it drives by itself.

## Was the fusion really on in test 4?

The log has to show `camera way: 11 of 12 pictures measured, ... ms each` every 5 s, and more than half of the pictures must be measured while it drives. If the line is missing or says 0, test 4 was only test 3.

## After each run, write down

- test number, sun or shade, time
- arrived or not, what it touched, which crater it drove into
- tape: how far from the planned point it dug and dumped

Then copy the recordings before the battery goes. Every run is in `~/bags/run_<date>_<time>`.

## If it stands still

| Log line | What it means | What to do |
|---|---|---|
| `the lidar sees nothing at all: standing still` | no echo (and in tests 2 to 4 no working camera), too much sun or nothing near | shade the lidar, or place obstacles closer together |
| `route: no position for ...` | the position is not known for the moment | wait 3 s; if it stays, CH6 out of AUTO |
| `camera` ... not ok | the camera program has no picture | CH6 out of AUTO and back starts everything again |

## What the simulator says

20 to 40 drives of the whole sequence for each figure, boulders 15 to 20 cm in radius, arena 13 m by 10 m. "Clean" means nothing touched and no crater crossed. The camera is an assumed one with measured error rates, and the sun is modelled after the yard recordings of 17 December. At this number of drives the clean share moves by about 10 % by chance.

| Test | Good light: clean / arrived | Sun: clean / arrived | Sun: dig spot off, typical / worst |
|---|---|---|---|
| 1 | 90 % / 100 % | 88 % / 80 % | 54 cm / 4.5 m |
| 2 | 90 % / 100 % | 85 % / 95 % | 50 cm / 8.3 m |
| 3 | 75 % / 95 % | 85 % / 100 % | 56 cm / 8.3 m |
| 4 | 90 % / 100 % (10 drives) | 70 % / 100 % | 42 cm / 0.9 m |

Harsher sun (a sunlit boulder only shows up below 0.7 m), smaller arena (10 m by 8 m, way 6 m and 3 m), 20 drives each:

| Test | Clean / arrived | Dig spot off, typical / worst |
|---|---|---|
| 1 | 95 % / 25 % (the others stand still) | 1.3 m / 3.7 m |
| 2 | 65 % / 100 % | 65 cm / 1.4 m |
| 3 | 55 % / 100 % | 58 cm / 3.3 m |
| 4 | 60 % / 100 % | 35 cm / 0.8 m |

- In good light the fusion makes no difference. In the sun it stops the large misses. It does not make the rover touch less, and it does not help it to arrive more often.
- Before tests 2 to 4 were allowed to go on with the camera alone, only 15 to 25 % of tests 3 and 4 arrived in the harsher sun. Now all do, but about 4 in 10 touch something or cross a crater on the way.
- Real sand, real craters and the time the Pi needs for the fusion are still open. The log line `camera way: ... ms each` shows that time.
