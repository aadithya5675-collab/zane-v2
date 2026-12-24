# Arena, second round (2026-12-23, evening): lidar at its fixed mount, more out of the camera

Mount fixed by the operator: lidar 27 cm high and level. Asked: GPT-6.3 and agy (planner, hits of low things, sand lines, second picture), Fable 5.2 (review of the
plan). Measured with `bench/arena_sim.py` (real driver code, six low rocks and craters more than the rules have, camera as good as the real network) and on the 15
arena recordings. The results are in `docs/ANALYSIS_arena_2026-12-22.md`; this is what was asked, tried, and why it is or is not in the code.

## Why about one route in ten never arrived
1. **Locked in beside a boulder.** The cells of the grid are rounded outwards, so right beside a rock the body "touches" and no turn is allowed; it asked for a 60 deg
   turn that was refused, again and again. Now it backs out straight first (`escape.py`).
2. **A waypoint inside a heap of stones.** It circled the heap; "no nearer" came out, a moment later there was a way again, and so on. Now, when that comes out a second
   time 8 s or more after the first, the waypoint is given up from up to 1.5 m off. Never at a digging or dumping waypoint.
3. **Lines of sand that look like walls.** When the rover stands inclined, the level scan plane meets the sand 1.5-5 m off. That arc stands as still as a wall, was kept for
   60 s, and the planner went round it. On the 15 real recordings 15 of the 72 remembered points a plan uses were not there (the scan is cut at 3 m). See below.
4. **Turns of 0 degrees.** The plan is kept for 0.25 s; in a narrow gap that ended meanwhile it asked for turns of 0 deg, 3-4 on every route. It is planned anew then.

## Sand lines: which memory rule
Points per plan on the 15 arena recordings (real / not there; "not there" = a later scan from nearer by looks through it):

| Rule | 4 m (never in effect) | 3 m | 2.5 m |
|---|---|---|---|
| seen for 1 s (as before) | 98 / 39 | 57 / 15 | 36 / 5 |
| and from two places 25 cm apart | 67 / 16 | **40 / 5** | 27 / 3 |
| and its distance has changed by 15-20 cm | 63 / 16 (20 cm) | 40 / 6 (15 cm) | - |

- GPT and agy: the two-places rule is sound as a first step. It keeps sand when the rover drives along the line, and drops a rock that was seen from one place only and is
  further than 1 m off; what is in view counts in any case, and what is nearer than 1 m is always kept.
- Both: a beam that brings nothing back must never delete anything (half of them do in the open; sunlight and dark rocks do the same).
- Shorter memories tried on 36 + 36 routes (normal sand) and 36 on rough sand: everything only 10 s, or 3 s for what was never seen from nearer than 1.5 m. Same share of clean
  routes (67-78 %), 4 s of 99 saved: the 60 s stay, so that it still knows on the way back what it passed.
- Not built, in the order they proposed: for long lines count only the movement across the line; in the last 1-2 s before a stop look whether the line rocks with the rover
  (agy: > 8 cm in and out in one direction = sand); far lines nobody has classified cost the planner a lot instead of blocking it.

## Asked, tried and left out
| Idea | From | Result in simulation |
|---|---|---|
| position corrected by the big rocks (landmarks) | GPT, agy | left out at first, taken up again on 24 December: see "Position" |
| each turn costs the planner extra | GPT | no gain |
| slower beside things, 14 / 15 / 20 cm ring instead of 8 | agy, own | fewer touches, but more routes run out of time; not better together |
| a ring that gets dearer towards the thing | GPT | no gain |
| turning through the ring costs 1 or 3 m of driving | own | nothing that was on the map was touched any more, but other things were on the longer way: 81 and 83 against 89 % clean (36 routes each), 4-6 s longer |
| camera looks round before each turn | own | the picture shows +-38 deg, the corners swing 49 cm: most of what it touches was in view before |

What still touches: of 37 low things, 31 had been in view in three pictures or more, and 60 % were not on the camera's map. So the depth network that misses hard
craters is what counts, not the driving.

## Second picture as a hint for the depth network
One picture shows a hollow only by its shading. Between two pictures taken 8-45 cm apart the ground shifts by an amount that depends on its height, so a hollow can be
measured. This is **not** a second detector: the shift is given to the depth network as extra input, and craters and rocks are still read off its depth picture alone
(operator 2026-12-23: strictly from the depth model).

- `parallax.py`: lay the earlier picture on this one as if all ground were flat (position and tilt give the start, the pictures the rest), then measure what still shifts, in a
  small and a large window. 7 channels: height, how well both agree and how sure it is, twice, and how far 1 cm of height moves a point there.
- With it the picture is 504x280 instead of 336x182, but only its rows from 168 on: 288 instead of 312 patches, so the same computing time and 1.5 times as fine.
- Measured: rendered pairs, open ground +-1.6-2.3 cm; own yard photos +-0.5-1.4 cm. Craters cut into real photos (true 3-4.5 cm deep) read 0.5-0.7 of their depth up to
  0.9 m, 0.4-0.5 at 1.2 m, 0.2 at 1.5 m; no worse for wide ones (50-80 cm) than for narrow ones. In shade or dusk less. Pictures nearer than 3 cm to each other are useless.
- In the dusk of the arena pictures the two agree badly (0.55 instead of 0.9), so there the hint is often missing. The network has to do without: 30 % and more of its training
  pictures have none.
- Two photos of a real hole taken from two places do not exist yet. Until they do, the hint is proven on rendered and cut-in craters only.

Inside the craters of the training pairs (their true depth is known) the hint says, 0.5-0.8 m ahead: 2 cm where it is 4 cm deep, 3 where it is 6-8, and nothing useful below 9 cm, where only
the steep far wall is in view; four of five pixels within -8 to +7 cm. So it can help with the shallow craters, which are the ones the camera misses, and does little for the deep ones,
which it sees by their looks.

## A loss that forgives small errors less (tried, not taken)
The present network answers the median, so a crater that is only 30 % likely comes out flat. `ft_craters.py --soft 0.15` counts small errors by their square, which should give a shallow
hollow instead. 3500 more steps from the present network, same test drives, same thresholds, craters on the map 60/40/20/0 cm before the bumper:

| | present network | with `--soft 0.15` |
|---|---|---|
| craters, set 4 (40 drives) | 50/72/88/92 %, 18 stops for nothing in 95 m | 42/68/85/92 %, 17 |
| craters, set 2 (40 drives) | 52/65/88/92 %, 14 in 93 m | 45/60/82/88 %, 19 |
| empty sand (40 drives) | 15 in 93 m | 10 |

Not better, so the present loss stays.

## A finer picture and a second view for the network (tried, not taken yet)
The near ground alone at 504x280 (288 patches instead of 312, each covering 1.5 times less ground), plus the height as it follows from an earlier picture (`parallax.py`) as a
hint. Trained 6000 steps from the present network on 3860 drawn scenes, 940 real sand photos with a drawn crater, 560 look-alikes and 910 real photos. The hazards are still
read from its depth picture alone. Judged as the file for the Pi, 40 drives at craters and 40 on empty sand:

| | craters on the map 60/40/20/0 cm before the bumper | stops for nothing beside craters | on empty sand |
|---|---|---|---|
| present network, 2.4 pictures/s | 52/65/88/92 % | 14 in 93 m | 15 in 93 m |
| fine with hint, 1.9 pictures/s | 42/70/82/88 % | 26 | 25 |
| the same, hollows from 3 cm on | 42/70/80/85 % | 25 | 15 |
| fine, hint left out, 1.9 pictures/s | 50/65/85/90 % | 17 | 14 |

The hint makes the depth in craters 10 % better on the test pictures (1.41 against 1.55 cm off), but it is too noisy while driving (tilt known to about 1 deg only: 80 % of it
within -8...+7 cm) and brings stops for nothing. Without it the fine network equals the present one, on 6,300 pictures (the present one has seen 22,000). So the present
network stays. Worth another try only with some hours of the graphics card: 16,000 fine pictures (about 3 h to draw), no hint.

## Caught between the planner and the driver (known, left as it is)
In 5 of 360 routes the planner kept choosing a gap that the driver then refused as too tight ('wedged' three times or more; one route did not arrive in 240 s). There a false
crater stood between a stone and a heap. Remembering the place as blocked for a minute (`wedge_keep`, tried on all 44 routes that had been wedged at least once): 118 s
instead of 110 (+-5), wedged as often (67 against 66), as many clean. Not taken.

## Bumps that are none: pushing in soft sand
With the camera on, the one stronger push was only 240 us. 21 of 27 "blocked, taken for a wall" in 36 routes were open sand, and each cost a detour of 20-30 s for a wall that was
not there. GPT and agy: two steps, not the full power at once, no run-up, less power as soon as it moves. Now 240, then 290 us (`stuck_steps: 2`): 10 instead of 27, every route
arrives. The Mars rovers stop on the same sign, commanded against measured way (Biesiadecki and Maimone, after the Purgatory dune). Real recordings, 26 starts from standing at
about 230 us: 3 cm are gone after 0.15-0.32 s, so 0.3 s per step is long enough. The simulator knows no sinking in: the stronger push may look better there than it is.

## The simulator treated craters as walls (corrected 24 December)
Until 24 December 01:00 the simulated rover stopped at a crater's rim as at a rock. A real one drives in. Now a crater counts when a wheel is more than 3 cm past its rim, and it
does not stop the rover. Numbers from before and after cannot be compared. Assumed, not measured: those 3 cm, the rear tyres ending 32 cm behind the lidar (from before the
rebuild; the bucket behind them may hang over a crater), and that a wheel in a crater costs nothing afterwards. "Low" now means lower than the lidar's plane (27 cm), not 20 cm.

## How good can it get?
72 routes each (seeds 33 and 34), same courses, fixed mount, six low things more than the rules have. Clean = no rock touched and no wheel in a crater. Chance alone moves these
numbers by 5 %.

| In the simulator | clean | time |
|---|---|---|
| camera as good as today's network | 79 % | 93 s |
| the same without its false marks | 83 % | 90 s |
| exact position | 86 % | 88 s |
| camera that sees everything in its view | 88 % | 96 s |

So the driving is close to what these sensors allow. A third of what it still touches was never in the camera's view (it shows +-38 deg from half a metre before the lens on). The
rover sweeps only 0.28 m2 of unseen ground per route while turning, a third of that in the very first turn: too little for a rule of its own.

## Position: rocks and heaps as landmarks
Measured on 13 arena recordings. The arena walls served as a yardstick for the check only, never for driving: how much nearer a wall came, against how far the tracker says it drove.
The yardstick itself is good to about 1 cm standing and 3 cm (90 %: 9 cm) driving, because the walls move in the scan too when the rover rocks.

| error of the distance, median / 90 % | after 1 s | 3 s | 5 s | 10 s |
|---|---|---|---|---|
| before | 4.0 / 13 | 5.1 / 18 | 6.2 / 25 | 8.8 / 52 cm |
| with landmarks | 3.6 / 12 | 4.0 / 13 | 4.6 / 14 | 5.4 / 16 cm |

- Why: driving, the rover rocks by about +-2 deg, and the level scan cuts domes and heaps higher or lower. Their rims move by 5-10 cm, their middles hardly.
- So each compact thing (up to 35 cm radius) is a landmark by its middle, kept for the whole run. It is trusted once it was seen 4 times, from places 30 cm apart, at the same
  spot (15 cm). It then corrects the scan matching, near things more than far ones, and one that disagrees with the others hardly counts. GPT-6.3 and agy proposed the same.
- In the simulator, inside whole routes: more than 10 cm off after 5 s in 6-7 % instead of 23-25 % of the cases. Clean routes: 81 % against 79 % of 108 (three sets of arenas), which may be
  chance; touches of rocks the lidar sees: 1 against 6.
- About 30 settings tried (gate, weights, averaging, a limit per scan): all the same within chance, so the plain ones stayed. +1.7 ms per scan on the laptop.
- Weak point, with and without landmarks: a person walking past with two rocks or fewer in view takes the position along. Nobody in the arena while it drives by itself.

## What the real rover may do to it
Asked GPT-6.3 and agy what the simulator leaves out, then switched it on (24 routes each; `FAULT=` in `bench/arena_sim.py`):

| Fault | arrived | time | clean |
|---|---|---|---|
| none | 100 % | 92 s | 71 % (two nearly equal versions: 67 and 88 %) |
| the Pi stands still for 0.4 s every 8 s | 100 % | 88 s | 83 % |
| the Pi stands still for 1.5 s every 40 s | 100 % | 96 s | 88 % |
| the driver gets every third scan only | 100 % | 90 s | 88 % |
| 70 deg of the lidar's view gone for 6 s every 20 s | 100 % | 93 s | 88 % |
| one in 20 turn commands and one in 20 reports lost | 100 % | 116 s | 79 % |
| the position jumps by 20 cm every 40 s | 96 % | 109 s | 67 % |

At 24 routes the last column moves by 10 % by chance. So the driver copes with all of them; only a position that jumps costs detours and touches, which is what the landmarks are for.

What a scan costs (laptop, busy): tracker 6.5 ms (99 %: 17), driver 4 ms (90 %: 13, 99 %: 26, when it plans, at most four times a second). A Pi about four times slower keeps up with
13 scans a second, but a plan can take longer than one scan. So in the arena both programs take the newest scan only and drop those that waited (before: up to five in a row).

## Combining pictures (tried on the recorded heights of 200 rendered drives)
| Way | craters on the map 60/40/20/0 cm before the bumper | false stops per 100 m |
|---|---|---|
| every picture votes (as built) | 45/60/82/88 % | 15 |
| mean of the heights | 40/55/75/82 % | 15 |
| likelihood of each reading, added up | 50/70/82/88 % | 15 |
| bowl of 10-25 cm with the slope around it taken out (first choice of GPT and agy) | 34/52/76/89 % | 25: a hollow beside every rock |

Votes stay. The craters that come late or never are missing in the depth itself: at their place it reads flat until half a metre before the lens, although a person sees half of
them. One cause is in the training: with |error| as loss the best answer is the median, so a crater that is 20 % likely is answered with flat ground, not with a shallow hollow
that the next pictures could add to.

## The ground in front of a heap
Nearer than about 0.4 m the slope of a heap fills the picture and was taken for the ground (94 % of such pictures, 33 deg off), with craters metres deep behind it. Now it remembers
the tilt and the scale of the ground of the last 40 good pictures. The network's scale is steady on sand (0.9-1.13 of the usual one within a real run) and jumps on a slope (1.35-1.56).
A plane more than 6 deg off the usual one is looked for again near the usual tilt, and one whose scale is over 1.2 times the usual one is not learned. A mount knocked by 12 or 20 deg is
right again after 20 pictures (the first version of this rule: 42 pictures, or never). Left: a heap that starts right under the bumper and fills the view is taken for ground after about
20 pictures; the lidar sees that one. On the 352 real arena pictures 350 planes are the same as before and the other two are better.
In 45 of those 352 pictures the plane has more than 1.2 times the usual scale, all of them in front of stones and banks. Refusing such planes altogether (three versions of the rule)
changed nothing that counts: 91-94 crater claims instead of 92, 69-79 pictures with a crater in the stop zone instead of 72. Not built in.

## The sand beside a heap
Each row of the picture is compared with its "usual ground", until now the middle of nine sectors across. A heap over half the view shifted that middle to halfway between heap
and sand: the heap came out half as high (in the test not reported at all) and the flat sand beside it 6 cm too low, a crater. Now only the sectors count that agree with the one
nearest to the ground plane (`prof_same`). Drives at a boulder: 24 -> 18 stops for nothing in 70 m; on the 352 real arena pictures 97 -> 92 crater claims (with the ground rule above); bare sand and craters as before.
Most claims in the real pictures are at the foot of banks, walls and stones, which the lidar sees anyway, or footprints and hollows of 3-4 cm.

## What still touches
85 touches of low things over many simulated routes: 23 while turning, by something that was never in the camera's view; 19 while turning, although it was on the map; 14 driving, never
found; 9 turning, never found; 9 driving, on the map; 9 driving, never in view; 2 wiped off the map. In 64 of them a front corner touches, mostly by about 1 cm. So there is no
single cause left to remove. Tried without gain: more room for turns, slower driving, dearer turns, unseen ground as a cost, planning in curves.

## Last review (GPT-6.3 and agy, the whole change)
- Fixed: while it curved round a bend in the route it drove on although the camera had stopped answering, and went on with an old curve after the operator had taken over.
- Fixed: the position carried the time of the scan's start but is that of its middle, 37 ms later. While turning that laid the camera's finds 1.3 deg beside their place.
- Added: when the camera's stream ends it is started again after 2 s. Before, the rover stood still to the end of the run.
- Checked, left as it is: a waypoint is given up when twice, 8 s apart, no nearer place can be found. In 72 routes that happened 50 times, and every time something real stood within 50 cm
  of the waypoint (on it 15 times). The heading by the arrival of the scan instead of its own time stamp: 1.4 % of the recorded scans came more than 30 ms late, the heading was never more
  than 1.1 deg off. Motor feedback that stops while the gyro goes on: both come in the same message. The smaller outline in the last resort of the escape is wanted (cells of 5 cm).
- Curving round a bend or stopping to turn there: 92 against 97 % clean, 68 against 67 s (36 routes, 7 curves). No difference, not changed.

## Checks on the simulator itself
- **The arena of the rulebook** (9x5 m, three boulders, the column, three craters, three low stones): 24 routes had come out at 71 % clean with landmarks and 92 % without. On 72 new
  routes each it is 83 and 81 %, 86 s both, all arrive. The first result was chance: 24 routes say nothing about 10 %. The position is better with landmarks there too (more than
  10 cm off after 10 s: 11 instead of 17 %), so they stay.
- **Does the simulated camera put things where the real network puts them?** Drawn drives straight at a thing, exact position; how much further away than it is the map has its rim:

| median / worst 10 % | in front | 45-60 deg beside | 90 deg beside |
|---|---|---|---|
| network, low stones (37) | -3 / +4 cm | -4 / +2 | -1 / +2 |
| simulator, low stones | -2 / +2 | -2 / +3 | 0 / +4 |
| network, craters (73) | 0 / +12 | 0 / +9 | 0 / +8 |
| simulator, craters | -3 / +5 | -3 / +4 | 0 / +6 |

  Stones agree. Of craters the network sometimes finds a part only, so there is a row "only part of a crater on the map" in the final table (`CAM_PART=.4,1`).
- **The turning centre** (12 cm behind base_link) was measured before the rebuild. `bench/turn_centre.py` measures it again from any recordings with turns.

## False craters (24 December)
- With drawn pictures and the real network in the loop 0 of 4 routes arrived. The position was right (1-8 cm); false craters on broad dips and falling ground joined to walls 2-6 m long.
  With the true shape of the sand instead of the network's answer the old rule claimed a crater in 82 % of the pictures, so the rule was wrong, not the network.
- Rules compared on 80 craters, 93 m of empty sand and the 352 arena pictures (`hazard_map.craters`):

| rule | on the map 60/40/20/0 cm before | stops for nothing | arena ground blocked for nothing |
|---|---|---|---|
| below the ground plane, 0.025 (old) | 51/69/88/92 | 15 | 4.7 % |
| only deeper, 0.045 | 31/52/78/84 | 5 | 3.8 % |
| not wider than 0.8 m and closed at the far end | 50/69/88/92 | 14 | 2.1 % |
| closed all round, 0.025 | 42/64/76/79 | 3 | 1.0 % |
| **closed all round, 0.018 (chosen)** | 49/69/84/86 | 8 | 1.1 % |
| the same, level ground assumed outside the view | 49/68/86/94 | 18 | 1.7 % |
| closed all round, 0.015 | 55/71/86/89 | 17 | 1.2 %, and a false crater beside a heap |

- The drawn arenas used before were 2-4 times rougher than the real one. Measured the same way (ground ahead: pitch / roll, relief left): real 0.9-1.25 / 1.8-2.6 deg, 0.2-0.3 cm;
  waves 0.045,1.0,0.010 with 1 deg rocking 2.3 / 2.2 deg, 0.25 cm; waves 0.08,1.0 3.4 / 4.7 deg, 0.7 cm.
- The price: low rocks 82/90/92/92 instead of 88/95/98/98 %; the old rule caught some under 12 cm as craters.
- Whole drives with both rules: second table of `docs/ANALYSIS_arena_2026-12-22.md`.

## Sources
- Slip checks on Mars after the Purgatory dune: Biesiadecki and Maimone, 2006, https://robotics.jpl.nasa.gov/media/documents/biesiadecki_maimone06.pdf
- Grid planner of the Mars rovers (GESTALT): https://www-robotics.jpl.nasa.gov/media/documents/MER_ISER2004.pdf
- Holes seen from a vehicle: Rankin et al., 2005, https://robotics.jpl.nasa.gov/media/documents/rankin-auvsi05-final.pdf
