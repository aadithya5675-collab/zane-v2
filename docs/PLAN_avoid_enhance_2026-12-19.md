# Plan: enhance the lidar avoidance (keep the current planner), 2026-12-19

The simple run (`avoid.decide` via `forward_avoid`, commands through the STM32) works well; the problem is occasional
side / rear-corner contacts. Nothing here replaces `decide()`; each item is a separate, switchable change for the
operator's approval. Research: `docs/research/agy_tf_side_collisions_2026-12-19.md` (agy, prompted by the operator's
"your robot isn't broken, your TF tree is" post). Evidence from bags `data/bags/run_20261217_22*/23*` (Pi clock
one day behind).

## What the bags show
1. **TF was wrong in the two runs before today's calibration (22:53, 22:57).** They used lidar yaw +66.2° (the
   12-18 value) after the lidar was remounted (−117.3° now). Driving forward, ranges "ahead" grew by +0.21 m per 0.6 s:
   the planner was looking backwards. After calibration (23:04, 23:05) ranges ahead shrink by 0.21 m per 0.6 s:
   correct. Any contact in those two runs is explained by this alone.
2. **Real speed at 178 µs ≈ 0.35 m/s** (from that range shrink), not the nominal 0.15 m/s.
3. **The self box filter hides a 6 cm band beside the body** (all points with |y| < 0.29 m from x −0.57 to 0.36).
   It was added on 12-15 because tyres/wires returned up to 6 cm outside the outline. With the current mount, raw scans
   had something in that band in only 1–2 of ~230 scans per run, so self-returns there are now rare, but a real
   obstacle 3–6 cm from the side is invisible exactly when a pivot or curve swings the body into it.
4. **Pivots reach 76–93 °/s** (STM32 yaw, p95). The 3-scan per-beam median then spans ~10° of rotation: thin
   obstacles beside the rover can be erased and edges lag ~5 cm at the rear corner.
5. Scan stamps are fine: stamp → arrival ≈ one scan period (74–86 ms), i.e. stamped at the scan start, as ROS expects.

## Proposed changes, smallest first (each off/unchanged until approved)
| # | Change | Where | Fixes | Size |
|---|---|---|---|---|
| A | **TF sanity check at run start**: in the first straight seconds, ranges ahead must shrink; if they grow, log an error and stop (wrong lidar yaw after a remount) | `forward_avoid.py` | finding 1 | ~25 lines |
| B | **Shrink the self box** to the outline + 1.5 cm (x −0.535 … 0.325, \|y\| < 0.245) | `laser_filter.yaml` | finding 3 | config |
| C | **Remove the 3-scan temporal median** (keep shadows + speckle) | `laser_filter.yaml` | finding 4; also −75 ms latency | config |
| D | **Body margin 0.03 → 0.05 m** in the pivot sweep (`find_gap` already rotates the real outline incl. the rear corners, so with B+C it sees close side obstacles) | `forward_avoid.yaml` | rear-corner pivot hits | config |
| E | **Arc check before curving** in the steer zone: simulate the commanded curve for 1 s with the outline (+ margin); if the body would touch something, curve less, else go to the stop-zone behaviour (pivot to the nearest gap). The outer rear corner swings ~9 cm wider than the side on a 1.2 m-radius curve. | `avoid.py` (new function, called from `decide`) + tests | side hits while curving | ~40 lines + tests |
| F | **Short obstacle memory** (1.5 s): keep close points (< 1.2 m) from recent scans, moved with the STM32 yaw and the commanded speed, so obstacles that drop out (sun) or fall behind the lidar's view stay known for the pivot check | `forward_avoid.py` | sun dropouts, rear quarter | ~50 lines |
| G | `nav2_collision_monitor` as an independent last-resort brake (stop polygon = padded footprint) | launch + config | defence in depth | config, extra node |

Recommended now: **A, B, C, D** (config + one small check), then **E**. F and G later if contacts remain.

## Tests (motors steps need the operator's explicit "run motors")
- Replay today's bags through the changed filter/planner on the laptop: count scans where a side obstacle is visible,
  and check `decide` never picks a pivot that sweeps into a point.
- Rover still, motors off: a box 4–5 cm from the left side, then the rear-right corner → `/scan` shows it; the planner
  refuses the pivot direction that would swing into it.
- Box placed on the outer swing path of a steer-zone curve → E straightens or pivots instead of curving into it.
- [motors] the usual run in the course; compare side clearances in the bag with today's runs.
