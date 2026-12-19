# Plan: confined-space planning for sharp turns (for the operator's OK), 2026-12-19

Research: `docs/research/agy_confined_planner_2026-12-19.md` (agy). Evidence: bags `run_20261217_235010` …
`run_20261218_002835`, PI_SETUP_LOG 37–41. The open-space behaviour stays as it is (operator: everything else is
perfect); this only changes what happens once the rover is in a tight spot.

## Why the current planner fails in tight spots
- It plans **one move from one scan**. In a pocket where **no single pivot** opens the path (obstacles at the corners
  and beside the body), it turns to the end of its sweep, then to the end on the other side, and repeats with growing
  angles (run 00:28: −31 +46 −47 +52 −57 +63 −61 +62) or small steps (run 00:16: ±12 × 25).
- The rear bucket makes it worse: pivot sweep radius 0.57 m at the rear vs 0.39 m at the front, so obstacles beside the
  rear half block big turns even when the front is free.
- What escapes such a pocket is a **sequence**, e.g. back 0.3 m → pivot 60° → forward. A one-step planner cannot find it.
- agy's comparison: ND, VFH+, Follow-the-Gap and DWA are one-step (same failure); MPPI and TEB need a goal and
  reliable odometry (we have neither outdoors). The established answer for this case is a **small multi-step search**
  (state lattice / A* over the robot's own moves) on a **local map** of the last few seconds, used only when trapped.

## Proposed design (two parts, each needs the operator's OK)

### Part 1 — no ping-pong, guaranteed (small)
1. **Committed sweep:** once it starts turning in a tight spot it never flips direction just because it reached the end
   of its sweep; if the sweep is blocked before a way out is found, it switches to Part 2 instead.
2. **Visited-heading memory (gyro):** headings (world yaw from the STM32, 15° bins) where it was blocked are remembered
   for 15 s (or until it has moved 0.8 m), so it cannot bounce back to them.
3. **Trigger for Part 2:** stop zone hit and no single pivot opens the path; or ≥ 2 direction flips within 8 s; or more
   than 150° of turning with almost no progress; or the turn window < 70° (was 50°: the rear bucket needs more room).

### Part 2 — escape planner (the real fix, ~400 lines Python/NumPy, runs only when trapped)
1. **Local map:** a 4 × 4 m grid (5 cm cells) around the rover, built continuously from the scans, rotated with the
   STM32's gyro yaw and moved with the speed from the STM32's actual pulses (0.35 m/s at 178 µs). Missing returns
   (sun) count as unknown, never as free; old cells fade after a few seconds. So obstacles beside and behind the body
   (out of the current scan) are known when it plans.
2. **Search over the rover's own moves** (exactly what the STM32 does well): pivot ±15/30/60/90° (turn-by-angle),
   forward 0.25 / 0.5 m, reverse 0.25 / 0.4 m straight or curving ±20°. Every pose and every swept turn is checked
   against the real outline (x −0.52…+0.31, y ±0.23, + 3 cm) with precomputed masks. A* with at most 5 moves and 1500
   expansions; costs penalise turning, reversing and especially changing direction.
3. **Goal of the search:** any pose with a clear 0.9 m path ahead of the bumper, at least 35° or 0.25 m from where it
   got stuck, and not a remembered blocked heading.
4. **Execution:** do the first move (turn-by-angle, or a timed drive/reverse), update the map from the new scans,
   re-plan; back to the normal planner as soon as the path ahead is clear.
5. **Never stuck forever:** after 2 failed searches, margin 3 → 1.5 cm and longer reverses allowed; after 3, the largest
   safe back-off and a committed 135° turn.
- CPU: map update ~1 ms per scan; a search ~15–40 ms in Python, only every 1–3 s while stopped.
- Kept as is: open-space driving, steer zone, turn-by-angle, collision monitor, STM32 firmware (no firmware change).

## How it is tested before the rover
1. **Bag replay:** feed the seconds before each recorded failure (00:01, 00:16, 00:28) into the map + search and check
   it finds a clean sequence (e.g. back → pivot → forward) with no contact under the real outline.
2. **Simulation, closed loop:** a small simulated rover in v2 (scan from a 2-D map, turn-by-angle with ±2.5° error,
   ±15 % distance slip, 20–40 % of lidar rays dropped like in sun) through 20+ random boulder pockets; pass = no
   contact, never more than 3 direction flips in 10 s, out of each pocket within 15 s. (Built in zane-v2; zane_v1's
   Gazebo setup is not touched.)
3. Then the rover, in AUTO, with the bag recorded.

## Order
Part 1 first (small; stops the ping-pong even before Part 2), then Part 2 with the bag replay and the simulation, then
the rover.

## Built (operator: "Build both parts", 2026-12-19)
- `zane_drive/escape.py`: LocalGrid, footprint masks (72 headings x 4 sub-cell positions, exact outline), A* over
  pivots ±15/30/45/60/90, forward 0.1/0.25/0.5, reverse 0.1/0.25/0.4 (straight / ±20° arcs), HeadingTabu,
  margin escalation 3 → 1.5 → 0 cm, EscapeController (triggers + one move at a time).
- `forward_avoid.py` (angle mode, `escape: true`): grid updated every scan (STM32 yaw + real pulses); escape mode
  replaces the wedge reverse. Drives / reverses end by distance from the real pulses (the collision monitor slowing it
  near something only makes them take longer).
- Changes found necessary by the tests (beyond the plan):
  - 10 cm nudges + ±45° pivots: in a tight pocket the bucket cannot swing until it has moved a little.
  - Collision-monitor room (8 cm) at the end of every drive / reverse, so a move is never planned into the monitor.
  - Hand-back test = the normal planner's own strip (±0.23 m, 0.9 m > its 0.75 m stop zone); a stricter one made
    escape turn past the way out.
  - Stick to the planned sequence while its next move still fits (re-planning every move shuffled it 10 cm back
    and forth).
  - Two more triggers: the normal planner's "cannot turn either way: wait" (it waited forever), and "asked to drive
    but < 5 cm in 2 s" (collision monitor holding it on something just outside the ±0.23 m strip but inside its
    ±0.25 m outline: it sat there forever).
  - Fallback when no plan exists: the first single move that fits (short reverse, 10 cm nudge, 15/30° turn), one turn
    direction per escape, never undoing its last move, at most 360° of turning and 6 moves; then back to the normal
    planner for 10 s. No blind turns.

## Results
- Bag replay (`bench/escape_replay.py`): every stop-zone moment of runs 23:50, 00:01, 00:14, 00:16, 00:28 gets a
  plan (e.g. 00:28 t=41 s: back 0.4 → back 0.25 → turn −30, where it had ping-ponged −31 +46 −47 +52 …).
  The grid is sharp with the STM32 yaw sign as published (745 occupied cells vs 1325 with the sign flipped).
  Search 5–400 ms on the laptop, only while stopped.
- Simulation (`bench/escape_sim.py`, 140 random boulder pockets, 20–40 % rays dropped, ±2.5° turn error, ±15 % slip,
  collision-monitor approach-mode stand-in):

  | seeds | new | old planner |
  |---|---|---|
  | 1, 2, 3 (used while fixing) | 96 / 100 | 69 / 100 |
  | 4 (not looked at before) | 40 / 40 | 30 / 40 |

  Zero contacts in all; the old planner reached up to 42 direction flips in 10 s (the real-run behaviour), the new
  one ≤ 3 while in escape mode.
- Not tested yet: the rover. Pi search time is unmeasured (expect 2–3× the laptop; the scan callback is blocked
  while it plans, the collision monitor is separate).
