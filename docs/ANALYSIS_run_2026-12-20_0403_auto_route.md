# AUTO route run 2026-12-20 04:03 — analysis (fixes to sort out later)

Started by `zane-run` on CH6 → AUTO with `memory:=true route:=5.5,0;5.5,-4.5,5;back`, code `e9446c5` (+ launcher).
Bag `bags/run_20261220_040354`, log `bags/auto_run_20261220_040354.log.gz`.

**Result:** full route (5.5 m, 90° right, 4.5 m, hold 5 s, retrace via 7 corners) and **back 4 cm from the start
(−0.04, −0.01 m), heading +6°**, ~102 s. No contact. Three places where it hesitated:

## A. Leg 1, 12–16 s: stalled beside a box → escape

It drove past a box **4 cm off its left side** for ~5 s. The planner was already slow (0.07) and the collision monitor
scaled it down further (0.05 planner units), so the wheel pulses fell to +41/+79 µs — under the ~80 µs at which the
wheels still turn. The rover crept to a stop, "not moving while driving (pulses)" started escape (reverse, ±17°,
reverse), then it went on.

**Fix (later):** never command a forward speed whose pulses are below the movable minimum while driving: floor the
speed sent after the collision monitor at `min_us` (110 µs) unless the monitor is actually stopping (or: lower the
monitor's approach slow-down so it does not go below that). Touches the monitor / speed path — needs a decision.

## B. Waypoints 4–5 (56–60 s): a 0.3 m leg in the retrace path

The retrace path had a 0.3 m leg (5.55, −0.56) → (5.46, −0.27): the jog left by the turn at waypoint 1 on the way
out. The rover started the +24° curve round waypoint 4, reached waypoint 5 a few cm later, stopped and turned +114°;
the left-over curve then ended with "corner done (heading off −95°)".

**Fix (later):** when building the retrace path, merge corners closer than ~0.5 m to the previous one (keep the
later one), and cancel any running corner curve when a waypoint is reached.

## C. Return past the leg-1 obstacles (69–92 s): slow curving, a wrong "pass", two escapes

- The avoider curved right at its fixed 0.30 rad/s for ~5 s at low speed (inner wheel 27–60 µs, i.e. almost
  pivoting) with obstacles 30–45 cm on the right: slow, but no contact.
- Waypoint 7 was **passed without stopping** because the corner *between the legs* was small (≤ 20°), although the
  rover itself was **49° off** the next leg at that moment; a goal turn (+38°) was then needed straight away, it got
  boxed in (obstacles 7–13 cm on its right) → tight spot → escape (two reverses, +33°).

**Fix (later):** pass a waypoint only if the rover's *own* heading is within `corner_pass_deg` of the next leg; else
stop and turn there as for a sharp corner. (The retrace path runs close to obstacles the outbound path squeezed past;
expect tight spots there until the side margin or the memory margin is revisited.)

## Not an issue
- yalio and the gyro agreed within a few degrees; arrival latch, hold, retrace, final align all worked.
- The traceback at the end is the usual rclpy shutdown after CH6 left AUTO.
