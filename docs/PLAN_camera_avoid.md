# Plan: camera depth in obstacle avoidance (for the operator's OK, 2026-12-17 evening)

Nothing here is built yet. Each numbered change needs the operator's approval; with the camera off, behaviour is exactly
today's lidar-only simple run.

## Idea
The camera becomes a second "lidar": a node turns each depth frame into a `LaserScan` on `/scan_camera` (one beam per
image column, range = nearest obstacle in that column). `forward_avoid` adds those points to the lidar points before
calling the unchanged `avoid.decide()`. Why this shape:
- `decide()` already works on rover-frame points, so no avoidance logic changes, and its tests stay valid.
- A `LaserScan` is easy to see in the bag and to switch off (`camera:=false`).
- In sun, where the lidar is half blind, the camera fills in; where both see something, the nearer one wins.

## Changes (smallest first)
1. **URDF: `camera_link`** at x +0.23, y 0, z 0.24, level (HARDWARE.md). Static TF only.
2. **New node `zane_drive/depth_scan.py`** (or `bench` script first):
   - `rpicam-vid` 640x360 MJPEG pipe (same reader as `bench/live_depth.py`), model and preprocessing from
     `train/out/ft4/DEPLOY.md` (today: DAv2 Metric-Outdoor-Small int8, 252x448, + `bench/ground_align.py`).
   - Per frame: aligned depth → back-project each pixel → height above the fitted ground plane. Obstacle pixel =
     height 0.08–0.60 m and depth ≤ trust range (from DEPLOY.md; ≈2 m today). Per column: nearest obstacle depth,
     only if ≥ N pixels agree (noise). Publish `LaserScan` in `camera_link`, angle = atan((cx − u)/fx), stamped with the
     frame's capture time.
   - Frames the aligner rejects: publish nothing (stale → ignored below), never "all clear".
   - CPU: ONNX 2 threads, pinned to cores 2–3 (lidar chain stays on 0–1; Pi brown-out history with 4 threads).
     Expect ~1.5–2.5 Hz.
3. **`forward_avoid.py`: merge.** Subscribe `/scan_camera`, convert to base_link points with the same TF code as the
   lidar, keep the latest set with its stamp. In `_scan`, append camera points if they are younger than
   `camera_max_age` (default 0.8 s). New params: `use_camera` (default false), `camera_max_age`.
   `decide()` is untouched.
4. **Launch/dashboard:** `camera:=true|false` in `run.launch.py` (default false); the dashboard Start run gets it only
   after the tests below. Add `/scan_camera` to the bag.

## Tests, in order (each motors gate = operator says "run motors")
1. Motors off, rover still: boxes at 0.5 / 1 / 1.5 / 2 m (tape). `/scan_camera` range on the box within the
   DEPLOY.md accuracy; open sand gives no points (no false obstacles from the ground, shadows, leaves).
2. Motors off: hand-carry the rover toward a box; the log shows `blocked` from the camera alone with the lidar
   covered (tape over the lidar window, or `use_lidar` ignored for the test).
3. [motors] Shade, slow: one box ahead, lidar covered → stops/turns from camera alone.
4. [motors] Sun, normal run: compare against lidar-only on the same course.

## Risks
- Latency: a 2 Hz camera frame is up to ~0.5 s old; at cruise that is tens of cm. Mitigation: `camera_max_age`,
  and the variable-speed proposal (slow down when only the camera sees ahead) — separate approval.
- False obstacles from mounds, leaves, the rover's own shadow → height filter + N-pixel rule; tune on test 1.
- Uneven sand / pitch biases the ground fit (aligner can take IMU pitch; untested on real frames).
- CPU/power: depth + lidar + slam on a Pi 5 on battery; watch `vcgencmd get_throttled` in the first run.
