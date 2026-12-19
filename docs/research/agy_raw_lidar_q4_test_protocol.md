<!-- agy (Gemini, web search) raw answer, 2026-12-19, question 4. Unverified where it says so; see agy_lidar_localization_2026-12-19.md for the checked summary. -->
> CONTEXT (our rover, facts are measured):
> - Skid-steer 4-wheel rover, 0.85 x 0.48 m, bucket at the back. Raspberry Pi 5 4 GB, Ubuntu 24.04, ROS 2 Jazzy.
> - 2D lidar: Slamtec RPLIDAR A2M8, Sensitivity scan mode, ~13 Hz, ~1080 bins/scan, ~65% valid returns indoors (fewer in sun), mounted 0.27 m above ground, calibrated pose (no TF problems).
> - Yaw: STM32 with a gyro, integrated yaw published at ~50 Hz, good (turns land within 0-3 deg of request). No compass.
> - NO wheel encoders. Only the ESC pulse widths the STM32 actually outputs (we convert pulse offset to speed: 0.00197 m/s per us, slip on sand varies +-15% or more; offsets below 80 us do not move the wheels).
> - Speeds: 0.1-0.35 m/s, pivots in place.
> - Currently running (but not trusted): rf2o laser odometry (it crept 0.45 m standing still in clutter/sun), robot_localization EKF, slam_toolbox async. Navigation itself is a reactive planner that does not need a map.
> - Target: Caterpillar Autonomy Challenge 2026 arena: ~9 x 5 m, tilled dry sand (~30 cm), rocks 30-40 cm high, craters up to 50 cm wide, a central support column, start zone 2x2 m in one corner with random start heading (we place the rover, so the start pose is known by placement). Robot must travel from the start zone to the excavation zone (x 5-9 m) and back to a construction zone (top-right 2.6 x 2 m) and dump. Rules: NO GPS, compass, ultrasonic, touch sensors; IMU allowed; ArUco/AprilTag markers are NOT allowed for us; the rulebook says "no walls for navigation" (meaning unclear: the arena may have walls but using them may be disallowed, or there may be no walls) - give answers that work in both cases and say which need walls.
> - Tests happen indoors on a hard floor first (room with walls, boxes as obstacles), then outdoors on sand.
> 
> RESEARCH RULES:
> - Use your web search tool heavily. I need CURRENT information (2025-2026): check GitHub repos (last commit date, open issues, ROS 2 Jazzy support, binary apt packages "ros-jazzy-..." availability), recent papers (2024-2026), ROS Discourse/Robotics StackExchange threads.
> - For every repo/package you name give: exact URL, last activity date you saw, Jazzy status (apt binary / builds from source / broken), and license. If you could not verify something, say "unverified".
> - Prefer things that run on a Pi 5 alongside our other nodes (we keep 2 cores for the planner).
> - Give concrete numbers (accuracy in % of distance or cm, CPU %, Hz) with sources.
> - Be specific and practical, no filler. Output Markdown.
> QUESTION 4 - How to TEST whether lidar-measured travel distance is accurate (indoors first, then sand), cheaply.
> a) Ground truth options without motion capture: tape measure + chalk marks, laser distance meter to a wall, overhead webcam tracking (we have a Logitech C270 on a laptop; markers on the ROBOT for test only are fine, they are only banned in competition) - e.g. OpenCV color blob / ArUco-on-robot tracking with a homography to the floor; phone video; total station alternatives. Give expected ground-truth accuracy of each.
> b) Test protocol: standing-still drift test, straight lines at 2-3 speeds, out-and-back, square/loop closure, pivots (does lidar odometry translate during pure rotation?), runs near walls vs open space, with/without boxes, sun outdoors. How many repeats, what to log (rosbag topics).
> c) Metrics and tools: evo (MichaelGrupp/evo) APE/RPE with ROS 2 bags (does evo read ROS 2 mcap bags in 2025-2026? rosbags library), scale error %, drift per metre, end-point error, loop-closure error, creep per minute. How to align (Umeyama with/without scale).
> d) Pass/fail thresholds that make sense for our use (travel 5-9 m to the excavation zone and return to a 2.6 x 2 m construction zone).
> e) A scripted procedure we can run on the Pi and analyse on a laptop - list steps.

### Package & Repository Reference

| Package / Repo | URL | Last Activity | ROS 2 Jazzy Status | License |
| :--- | :--- | :--- | :--- | :--- |
| **`MichaelGrupp/evo`** | `https://github.com/MichaelGrupp/evo` | Active in 2025–2026 (exact commit date unverified) | Pure Python (`pip install evo`); reads Jazzy `.mcap` bags without ROS installed | `GPL-3.0-or-later` |
| **`ternaris/rosbags`** | `https://gitlab.com/ternaris/rosbags` | Active in 2025–2026 (exact commit date unverified) | Pure Python (`pip install rosbags`); `Stores.ROS2_JAZZY` + `.mcap` supported | `Apache-2.0` |
| **`ros2/rosbag2` (`rosbag2_storage_mcap`)** | `https://github.com/ros2/rosbag2` | Active (exact commit date unverified) | `ros-jazzy-rosbag2-storage-mcap` (apt binary; default storage in Jazzy) | `Apache-2.0` |
| **OpenCV (`opencv-python`)** | `https://github.com/opencv/opencv-python` | Active (exact commit date unverified) | `pip install opencv-contrib-python` (for ArUco + homography on laptop) | `MIT` / `Apache-2.0` (OpenCV) |

---

### a) Ground Truth Options Without Motion Capture

| Method | Expected Ground-Truth Accuracy | Setup & Cost | Best Use Case |
| :--- | :--- | :--- | :--- |
| **Tape measure + chalk/masking-tape marks** | **±0.5–1.5 cm** over 5–9 m (endpoint only; no intermediate trajectory) | $5–$15, 5 min setup. Mark start/end wheel-center or chassis-corner points on floor; use a plumb bob or laser pointer on the rover. | Quick straight-line scale checks, out-and-back endpoint error, loop-closure error. |
| **Laser distance meter (LDM) to a wall** | **±0.15–0.3 cm** (typical Bosch/Leica spec is ±1.5–2.0 mm) | $25–$60. Place rover against a flat wall/board, or aim LDM at a flat target plate mounted on the rover's rear bucket. | High-precision 1D straight-line distance & standing-still creep indoors. (Requires a wall or rigid target post outdoors). |
| **Overhead Logitech C270 + OpenCV ArUco + Homography** | **±0.5–1.5 cm** in-plane (at 2–3 m ceiling height, 1280×720) | $0 (you own it). Mount C270 on a tripod/ceiling looking down. Calibrate intrinsics (`cv2.calibrateCamera`), then compute floor homography (`cv2.findHomography`) from 4 taped floor corners of known `(X, Y)`. Put a 15–20 cm ArUco marker flat on the rover's top deck. | Full 2D `(x, y, yaw)` trajectory ground truth for `evo` APE/RPE, pivots, and squares. **Caveats:** C270 has ~55–60° FOV (at 2.5 m height it covers ~2.2 × 1.3 m), rolling shutter (keep speed ≤0.35 m/s to avoid blur), and auto-exposure jitter (lock exposure manually). |
| **Phone video (4K/1080p) + Homography** | **±0.3–1.0 cm** in-plane (higher resolution & wider FOV than C270) | $0. Mount phone on a tall tripod/ladder, record 1080p/30fps, extract frames, run same ArUco + homography script offline. | Larger indoor/outdoor areas (e.g., 4×4 m square) where C270 FOV is too narrow. |
| **Total station / RTK-GPS** | **±0.1–0.5 cm** (total station) / **±1–2 cm** (RTK) | $500–$5,000+ (rentable, not cheap). | Overkill unless borrowed from a civil engineering lab. |

**Recommendation:** Use **LDM + tape/chalk** for 1D straight lines, out-and-back, and outdoor sand endpoints; use **Logitech C270 (or phone) + ArUco homography** for 2D trajectory logging indoors.

---

### b) Test Protocol

Run all tests first **indoors on hard floor** (low slip, controlled light), then repeat the key subset **outdoors on sand** (with sun).

1. **Standing-Still Drift Test (Creep):**
   - **Setup:** Rover stationary, motors disarmed (then armed at 0 command).
   - **Duration:** 3 minutes per condition: (i) indoors quiet, (ii) indoors with a person walking nearby, (iii) outdoors in direct sun.
   - **Goal:** Catch `rf2o`-style false creep (you saw 0.45 m previously).
2. **Straight Lines at 3 Speeds:**
   - **Distances:** 3 m indoors, 6 m outdoors (matching your 5–9 m arena leg).
   - **Speeds:** 0.10, 0.22, 0.35 m/s.
   - **Repeats:** 3 runs per speed.
3. **Out-and-Back (180° Pivot):**
   - Drive 4 m straight → pivot 180° in place → drive 4 m back to start mark.
   - **Repeats:** 3 runs. Separates **scale error** from **heading/pivot error**.
4. **Pure Pivot-in-Place Test:**
   - Command 90°, 180°, 360° pivots in place (0 linear velocity).
   - **Goal:** Verify lidar odometry does **not** hallucinate translation during pure rotation (common when lidar scan-matching hits symmetric walls or sparse sand).
5. **Square / Loop Closure (2×2 m or 3×3 m):**
   - Drive a closed square, return to start chalk mark.
   - **Repeats:** 3 runs. Measures **loop-closure error** (both position and yaw).
6. **Environment Matrix (Wall vs. Open Space vs. Clutter):**
   - Repeat straight-line (0.22 m/s) and 360° pivot:
     - **Near walls** (1–2 m from room walls) vs. **Open space** (center of large room/outdoors, >5 m from walls, simulating "no walls for navigation").
     - **With boxes** (30–40 cm tall boxes mimicking arena rocks) vs. **Empty floor**.
     - **Outdoors on sand in sun** (check RPLIDAR A2M8 valid-return drop below 65% indoors).

**What to log in `ros2 bag` (MCAP):**
Record `/scan`, `/tf`, `/tf_static`, `/odom` (lidar odom), `/odometry/filtered` (EKF), `/imu/data` (or STM32 yaw topic), and `/cmd_vel` (or ESC pulse topic).

---

### c) Metrics and Tools (`evo` + `rosbags`)

- **Does `evo` read ROS 2 `.mcap` bags in 2025–2026?**
  **Yes.** `evo` natively supports ROS 2 `.mcap` and `.db3` bags via `evo_ape bag2` / `evo_rpe bag2` / `evo_traj bag2` (powered by `rosbags` under the hood, no ROS 2 installation required on your laptop).
- **Key Metrics to Compute:**
  1. **Scale error (%):** `(d_odom - d_true) / d_true * 100%` (from straight-line & LDM tests).
  2. **Drift per metre (cm/m or %):** `end_point_error / total_path_length`.
  3. **End-point error (cm):** Euclidean distance between final estimated `(x, y)` and ground truth.
  4. **Loop-closure error (cm & deg):** Final `(x, y, yaw)` offset from `(0, 0, 0)` on out-and-back and square runs.
  5. **Creep per minute (cm/min):** Total path length accumulated during the 3-min standing-still test divided by 3.
  6. **APE (Absolute Pose Error) & RPE (Relative Pose Error):**
     - **Alignment:** Use **SE(2)/SE(3) Umeyama alignment WITHOUT scale** (`--align` / `-a`, **do NOT pass `-s` / `--correct_scale`**). Passing `-s` hides scale error, which is the exact thing you need to measure!
     - Example commands:
       ```bash
       # 1. Trajectory vs. Ground Truth (e.g., from overhead camera CSV/TUM or bag topic)
       evo_ape bag2 run1.mcap /gt/pose /odom --align --plot
       # 2. Local drift per 1 m window
       evo_rpe bag2 run1.mcap /gt/pose /odom --delta 1.0 --delta_unit m --align --plot
       ```

---

### d) Pass/Fail Thresholds for Caterpillar Autonomy Challenge 2026

Your rover must travel **5–9 m** to the excavation zone and return to a **2.6 × 2.0 m** construction zone (half-width = **1.0 m**).

| Metric | Pass (Green) | Marginal (Yellow) | Fail (Red) | Rationale |
| :--- | :--- | :--- | :--- | :--- |
| **Standing-still creep** | **< 2 cm/min** | 2–5 cm/min | **> 5 cm/min** | At 0.45 m creep, EKF/planner thinks rover moved almost half a body length while digging. |
| **Scale error (straight line)** | **< 2.5%** (±15–22 cm over 9 m) | 2.5–5% | **> 5%** (>45 cm over 9 m) | Must stay well inside the 2.0 m narrowest dimension of the construction zone. |
| **Pure pivot translation** | **< 3 cm** per 360° turn | 3–8 cm | **> 8 cm** | 2–3 pivots per run shouldn't shift position by >10 cm. |
| **Loop-closure / End-point error (out-and-back 12–18 m total)** | **< 30 cm** (< 2% of path) | 30–50 cm | **> 50 cm** | Leaves ≥50 cm safety margin inside the 2.6 × 2.0 m construction zone. |
| **Lidar valid returns (outdoors)** | **> 40%** (~430+ pts/scan) | 25–40% | **< 25%** | Below ~25% in sun, 2D scan-matching becomes unreliable without walls. |

---

### e) Scripted Procedure (Pi 5 Record → Laptop Analyse)

**1. On the Raspberry Pi 5 (before each test run):**
```bash
# Create a timestamped test directory and record only essential topics (low CPU/disk)
TEST_NAME="straight_022ms_run1"
mkdir -p ~/odom_tests/$TEST_NAME
ros2 bag record -s mcap -o ~/odom_tests/$TEST_NAME/bag \
  /scan /odom /odometry/filtered /imu/data /cmd_vel /tf /tf_static
```
*(Press `Ctrl+C` at the end of the run.)*

**2. Copy to Laptop:**
```bash
scp -r pi@<rover-ip>:~/odom_tests/$TEST_NAME ./odom_tests/
```

**3. On the Laptop (Python + `evo` analysis):**
1. **Install tools once:**
   ```bash
   pip install evo rosbags opencv-contrib-python numpy
   ```
2. **If using overhead C270/phone:** Run your OpenCV ArUco-homography script on the recorded video to export `gt_tum.txt` (columns: `timestamp x y z qx qy qz qw`).
3. **Evaluate with `evo`:**
   ```bash
   # Convert /odom from MCAP to TUM or compare directly:
   evo_traj bag2 ./odom_tests/$TEST_NAME/bag /odom --save_as_tum
   # Compare against ground truth (NO -s scale correction!):
   evo_ape tum gt_tum.txt odom.tum --align --plot --save_results ./odom_tests/$TEST_NAME/ape.zip
   evo_rpe tum gt_tum.txt odom.tum --delta 1.0 --delta_unit m --align --plot
   ```
4. **Quick endpoint/creep check without camera (using `rosbags`):**
   Extract the first and last `/odom` pose from `bag/*.mcap` in Python, compute `np.hypot(dx, dy)`, and compare against your LDM/tape-measure ground truth.
