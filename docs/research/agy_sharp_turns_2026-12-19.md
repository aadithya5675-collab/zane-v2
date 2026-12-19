### 1. Why Reactive Gap/Strip Planners & Short-Horizon Escapes Fail at 90° Corners

1. **Asymmetric Rear Overhang ($R_{\text{rear}} = 0.57\text{ m}$ vs $R_{\text{front}} = 0.39\text{ m}$):**
   Reactive gap/strip planners—**VFH+** (Ulrich & Borenstein, *ICRA 1998*), **Follow-the-Gap (FTG)** (Sezer & Gökasan, *RAS 2012*), and **Nearness Diagram (ND/ND+)** (Minguez & Montano, *IEEE T-RO 2004 / 2008*)—assume either a circular footprint or a symmetric center-of-rotation. When your rover enters the steer zone ($0.75\text{–}1.35\text{ m}$ ahead of bumper) and commands a gentle curve ($\omega = 0.3\text{ rad/s}$), the rear bucket swings outward by $0.57\text{ m}$ while the front only swings $0.39\text{ m}$. Evidence #4 (obstacle $5\text{ cm}$ off the bucket holding the rover for $50\text{ s}$) is the classic **ND+ "Low Safety" (LS1/LS2)** trap: an obstacle penetrates the rear security zone, so any forward+turn command violates the safety layer.
2. **Myopic Strip Horizon ($0.75\text{ m}$) + Single-Scan Memorylessness:**
   A $0.75\text{ m}$ strip only checks $1.06\text{ m}$ ahead of `base_link`. At a 90° corner, the front wall enters the stop zone before the side corridor is fully visible in the forward strip. Without memory of the side/rear walls, the planner sees a "gap" at the corner edge, turns $+15^\circ\text{–}45^\circ$, sees the next slice of the same wall, and nibbles (Evidence #5: `+15, +45, -45, -45`).
3. **What Corner-Specific Literature Does:**
   - **Line/Segment Extraction (Split-and-Merge / RANSAC):** Extracts planar wall segments from the 2D scan to detect L-junctions (two segments intersecting at $\approx 90^\circ \pm 15^\circ$) *before* reaching the stop zone, rather than treating wall points as independent obstacles.
   - **ND+ "Low Safety" (LS) Motion Laws:** Explicitly switches from goal-seeking to a **tangential/wall-alignment** law when any sector is inside the security radius, preventing the planner from commanding turns that swing the rear into the near wall.
   - **TangentBug (Kamon et al., *IJRR 1998*):** Tracks the **leaving point** (discontinuity/edge of the obstacle boundary) rather than the center of a short strip, committing to boundary-following until the line-of-sight to the exit corridor clears.
   - **Anticipatory "Turn Early" & Lattice Primitives:** Uses a longer corridor goal ($2\text{–}3\text{ m}$) and kinematically feasible lattice primitives (e.g., `nav2_smac_planner` Smac Lattice) that encode the exact asymmetric footprint in $(x, y, \theta)$.

---

### 2. Making a 90° Corner a Single Clean Manoeuvre

#### Exact Pivot Geometry
- **Effective Rear Sweep Radius:**
  $$R_{\text{rear}} = \sqrt{0.52^2 + 0.23^2} = 0.569\text{ m} \approx 0.57\text{ m}$$
  With `nav2_collision_monitor` padding ($+0.02\text{ m}$):
  $$R_{\text{eff}} = \sqrt{0.54^2 + 0.25^2} = 0.595\text{ m} \approx 0.60\text{ m}$$
- **Minimum Wall Standoff for a Clean 90° In-Place Pivot:**
  - `base_link` must be $\ge 0.60\text{ m}$ from **both** the front wall and the outside side wall (the side the rear bucket swings toward).
  - Since the front bumper is at $+0.31\text{ m}$, stopping at **$0.30\text{ m}$ bumper-to-front-wall** puts `base_link` at $0.61\text{ m}$ (just enough). Stopping at your current **$0.75\text{ m}$** stop zone puts `base_link` at $1.06\text{ m}$ from the front wall—plenty of front clearance, *but* if you are in a narrow corridor ($< 1.20\text{ m}$ wide), `base_link` is $< 0.60\text{ m}$ from the side wall, making an in-place 90° pivot geometrically impossible.

#### Corner-Handling State Machine (in Steer Zone, $1.0\text{–}1.5\text{ m}$)
1. **Detect L-Corner Early:** When two fitted line segments meet at $75^\circ\text{–}105^\circ$ (or a front wall spans $> 0.6\text{ m}$ across the forward arc at $1.0\text{–}1.5\text{ m}$), query the $4\times 4\text{ m}$ local occupancy grid for the side with the longer free run ($\ge 1.5\text{ m}$).
2. **Check Pivot Feasibility:**
   - **Case A (Standoff $\ge 0.60\text{ m}$ from front & outside wall):** Drive straight to `base_link` standoff $\approx 0.65\text{–}0.75\text{ m}$ from the front wall, then execute **one single $\pm 90^\circ$ pivot** (skipping intermediate steer-zone curves).
   - **Case B (Corridor $< 1.20\text{ m}$ or side wall $< 0.60\text{ m}$):** Trigger a **3-point turn** immediately: reverse $0.35\text{–}0.40\text{ m}$ with a $\mp 20^\circ$ arc (swinging the rear *into* the open side), pivot $\pm 60^\circ\text{–}70^\circ$, then drive forward out.

---

### 3. Local-Grid Gap Selection & Scoring (Stopping 15°–45° Nibbling)

**Yes—switch gap selection from the single scan to the $4\times 4\text{ m}$ local occupancy grid.** A single 13 Hz RPLIDAR A2M8 scan drops points in sunlight and loses the side/rear walls as soon as you turn.

Replace the binary "$0.75\text{ m}$ strip clear" test with a **multi-horizon raycast + footprint-sweep score** over candidate headings $\theta \in [-120^\circ, +120^\circ]$ (step $5^\circ$):

1. **Feasibility Filter:** Exact footprint sweep from `base_link` along $\theta$ must be collision-free for at least $d_{\min} = 0.75\text{ m}$ (or $0.90\text{ m}$ in escape).
2. **Scoring Function:**
   $$J(\theta) = w_{\text{len}} \cdot \min(d_{\text{free}}(\theta), 3.0) + w_{\text{wid}} \cdot w_{\text{corridor}}(\theta) - w_{\Delta} \cdot |\theta - \theta_{\text{prev}}| - w_{\text{flip}} \cdot \mathbb{I}(\text{sign}(\theta) \neq \text{sign}(\theta_{\text{prev}}))$$
   - $d_{\text{free}}(\theta)$: free run distance along $\theta$ in the local grid (capped at $3.0\text{ m}$, rewarding $2\text{–}3\text{ m}$ corridors over $0.8\text{ m}$ dead-ends).
   - $w_{\text{corridor}}(\theta)$: minimum lateral clearance along the first $1.5\text{ m}$ of $\theta$.
   - **Hysteresis:** Keep $\theta_{\text{prev}}$ unless a new heading $\theta_{\text{new}}$ beats it by $\ge 20\%$ in $J(\theta)$ (or $\theta_{\text{prev}}$ becomes blocked). This eliminates `+15, +45, -45, -45` oscillation.

---

### 4. Avoiding Planner / `nav2_collision_monitor` Fights

In Evidence #3, `approach` mode (`time_before_collision: 0.8 s`) throttled escape drives/reverses to near zero whenever an obstacle was within $\sim 0.2\text{ m}$, causing $4\text{–}9\times$ `drive 0.10` timeouts. At $0.30\text{ m/s}$, $0.8\text{ s}$ projects $0.24\text{ m}$ ahead—which is *inside* the clearance of tight escape primitives.

**Concrete Nav2 `collision_monitor` changes:**
1. **Replace `approach` with `slowdown` + `stop`:**
   - `approach` dynamically scales velocity down to near-zero to preserve `time_before_collision`, fighting the planner's discrete `0.10 m` / `0.25 m` primitives.
   - Use a tight **`stop`** polygon (`footprint + 0.02 m`) and a **`slowdown`** polygon (`footprint + 0.15 m` front/rear, `+0.08 m` sides, `slowdown_ratio: 0.5`, `min_points: 4`).
2. **Match Footprints & Margins:**
   Ensure the planner's A* / strip-check footprint is **at least** `monitor_stop_footprint + 0.02 m` (i.e., $+0.04\text{ m}$ total over physical hull) so the planner never commands a move that `collision_monitor` will immediately zero out.
3. **Feed Monitor State to the Planner:**
   Subscribe to `/collision_monitor_state` (or compare `/cmd_vel_raw` vs `/cmd_vel` output). If `collision_monitor` is actively throttling during an escape primitive, abort the primitive immediately instead of waiting for the $16\text{ s}$ timeout.

---

### 5. Robustness Fixes (Directly from Run Logs)

1. **Reset Stuck/Held Timers on Every Mode Change (Evidence #1):**
   Reset the `< 5 cm in 2 s` ESC-pulse timer and `lidar_stuck` timer **on entry and exit of every pivot/turn and every mode transition** (`reactive <-> turn <-> escape`). A turn-in-place has $0\text{ cm}$ linear travel by definition; its duration must never count toward linear-progress timeouts.
2. **Unique Turn IDs Across Restarts (Evidence #2):**
   Initialize `turn_id` on the Pi from `(int(time.time()) & 0xFFFF) << 8` (or a random 16-bit seed at boot, never `1`), and have the STM32 treat `turn_id == 0` as invalid/reset.
3. **Detect Dead Safety-Layer Output at Startup (Evidence #3):**
   At node startup, block autonomous motion until `/cmd_vel` (output of `collision_monitor`) has published $\ge 1$ message within the last $1.0\text{ s}$ (or echo-test a zero-twist `Twist` on `/cmd_vel_raw` and verify it appears on `/cmd_vel`). If `/cmd_vel` goes silent for $> 1.0\text{ s}$ during a run, halt and raise an operator fault.

---

### 6. Prioritised Action Plan & Offline Validation

| Priority | Change | Expected Effect on Corners |
| :--- | :--- | :--- |
| **1 (Smallest)** | Reset pulse/lidar stuck timers on every turn/mode transition; seed `turn_id` from boot time; add `/cmd_vel` heartbeat check. | Eliminates false post-turn U-turns (`183°`), skipped first turns, and silent safety-layer runs. |
| **2** | Switch `nav2_collision_monitor` from `approach` (`0.8 s`) to `stop` (`+2 cm`) + `slowdown` (`+15 cm`, `0.5x`), and pad planner footprint by $+4\text{ cm}$. | Stops `drive 0.10` / `reverse 0.10` throttling and $16\text{ s}$ timeouts during tight escapes. |
| **3** | Move gap selection to the $4\times 4\text{ m}$ local grid with $2\text{–}3\text{ m}$ free-run scoring + $20\%$ hysteresis. | Stops `15°–45°` nibbling and sunlight-dropout oscillation at corners. |
| **4** | Add steer-zone L-corner detector (line fit) + standoff check ($0.60\text{ m}$ `base_link` clearance) for single $90^\circ$ pivot vs 3-point turn. | Turns sharp 90° corners into a single clean manoeuvre. |

#### Offline Validation
- **Frozen-Frame Bag Replay:** Extract the exact `LaserScan` + `Imu` + local-grid frames at the moment of failure in Runs 1–5. Assert that the new planner outputs a single $\pm 90^\circ$ pivot (when standoff $\ge 0.60\text{ m}$) or a 3-point turn (when $< 0.60\text{ m}$), with zero `183°` U-turns.
- **2D Simulator Suite:** Test 20 trials each of **L-shaped 90° corners**, **U-turns**, and **corridors ($0.7\text{ m}, 0.9\text{ m}, 1.2\text{ m}$ wide)** with simulated $+2\text{ cm}$ `collision_monitor` stop-zone and $10\%$ random scan dropouts. **Pass criteria:** $\ge 95\%$ completion, $\le 1$ direction flip per corner, zero $> 5\text{ s}$ monitor holds.

#### ROS 2 Jazzy Repos Worth Reusing
- **Line/Corner Extraction:** [`wntdev99/laser_line_extraction`](https://github.com/wntdev99/laser_line_extraction) (ROS 2 Jazzy port of `laser_line_extraction` for fast 2D segment/corner fitting).
- **Lattice Primitives:** `nav2_smac_planner` (Smac Lattice in Nav2 Jazzy) for asymmetric-footprint kinematic primitives if you later replace the custom A* escape.
