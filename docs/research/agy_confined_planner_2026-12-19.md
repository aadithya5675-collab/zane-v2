### Why Your Current Planner Oscillates (Geometry + Horizon Diagnosis)

Before comparing planners, notice a structural asymmetry in your rover that explains both failure modes directly:

* **Severe rear-sweep asymmetry:** `base_link` is at `(0, 0)`, with the front bumper at `+0.31 m` and the rear bucket at `-0.52 m` (`y ∈ [-0.23, +0.23]`). When pivoting in place:
  * Front corner sweep radius: $r_{\text{front}} = \sqrt{0.31^2 + 0.23^2} = 0.386\text{ m}$ ($+0.03\text{ m}$ margin $\rightarrow 0.416\text{ m}$).
  * Rear bucket corner sweep radius: $r_{\text{rear}} = \sqrt{0.52^2 + 0.23^2} = 0.569\text{ m}$ ($+0.03\text{ m}$ margin $\rightarrow 0.599\text{ m}$).
  * Any obstacle inside an annulus of $0.39\text{–}0.60\text{ m}$ near the sides or rear allows a small forward wiggle but blocks a large rotation because the **rear bucket swings wide** into the opposite side wall/boulder.
* **Why `-31 +46 -47 +52 -57 +63 -61 +62` happens:**
  1. Your reverse condition (`total left+right turn window < 50°`) stays **false** whenever each side has ~30–40° of sweep before the rear bucket hits something (e.g., `60–80°` total), even when **zero** angle inside that sweep opens a `0.75 m` forward strip.
  2. Picking the *nearest* gap or turning to the sweep limit leaves the rover parked at the edge of an obstacle. On the next scan, the opposite sweep limit is now closer to $0^\circ$ or slightly less blocked, so it reverses sign and repeats with slightly growing angle as the rover drifts/slips.
  3. **1-step horizon:** It cannot plan `[reverse 0.35 m -> pivot 70° -> drive forward]`, because no single pivot succeeds from the current `(x, y)`.

---

### 1. Critical Evaluation of Established Local Planning Approaches

| Approach | Key Papers / Implementations | Asymmetric Rectangular Footprint | Confined Spots & Escapes | Oscillation Tendency | No Map / No Goal Exploration | Raspberry Pi 5 (4-core) CPU |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **ND / ND+ / Smooth ND** | Mínguez & Montano ([IEEE TRO 2004](https://ieeexplore.ieee.org), [ICRA 2004](https://ieeexplore.ieee.org)); Durham & Bullo ([IROS 2008 PDF](https://motion.mee.ucsb.edu/publications/2008-db-sind.pdf)) | **Poor.** Formulated as 1D polar sector gaps for circular/point robots; rear bucket `-0.52 m` must be hacked via large safety inflation (`R = 0.60 m`), which closes passable 0.65 m corridors. | **Moderate.** ND+ handles U-traps well in 2D if you can turn freely, but lacks native multi-step reverse/pivot sequences. | **Low–Moderate.** SND removes ND's discrete law-switching jitter, but still oscillates if gaps are narrower than the inflated circle. | **Needs dummy forward goal** (e.g., `+3 m` ahead in body or gyro frame). | **Trivial** (`< 1 ms` at 13 Hz). |
| **VFH+ / VFH\*** | Ulrich & Borenstein ([ICRA 1998](https://www.cmu.edu), [ICRA 2000](https://www.cmu.edu)) | **Poor–Moderate.** VFH+ widens obstacle sectors by `R_robot` + trajectory arcs, again forcing conservative circular radius (`0.57 m`) or custom rectangular masking. | **VFH+: Poor; VFH\*: Good.** VFH\* uses $A^*$ look-ahead over candidate steering steps (typically 5–10 steps of $d_s$), solving traps, though standard VFH\* does not reverse. | **Low (VFH\*)** due to hysteresis (`hyst` thresholds on polar bins) + look-ahead verification. | **Needs dummy forward goal** (bias toward straight ahead + open valley). | **Very Low** (`1–3 ms` for VFH\*). |
| **Follow-the-Gap (FTG)** | Sezer & Gökasan ([RAS 2012](https://www.sciencedirect.com)); [f1tenth_lab4_template](https://github.com/f1tenth/f1tenth_lab4_template) | **Poor.** Assumes Ackermann/point-like cornering; ignores rear-bucket swing during pivots. | **Poor.** Purely 1-scan reactive; cannot back out of a cul-de-sac. | **High in clutter** without strong heading hysteresis/disparity-extender filtering. | **Native** (just picks deepest/widest gap ahead). | **Trivial** (`< 0.5 ms`). |
| **DWA / DWB** | Fox, Burgard, Thrun ([IEEE RAM 1997](https://doi.org/10.1109/100.580977)); Nav2 `nav2_dwb_controller` | **Good** via `ObstacleFootprint` critic (checks polygon against costmap). | **Poor.** Single-arc constant-$(v, \omega)$ rollout over `sim_time` (~1.5–2.0 s) cannot discover `[reverse -> pivot -> forward]`. | **High in confined spots**; DWB famously dithers between `RotateToGoal` and `ObstacleFootprint` or stalls when all forward arcs clip a corner. | **Requires goal/path** (critics like `PathAlign`, `GoalDist` drive motion). | **Low–Moderate** (`5–15 ms` at 20 Hz in C++). |
| **MPPI (`nav2_mppi_controller`)** | [nav2_mppi_controller](https://github.com/ros-navigation/navigation2/tree/main/nav2_mppi_controller) (Nav2 Jazzy) | **Good** with `ObstaclesCritic.consider_footprint: true` (exact SE(2) polygon cost, slower than point check). | **Poor–Moderate.** Sampling Gaussian control noise around the previous trajectory gets stuck in local minima when a **mode switch** (e.g. reverse $\rightarrow$ 90° pivot $\rightarrow$ forward) is needed; `DiffDrive` model works, but horizon (`~2–3 s` at `0.35 m/s` = `0.7–1.0 m`) is too short to plan multi-point escapes from a tight pocket. | **Moderate.** Smooth trajectories, but gets stuck oscillating/stalling against local-minimum rock pockets without a global path around them. | **Not suited directly.** MPPI needs a reference path/goal (`PathFollowCritic`, `GoalCritic`) and clean `odom` TF. | **Moderate–High.** With Eigen optimization in Jazzy, feasible at `20 Hz` on Pi 5 with `batch_size: 500–800`, `time_steps: 30–40`, `consider_footprint: true` (adds cost). |
| **TEB (`teb_local_planner`)** | Rösmann et al. ([RAS 2017](https://doi.org/10.1016/j.robot.2016.11.007), [IROS 2017](https://doi.org/10.1109/IROS.2017.8206458)); [ros2-master](https://github.com/rst-tu-dortmund/teb_local_planner) | **Very Good.** Supports custom polygon / two-circle footprint approximation (`footprint_model: polygon` or `two_circles`) and **native reversing + in-place rotation**. | **Good** when a feasible homotopy class exists (`enable_homotopy_class_planning: true`), *but* sparse outdoor LiDAR points create noisy/jumping obstacles that destabilize the `g2o` optimization. | **Low–Moderate** (via homotopy class switching + hysteresis `selection_cost_hysteresis`), though `g2o` can oscillate between two nearly equal homotopy paths. | **Requires goal pose + odom TF.** | **Moderate–High** (`15–40 ms` with homotopy parallelization; heavy on Pi 5 if un-tuned). |
| **Artificial Potential Fields (APF)** | Koren & Borenstein ([ICRA 1991](https://ieeexplore.ieee.org)) | **Poor.** Treats robot as point charge. | **Fails.** Local minima traps, corridor oscillation, and blocked passageways (Koren & Borenstein 1991). | **Severe.** Classic oscillation between narrow walls/boulders. | Dummy forward force works in open space only. | **Trivial.** |
| **Bug / TangentBug** | Kamon, Rimon, Rivlin ([IJRR 1998](https://journals.sagepub.com)) | **Poor natively** (assumes point robot sliding along obstacle boundary). | **Good** for escaping large U-shaped/concave traps once boundary-following is triggered. | **Low** if committed to one wall-follow direction (`left` or `right`) until leaving condition met. | **Needs a goal** (or a fixed compass heading like "explore North/forward") to define the leave condition. | **Trivial.** |
| **SE(2) Local State-Lattice / Hybrid-A\*** | Pivtoraiko et al. (JFR 2009); [nav2_smac_planner](https://github.com/ros-navigation/navigation2/tree/main/nav2_smac_planner) | **Exact.** Checks the true offset `0.83 x 0.46 m` polygon (`x ∈ [-0.52, +0.31]`) at every discrete $(x, y, \theta)$ and along swept turns. | **Best-in-class.** Natively chains `reverse -> pivot -> drive` or `pivot -> reverse arc -> pivot -> drive` through tight asymmetric clearances. | **Very Low** when replanned only on maneuver completion/invalidation with direction-reversal & hysteresis costs. | **Works cleanly without a global goal:** goal condition is simply "reach any clear exit state $\ge 1.0\text{ m}$ from start with an unobstructed forward corridor" (or maximize forward/open-space utility). | **Very Fast on a small local grid!** On a `4 m x 4 m` grid at `5 cm` resolution (`80 x 80` cells, `72` headings at `5°`), a bounded A* (max 1,500–3,000 expansions) takes **~3–12 ms in C++** or **~15–40 ms in vectorized Python/NumPy**, and only runs when trapped (not at 13 Hz). |

**Bottom line for Question 1:**
* Purely reactive 1-scan planners (ND/SND, FTG, VFH+, DWA) fail in your confined boulder pockets for the same fundamental reason: either they approximate your asymmetric `0.83 x 0.46 m` body with a `0.57 m` circle (throwing away valid maneuvers) or they only search 1 step ahead (cannot plan `reverse -> pivot -> forward`).
* **MPPI** and **TEB** solve continuous path-tracking toward a goal with odometry, which you *don't* have outdoors right now, and MPPI struggles to discover discrete multi-step `[reverse -> big pivot -> forward]` mode switches.
* The right architecture is **two-tier**: keep a **fast reactive gap/steering layer** (improved with asymmetric footprint clearance + gyro tabu) for open space, and trigger a **local SE(2) State-Lattice / Hybrid-A\* escape planner** over a **gyro-aligned `4 m x 4 m` local occupancy grid** whenever the rover enters a confined spot.

---

### 2. Multi-Step Escape Planning Without Wheel Odometry

#### A. Building a Reliable `4 m x 4 m` Rolling Local Grid (No Wheel Odom, Sparse Sun Scans)
Because your RPLIDAR A2M8 drops rays in direct sun and `rf2o` fails outdoors, **do not rely on free-running laser odometry**. Instead, fuse what *is* reliable on your rover:

1. **Local Frame `escape_odom`:** Reset or maintain a rolling `4.0 m x 4.0 m` grid (resolution `0.04 m` or `0.05 m` $\rightarrow 80 \times 80$ cells; `0.04 m` gives `100 x 100` cells) with `yaw` driven directly by the **STM32 gyro** (accurate to `1–4°`).
2. **Motion update between scans:**
   * **During in-place pivots (`turn-by-angle`):** Commanded $v = 0$, gyro gives exact $\Delta\theta$. Scans taken while pivoting merge directly into the grid with near-zero translation error—immediately filling in sunlit dropouts!
   * **During short drive/reverse segments (`0.25–0.60 m`):** Use commanded/calibrated speed ($v_{\text{est}} \approx 0.35\text{ m/s}$ during steady state, with ramp profile) integrated along gyro yaw $\theta(t)$:
     $$\Delta x = v_{\text{est}}\cos\theta(t)\,\Delta t, \quad \Delta y = v_{\text{est}}\sin\theta(t)\,\Delta t$$
   * **Optional bounded 2-DoF scan-to-grid correction (only if $\ge 25$ valid LiDAR hits):** Because the gyro already pins $\theta$ within $1\text{–}4^\circ$, scan matching reduces from unstable 3-DoF `(x, y, θ)` to a tiny **2-DoF `(dx, dy)` brute-force correlation** over $\pm 0.12\text{ m}$ (e.g., $5 \times 5$ shifts at `0.04 m` = 25 array evaluations, `< 0.5 ms` in NumPy!). If the best score doesn't clearly beat the dead-reckoned prior by a margin, **keep the dead-reckoned pose** so sparse outdoor scans can never corrupt the map like `rf2o` does.
3. **Temporal Decay / Ray-clearing:**
   * Use simple **log-odds or decaying occupancy confidence** (`occ[cell] ∈ [0, 1]`): hit increments `+0.45`, time-decay `-0.08/s` (or halving every `4–6 s`), and raycast clearing only up to `0.95 * range` (with a minimum hit threshold so sparse sun rays don't erase real boulders—better yet, **only clear cells along rays that actually got a return**, never on `inf`/`nan`/max-range dropouts!).
   * **Crucial outdoor rule:** On RPLIDAR A2M8 in sunlight, missing rays (`0` or `inf`) mean *unknown*, **not** free space! Never clear cells on missed rays; only mark free space along valid range returns $< r_{\max}$.

#### B. Exact Asymmetric Footprint & Swept-Volume Evaluation
With a `100 x 100` (`4 cm`) or `80 x 80` (`5 cm`) grid, checking `x ∈ [-0.52, +0.31]`, `y ∈ [-0.23, +0.23]` + `0.03 m` safety margin (`x ∈ [-0.55, +0.34]`, `y ∈ [-0.26, +0.26]`) is **exact and O(1)** using **precomputed binary masks** at startup:

1. **Discrete headings:** $N_\theta = 72$ bins ($\Delta\theta = 5^\circ$).
2. **Static Pose Mask $M[\theta_{\text{idx}}]$:** Precompute the `(dx_cells, dy_cells)` integer offsets of all grid cells overlapping the padded rectangle `[-0.55, +0.34] x [-0.26, +0.26]` rotated by $\theta$. At `5 cm` cells, each mask is only ~`19 x 11` cells (~170 occupied offsets).
3. **Swept-Pivot Mask $S[\theta_{\text{idx}}, \Delta\theta]$:** For each starting heading $\theta_{\text{idx}}$ and each primitive pivot step (e.g., $\Delta\theta \in \{\pm 15^\circ, \pm 30^\circ\}$), precompute the **union of static masks** swept from $\theta_{\text{idx}}$ to $\theta_{\text{idx}} + \Delta\theta$ in $2.5^\circ$ substeps.
   * Why this matters: Checking whether a `+30°` pivot collides is **one single array lookup** `np.any(occ_dilated[cx + sx, cy + sy])`—exact to the millimeter of your offset rear bucket, zero runtime trigonometry!
4. **Soft Clearance Scoring (for ranking, not just binary collision):**
   * Precompute a **Distance Transform** (`scipy.ndimage.distance_transform_edt` on the binary obstacle grid, `< 0.3 ms`) once before running the escape search.
   * For any candidate pose `(x, y, θ)`, sample the 4 corners + 6 perimeter midpoints (10 points total) on the EDT grid to get exact minimum clearance $d_{\min}$ in meters in `~2 microseconds`.

#### C. Candidate Maneuver Sequences (STM32-Native Motion Primitives)
Instead of arbitrary continuous velocities, build the search directly around primitives your **STM32 actually executes accurately**:

* **State:** $(x, y, \theta_{\text{idx}})$ on a coarse search lattice, e.g. $\Delta xy = 0.05\text{ m}$ (or `0.10 m`), $\Delta\theta = 15^\circ$ (`24` headings), plus `last_dir ∈ {-1, 0, +1}` (prevents chattering) and `depth ∈ [0..5]`.
* **Action Primitives from state $(x, y, \theta)$:**
  1. `PIVOT(Δθ)` for $\Delta\theta \in \{\pm 15^\circ, \pm 30^\circ, \pm 60^\circ, \pm 90^\circ\}$ — checked with exact **Swept-Pivot Mask** (decomposed into $15^\circ$ steps so a $90^\circ$ turn validates every intermediate $15^\circ$ bin).
  2. `FWD(d)` for $d \in \{0.25\text{ m}, 0.50\text{ m}\}$ — checked every `0.05 m` along $\theta$ with Static Pose Mask.
  3. `REV(d, Δθ)` for $d = -0.25\text{ m}$ or $-0.40\text{ m}$ with $\Delta\theta \in \{0^\circ, \pm 20^\circ\}$ (straight reverse or STM32 reverse-arc!) — checked every `0.05 m` along the arc with Static Pose Mask.
* **Goal / Exit Condition for the Local Search:**
  A node $(x, y, \theta)$ is a **valid escape exit** if:
  * A forward corridor of width `0.52 m` (`0.46 m + 2*0.03 m`) is collision-free for at least `L_exit = 0.90 m` ahead of the bumper (`+0.31 m`), **AND**
  * Either net displacement from start $\ge 0.25\text{ m}$ or $|\theta - \theta_{\text{start}}| \ge 35^\circ$ (not trivially staying in the jammed spot), **AND**
  * $\theta$ is not inside a **gyro-tabu heading bin** (see Section 3).
* **Cost Function per Transition:**
  $$J = w_{\text{step}} + w_{\text{rot}}|\Delta\theta| + w_{\text{rev}}\cdot \mathbb{I}[\text{reverse}] + w_{\text{flip}}\cdot \mathbb{I}[\text{sign}(\Delta\theta_k) \neq \text{sign}(\Delta\theta_{k-1})] + w_{\text{clear}}\cdot \max(0, d_{\text{pref}} - d_{\min})$$
  With `max_expansions = 1500` and `max_depth = 5` (typically solves in 2–4 moves, e.g., `REV(-0.30 m) -> PIVOT(+60°) -> FWD(0.50 m)`), A* / Dijkstra finds the globally best multi-step escape inside the `4 x 4 m` grid cleanly.

---

### 3. Anti-Oscillation Strategies with Concrete Guarantees

| Strategy | How to Implement Correctly | What Guarantee / Failure Mode It Has |
| :--- | :--- | :--- |
| **1. Gyro-Referenced Visited-Heading Tabu** | Track a 24-bin ($15^\circ$) circular array `tabu_until[bin]` in **world gyro yaw** (not body frame!). Whenever the rover aborts/stops or hits a blocked state facing world yaw $\psi$, set `tabu_until[bin(ψ) ± 1] = now + 15.0 s`. | **Breaks `-31 +46 -47 +52...` deterministically:** because gyro yaw is world-fixed (1–4° drift over minutes), bouncing back to the previous blocked world heading is **forbidden** until the timer expires or the rover translates $> 0.8\text{ m}$. |
| **2. Committed Full-Sweep Latch (`0..360°`)** | If entering an in-place turn when no multi-step escape is needed, commit to sign $s \in \{+1, -1\}$ and track `cum_turn` and `sweep_blocked`. Allow turning up to $\pm 220^\circ$ (or $360^\circ$ if clear). If `sweep_blocked` occurs before finding an exit, **do NOT immediately flip to $-s$**—instead escalate directly to the **multi-step local-grid planner** (which evaluates `reverse` + opposite turn together). | **Guarantees no in-place ping-pong:** you never reverse turn sign just because you touched a sweep limit; sign flips only happen when a full multi-step sequence proves the other way actually exits. |
| **3. Best-Clearance Gap Scoring (Replace Nearest-Gap)** | Instead of picking the smallest $|\Delta\theta|$ that barely clears `0.75 m`, score every feasible gap $(\theta_g, w_g, d_g)$ by:<br>`score = w_depth * min(d_g, 2.0) + w_width * min(w_g, 1.2) - w_turn * |Δθ| - w_flip * flip_penalty`<br>Require a **hysteresis margin**: only change committed gap direction if `new_score > 1.25 * current_score` (or current gap becomes blocked). | Prevents the rover from aiming at the razor-edge of a boulder where a `2°` gyro error or sand slip puts the corner back into the stop zone 0.2 s later. |
| **4. Reversal Penalty & Action Commitment Latch** | Penalize changing turn sign ($w_{\text{flip}}$) heavily in both the reactive gap selector and the lattice planner, and enforce a **minimum commitment** (finish the commanded STM32 maneuver unless emergency stop `< 0.12 m` fires). | Eliminates the `±12° x 25` chatter caused by re-evaluating noisy single scans at 13 Hz on boundary thresholds. |
| **5. Bounded Retry Escalation + Timeout** | Maintain an `escape_attempts` counter in the current `1.0 m` radius: `0–1`: normal lattice escape (`3 cm` margin); `2`: relax safety margin from `3 cm` to `1.5 cm` and allow `REV(-0.50 m)`; `3`: execute max-free-space backup + committed $135^\circ$ turn. | **Liveness guarantee:** Even in worst-case sensor noise or dead-end canyons, the rover cannot spin forever in one spot. |

---

### 4. Concrete Recommended Architecture for This Rover

Keep what already works in open space, fix the gap metric, and add a **Confined-Space Escape Mode** backed by the `4 m x 4 m` gyro-aligned grid.

#### Mode State Machine
1. **`CRUISE_STEER` (existing 13 Hz reactive layer, upgraded):**
   * Runs every scan (`13 Hz`).
   * Maintains the `4 m x 4 m` rolling local grid continuously in the background (so when a trap occurs, you **already have** the last 3–5 seconds of fused obstacle history around the sides and rear bucket!).
   * Uses **Best-Clearance Gap** inside the `0.60–1.20 m` steer zone instead of nearest-gap, with gyro-heading hysteresis.
2. **Trigger -> `ESCAPE_PLAN` (Confined-Space Mode):**
   Enter `ESCAPE_PLAN` when **any** of these hold:
   * Stop zone triggered (`< 0.60 m` ahead) **AND** no single in-place pivot inside the clear sweep opens a `>= 0.90 m` corridor (checked with exact asymmetric footprint).
   * **Oscillation detector:** $\ge 2$ turn-sign reversals within `8.0 s` OR cumulative rotation $> 150^\circ$ with estimated net translation $< 0.30\text{ m}$.
   * Total unobstructed left+right pivot window `< 70°` (raised from `50°` because `r_rear = 0.569 m` makes tight angles unrecoverable without backing up).
3. **`ESCAPE_PLAN` Execution Loop:**
   * **Step 1 (Snapshot & Update):** Take the current `4 m x 4 m` occupancy grid (padded by `0.03 m`, plus `EDT` distance field). Mark the current gyro yaw $\psi_{\text{now}} \pm 15^\circ$ into the **visited-heading tabu**.
   * **Step 2 (Lattice Search):** Run bounded A* (`max_depth = 5`, `max_expansions = 1500`) over primitives `{PIVOT(±15, ±30, ±60, ±90°), FWD(0.25, 0.50 m), REV(-0.25, -0.40 m; arc 0, ±20°)}` using precomputed rotated & swept footprint masks.
   * **Step 3 (Execute 1st Primitive — or Pivot+Move Sequence):** Send the first primitive to the STM32 (`turn-by-angle` or timed `drive/reverse` with yaw rate). Wait for STM32 `done` (or abort early only if an unexpected new obstacle enters `< 0.15 m` of the moving bumper/bucket).
   * **Step 4 (Verify & Re-plan or Exit):** Update the local grid pose with STM32 gyro $\Delta\theta$ + dead-reckoned/2D-correlated $\Delta xy$.
     * **Exit to `CRUISE_STEER`** only when: forward strip (`y ∈ [-0.26, +0.26]`) is clear to $\ge 0.95\text{ m}$ past the bumper **AND** the heading is not tabu **AND** either remaining planned steps $= 0$ or open-space steering is clear.
     * Otherwise, repeat Step 2 (replanning from the updated grid, which now includes fresh scans from the new pose!).

#### Concrete Starting Parameters (Tuned to Your Rover)
* **Footprint (padded):** `x ∈ [-0.55, +0.34] m`, `y ∈ [-0.26, +0.26] m` (`3 cm` margin; fallback `1.5 cm` if search fails twice).
* **Local Grid:** `4.0 m x 4.0 m` (`80 x 80` at `0.05 m/cell`), decay half-life `5.0 s`, hit weight `+0.45`, free-ray weight `-0.15` (only along valid returns `< 0.95 * range`; never clear on `inf`/`nan`).
* **Lattice Search:** `xy` bin `0.05 m` (or `0.10 m` for speed), `θ` bin `15°` (`24` bins), `max_depth = 5`, `max_expansions = 1500`.
* **Costs:** `w_step = 0.2`, `w_rot = 0.5 / rad`, `w_rev = 0.8` (discourages unnecessary backing, still strongly prefers 1 clean reverse over 3 pivots), `w_flip = 1.2`, `w_clear = 2.0` for `d_min < 0.12 m`.
* **Exit Corridor:** `0.95 m` clear past `+0.31 m` bumper (`0.52 m` wide).
* **Tabu Window:** `15.0 s` or cleared once rover translates `> 0.80 m`.

#### CPU Budget on Raspberry Pi 5 (Python + NumPy, ROS 2 Jazzy)
* **Background Grid Update (at `13 Hz`):** ~360 polar points $\rightarrow$ vectorized NumPy ray-mark + decay on `80 x 80` grid: **`~0.8–1.5 ms`** (`< 2%` of 1 core).
* **Escape Planner (runs ONLY on mode entry / primitive completion, i.e., every `1–3 s`, NOT at 13 Hz):**
  * `scipy.ndimage.distance_transform_edt` on `80 x 80`: **`~0.3 ms`**.
  * Python A* with `1500` expansions using precomputed integer mask indexing into a flattened `80 x 80` NumPy/array buffer: **`~15–40 ms`** in pure Python (or **`< 3 ms`** if written with Numba/Cython or a small C++ `pybind11` helper). Even `40 ms` once every `1.5 s` while the rover is stopped planning its next STM32 move is completely invisible on a Pi 5.

#### Offline Bag Validation & Simulation Plan
1. **Frozen-Frame Replay on Recorded Failure Bags (Fastest First Test):**
   * Extract `rosbag2` slices covering the `-31 +46 -47...` and `±12° x 25` episodes.
   * Feed the `5 s` window of `/scan` + STM32 `/imu` (or gyro yaw) leading up to the failure into the local grid builder, freeze at the exact moment your old planner flipped direction, and run the lattice search. Verify it chooses a clean `[REV -> PIVOT -> FWD]` or committed sweep with `0` collisions under the exact `[-0.55, +0.34] x [-0.26, +0.26]` polygon.
   * *Note on bags:* You can test **open-loop single-escape decisions** on static bags, and **pseudo-closed-loop** over stationary-pivot segments (transforming the bag's initial scan by simulated commands), but full multi-step reverse+drive feedback requires simulation.
2. **Closed-Loop Simulation (MuJoCo or Gazebo Harmonic in Jazzy):**
   * **Do NOT feed ground-truth `/odom` to the planner!** Build a mock STM32 node that:
     * Executes `turn-by-angle` with realistic `±2.5°` Gaussian/bias gyro error and `0.35 m/s` speed with sand-slip perturbation (`±15%` actual distance).
     * Drops **20–40% of LiDAR rays** randomly / sector-wise to mimic direct sunlight.
   * Test on 20+ randomized dense boulder fields (`0.55–0.80 m` gaps, dead-end U-pockets, obstacles beside both rear bucket corners) and assert: `0` footprint contacts, `0` sequences with $> 3$ direction flips in `10 s`, and escape time $< 15\text{ s}$ per pocket.

---

### 5. ROS 2 Jazzy Packages & Repos Worth Reusing vs. Writing Custom

* **[nav2_collision_monitor](https://github.com/ros-navigation/navigation2/tree/main/nav2_collision_monitor) ([Jazzy Docs](https://docs.nav2.org/jazzy/tutorials/general_tutorials/using_collision_monitor/using_collision_monitor.html)) — REUSE:** Lightweight standalone C++ safety node included in Jazzy (`ros-jazzy-nav2-collision-monitor`). Reads `/scan` directly (no costmap or odom required for basic stop/slow polygons!) and enforces an exact asymmetric rectangular `stop` polygon around your `0.83 x 0.46 m` body as a hardware-independent emergency brake.
* **[nav2_smac_planner](https://github.com/ros-navigation/navigation2/tree/main/nav2_smac_planner) (`SmacPlannerLattice` + `control_set_generator.py`) — REFERENCE / LATER REUSE:** Its C++ SE(2) precomputed footprint collision checker and lattice generator are gold-standard references for your exact asymmetric rectangle. However, running full `nav2_planner` + `nav2_costmap_2d` right now requires setting up a Nav2 lifecycle stack, dummy `odom -> base_link` TF, and dummy goals—more plumbing than value while you only have exploration + STM32 angle commands. Keep it for Phase 2 (when you add target-reaching + SLAM/odometry).
* **[nav2_mppi_controller](https://github.com/ros-navigation/navigation2/tree/main/nav2_mppi_controller) — NOT NOW (USE IN PHASE 2):** Needs a global path, `odom` TF, and high-rate `/cmd_vel` tracking; not suited as an unguided confined-space escape planner.
* **[teb_local_planner (`ros2-master`)](https://github.com/rst-tu-dortmund/teb_local_planner) — SKIP:** Builds on Jazzy after `g2o` patches, but relies on clean `odom` + goal pose and struggles with sparse sunlit scans.
* **Third-party ND/VFH repos** ([Nav2PlannerBattle](https://github.com/rsasaki0109/Nav2PlannerBattle), [get_oa_ros](https://github.com/aykut3416/get_oa_ros), [spark-navigation](https://github.com/ptroja/spark-navigation), [obstacle-avoider-ros2](https://github.com/fatimahtanvir/obstacle-avoider-ros2)) — **REFERENCE ONLY:** None natively handle your `-0.52 m` rear-bucket sweep geometry or STM32 `turn-by-angle` + `reverse-arc` primitives.

**Practical Verdict:** Keeping your current Python ROS 2 node and adding a clean **~350–450 line Python + NumPy/SciPy module** (gyro-aligned `4 x 4 m` local grid + precomputed SE(2) swept masks + bounded A* over STM32 primitives + heading tabu), paired with `nav2_collision_monitor` as a safety layer, is **far simpler, faster to debug on bags, and much better matched to your hardware** than forcing Nav2's full odom+global-path stack onto an exploration rover without wheel encoders.
