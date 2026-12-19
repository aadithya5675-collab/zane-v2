Below are verified ROS 2 **Jazzy** parameters, source-backed behaviors, mathematical formulations, and concrete recommended values for your skid-steer rover ($x \in [-0.52, +0.31]\text{ m}$, $y \in [-0.23, +0.23]\text{ m}$ in `base_link`; cruise $0.35\text{–}0.45\text{ m/s}$; pivot $\sim 80^\circ/\text{s} \approx 1.40\text{ rad/s}$; RPLIDAR A2M8 at $13\text{ Hz}$; `/stm/yaw` at $10\text{ Hz}$; no reliable `odom` TF).

---

### 1. `nav2_collision_monitor` on ROS 2 Jazzy (Last-Resort Brake)

#### Apt packages
```bash
sudo apt install ros-jazzy-nav2-collision-monitor ros-jazzy-nav2-lifecycle-manager
```
(Add `ros-jazzy-laser-filters` for Section 4.)

#### Exact Jazzy YAML (`collision_monitor_params.yaml`)
Key Jazzy-specific changes vs. Humble ([Nav2 Iron-to-Jazzy Migration](https://docs.nav2.org/migration_guides/iron_to_jazzy/iron_to_jazzy.html), [Collision Monitor Docs](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html), [`collision_monitor_params.yaml`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/params/collision_monitor_params.yaml)):
- **`points` is a string** `"[[x1, y1], ...]"` in Jazzy (not a `vector<double>`).
- **`min_points`** (default `4`) replaced deprecated `max_points` ($\text{min\_points} = \text{max\_points} + 1$).
- **`enable_stamped_cmd_vel`** defaults to `false` in Jazzy (`geometry_msgs/msg/Twist`, matching your planner/bridge; note Rolling/newer defaults changed to `true`).
- **`cmd_vel_in_topic`** default changed from `"cmd_vel_raw"` to `"cmd_vel_smoothed"` in Jazzy (set explicitly to match your planner output).

```yaml
collision_monitor:
  ros__parameters:
    enabled: true
    base_frame_id: "base_link"
    odom_frame_id: "odom"                 # Declared param; unused at runtime when base_shift_correction=false
    cmd_vel_in_topic: "/cmd_vel_planner"  # Planner Twist output
    cmd_vel_out_topic: "/cmd_vel"         # Consumed by STM32 bridge
    state_topic: "collision_monitor_state"
    transform_tolerance: 0.2
    source_timeout: 0.5                   # ~6.5 missed 13 Hz scans triggers fail-safe stop
    base_shift_correction: false          # CRITICAL when no odom->base_link TF exists
    stop_pub_timeout: 2.0                 # Keeps publishing 0 Twist for 2 s after STOP before going silent
    enable_stamped_cmd_vel: false         # Twist (not TwistStamped) on Jazzy

    # Recommended: STOP-only as last-resort brake (see Section 5 to avoid fighting planner ramp)
    polygons: ["PolygonStop"]

    PolygonStop:
      type: "polygon"
      points: "[[0.45, 0.28], [0.45, -0.28], [-0.55, -0.28], [-0.55, 0.28]]"
      action_type: "stop"                 # "stop" | "slowdown" | "limit" | "approach"
      min_points: 3                       # Rejects 1-2 stray points; catches posts/legs
      visualize: true                     # Set false headless on Pi 5 once tuned
      polygon_pub_topic: "polygon_stop"
      enabled: true

    # --- Optional syntax reference for other action_types (NOT recommended alongside planner ramp) ---
    # PolygonSlow:
    #   type: "polygon"
    #   points: "[[0.75, 0.32], [0.75, -0.32], [-0.55, -0.32], [-0.55, 0.32]]"
    #   action_type: "slowdown"
    #   min_points: 3
    #   slowdown_ratio: 0.4
    #   visualize: false
    #   polygon_pub_topic: "polygon_slowdown"
    #   enabled: false
    #
    # PolygonApproach:
    #   type: "polygon"
    #   points: "[[0.38, 0.28], [0.38, -0.28], [-0.55, -0.28], [-0.55, 0.28]]"
    #   action_type: "approach"
    #   time_before_collision: 1.2
    #   simulation_time_step: 0.1
    #   min_points: 3
    #   visualize: false
    #   polygon_pub_topic: "polygon_approach"
    #   enabled: false

    observation_sources: ["scan"]
    scan:
      type: "scan"                        # Valid: "scan", "pointcloud", "range", "polygon"
      topic: "/scan_filtered"
      enabled: true
```

#### Launching with `nav2_lifecycle_manager`
`collision_monitor` is a lifecycle node and stays `unconfigured` unless activated by `nav2_lifecycle_manager` ([Lifecycle Manager Docs](https://docs.nav2.org/configuration/packages/configuring-lifecycle-manager.html), [`collision_monitor_node.launch.py`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/launch/collision_monitor_node.launch.py)):

```python
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=['/path/to/collision_monitor_params.yaml'],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision_monitor',
            output='screen',
            parameters=[{
                'autostart': True,
                'bond_timeout': 4.0,          # Default 4.0 s; 0.0 disables bond checking
                'node_names': ['collision_monitor'],
            }],
        ),
    ])
```

#### Does it need `odom -> base_link` TF when `base_shift_correction: false`?
**No.** In [`source.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/src/source.cpp) (`Source::getTransform`), `odom_frame_id_` is only passed to the time-interpolated `nav2_util::getTransform(source_frame, data_stamp, base_frame, curr_time, odom_frame_id_, ...)` call when `base_shift_correction_` is `true`. When `base_shift_correction: false`, it performs a direct 2-frame lookup from `laser` (`data_header.frame_id`) to `base_link` (`base_frame_id_`), which is satisfied solely by your static TF.
- **Spatial lag error without `base_shift_correction`:** With $13\text{ Hz}$ scans ($77\text{ ms}$) + processing latency ($\sim 0.10\text{–}0.15\text{ s}$ total), the rover advances $\sim 0.05\text{ m}$ at $0.35\text{ m/s}$ or rotates $\sim 8^\circ\text{–}12^\circ$ during an $80^\circ/\text{s}$ pivot between scan capture and evaluation—absorbed by the polygon padding below.

#### Pure rotation inside `stop` polygon & deadlock risk
**Yes, it zeroes angular velocity too.** In [`collision_monitor_node.cpp`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_collision_monitor/src/collision_monitor_node.cpp) (`processStopSlowdownLimit`), when `points_inside >= min_points` for `action_type: "stop"`, it sets:
```cpp
robot_action.action_type = STOP;
robot_action.req_vel.x = 0.0;
robot_action.req_vel.y = 0.0;
robot_action.req_vel.tw = 0.0;
```
It does **not** exempt `linear.x == 0, angular.z != 0` commands. For a rover that **never reverses**, if an obstacle enters `PolygonStop`, **all pivots are blocked**, creating a permanent deadlock unless the obstacle moves away.

#### Recommended `PolygonStop` padding for `[-0.52..+0.31] x [+-0.23]`
- **Recommended `points`: `"[[0.45, 0.28], [0.45, -0.28], [-0.55, -0.28], [-0.55, 0.28]]"`**:
  - **Front (`+0.45 m`, $+0.14\text{ m}$ pad):** Covers $0.35\text{–}0.45\text{ m/s} \times 0.20\text{ s}$ latency ($0.07\text{–}0.09\text{ m}$) + braking ($\sim 0.05\text{ m}$), while remaining **well inside** the planner's $0.35\text{ m}$-ahead-of-bumper ($x = +0.66\text{ m}$) pivot threshold so normal turns don't trigger `STOP`.
  - **Sides (`±0.28 m`, $+0.05\text{ m}$ pad):** Tight lateral margin avoids freezing pivots near parallel walls/corridors.
  - **Rear (`-0.55 m`, $+0.03\text{ m}$ pad):** Minimal rear pad since the rover never reverses (only covers chassis rear + A2M8 noise; note the rear corners at $(-0.52, \pm 0.23)$ sweep radius $\sqrt{0.52^2 + 0.23^2} = 0.57\text{ m}$ during a pivot, which the planner's arc check—not `PolygonStop`—should guard).

---

### 2. Vectorised Arc-Sweep Collision Check (`numpy`)

#### Footprint & margin
Add safety margin $m = 0.07\text{ m}$ (absorbs $13\text{ Hz}$ scan age $\sim 0.03\text{ m}$, A2M8 range noise $\pm 0.02\text{ m}$, and skid-steer lateral slip):
$$x_{\min} = -0.59\text{ m},\quad x_{\max} = +0.38\text{ m},\quad y_{\min} = -0.30\text{ m},\quad y_{\max} = +0.30\text{ m}$$
Worst-case corner radius from `base_link`: $r_{\text{corner}} = \sqrt{0.59^2 + 0.30^2} = 0.662\text{ m}$.

#### Choosing $T$ and $\Delta t$
- **Horizon $T = 1.5\text{ s}$:** At $0.35\text{ m/s}$, sweeps $0.525\text{ m}$ ahead of the padded front ($x \le 0.905\text{ m}$) and $\sim 120^\circ$ at $80^\circ/\text{s}$—enough to catch rear-corner swings without excessive dead-reckoned uncertainty.
- **Step $\Delta t = 0.05\text{ s}$ ($K = 30$ steps):** Prevents tunneling past thin obstacles:
  - Linear step at $0.45\text{ m/s}$: $0.45 \times 0.05 = 0.0225\text{ m}$.
  - Rear-corner sweep step at $80^\circ/\text{s}$ ($1.40\text{ rad/s}$): $0.57 \times 1.40 \times 0.05 = 0.040\text{ m}$.

#### Vectorised NumPy formulation (batched over $M$ candidates, $K$ steps, $N$ points)
Transform the obstacle points $\mathbf{P} \in \mathbb{R}^{N \times 2}$ into the robot's local frame at each future pose $(x_k, y_k, \theta_k)$ so collision reduces to an axis-aligned bounding-box test:

```python
import numpy as np

X_MIN, X_MAX = -0.59, 0.38
Y_MIN, Y_MAX = -0.30, 0.30
R_CORNER = 0.662

def check_arcs_batch(pts_xy: np.ndarray, v_arr: np.ndarray, w_arr: np.ndarray,
                     T: float = 1.5, dt: float = 0.05):
    """
    pts_xy: (N, 2) float32/64 points in base_link
    v_arr, w_arr: (M,) candidate linear (m/s) and angular (rad/s) velocities
    Returns: collides (M,) bool, t_first_col (M,) float (np.inf if clear)
    """
    M = len(v_arr)
    if pts_xy.shape[0] == 0:
        return np.zeros(M, dtype=bool), np.full(M, np.inf)

    # 1. Exact SE(2) arc rollout: shapes (M, K)
    t = np.arange(0.0, T + 1e-9, dt)          # include t=0 to verify current clearance
    K = len(t)
    v = v_arr[:, None]                        # (M, 1)
    w = w_arr[:, None]                        # (M, 1)
    theta = w * t[None, :]                    # (M, K)

    small_w = np.abs(w) < 1e-4
    w_safe = np.where(small_w, 1.0, w)
    xk = np.where(small_w, v * t[None, :], (v / w_safe) * np.sin(theta))
    yk = np.where(small_w, 0.0,            (v / w_safe) * (1.0 - np.cos(theta)))

    # 2. Bounding-circle cull on pts_xy before (M, K, N) broadcast
    max_reach = np.max(np.hypot(xk, yk)) + R_CORNER
    mask = (pts_xy[:, 0]**2 + pts_xy[:, 1]**2) <= max_reach**2
    pts = pts_xy[mask]
    if pts.shape[0] == 0:
        return np.zeros(M, dtype=bool), np.full(M, np.inf)

    # 3. Inverse SE(2) transform into future robot frames: shapes (M, K, N)
    ck = np.cos(theta)[:, :, None]
    sk = np.sin(theta)[:, :, None]
    dx = pts[None, None, :, 0] - xk[:, :, None]
    dy = pts[None, None, :, 1] - yk[:, :, None]

    u =  ck * dx + sk * dy
    v_loc = -sk * dx + ck * dy

    hit_step = (
        (u >= X_MIN) & (u <= X_MAX) & (v_loc >= Y_MIN) & (v_loc <= Y_MAX)
    ).any(axis=2)                             # (M, K)

    collides = hit_step.any(axis=1)           # (M,)
    first_idx = np.argmax(hit_step, axis=1)
    t_first = np.where(collides, t[first_idx], np.inf)
    return collides, t_first
```
With $M \approx 15$, $K = 31$, and bounding-circle culling ($N \approx 80\text{–}150$ points within $\sim 1.2\text{ m}$), this evaluates $< 70{,}000$ elements ($\ll 0.5\text{ ms}$ on a Raspberry Pi 5).

#### Picking a reduced $\omega$ (or safe fallback) when the arc collides
Note that reducing $|\omega|$ only helps if the collision is caused by turning *into* an inner obstacle or swinging the $-0.52\text{ m}$ rear *outward* into a side wall; if an obstacle is dead ahead, $\omega = 0$ still collides. Use `check_arcs_batch` in one vectorized pass over an ordered candidate list:
1. **Reduced-$|\omega|$ sweep at current $v$:** $\omega = \alpha\,\omega_{\text{des}}$ with $\alpha \in [1.0, 0.75, 0.5, 0.25, 0.0]$ (plus optionally $\alpha \in [1.25, 1.5]$ clamped to $\pm 1.40\text{ rad/s}$ if turning sharper clears a front-corner graze).
2. **Half-speed sweep ($v' = 0.5\,v$, or $v_{\min} = 0.12\text{ m/s}$):** Same $\alpha$ multipliers (reduces swept path length and tightens turning radius $R = v'/\omega$).
3. **Pure pivot fallback ($v = 0$):** $(0, \pm \omega_{\text{pivot}})$ at e.g. $0.7\text{–}1.2\text{ rad/s}$—check the **full** $T_{\text{pivot}} = 1.0\text{ s}$ arc because the $-0.52\text{ m}$ rear corner swings out to $0.57\text{ m}$!
4. Pick the first collision-free candidate closest to $\omega_{\text{des}}$ (prioritizing forward motion over pivot); if none are clear over $T$, pick the pure pivot (or stop `(0, 0)`) with maximum `t_first_col`.

---

### 3. Short-Term Obstacle Memory Without Odometry

#### Propagation in `base_link`
Track `pts` as `(M, 2)` in `base_link` alongside `stamps` `(M,)` in seconds. Maintain a small ring buffer of `(t_msg, unwrapped_yaw)` from `/stm/yaw` ($10\text{ Hz}$).

1. **Yaw delta (wrapped):** Linearly interpolate unwrapped yaw to the current scan timestamp $t_n$ (or use latest sample if latency-compensated). Always compute wrapped delta:
   $$\Delta\psi = \operatorname{atan2}\bigl(\sin(\psi_n - \psi_{n-1}),\; \cos(\psi_n - \psi_{n-1})\bigr)$$
2. **Forward displacement $\Delta s$:** Subscribe to **`/cmd_vel` (post-Collision-Monitor output)**—not the raw planner command—so `collision_monitor` holds don't hallucinate motion:
   $$\Delta s = \begin{cases} k_v \cdot v_{\text{cmd\_out}} \cdot \Delta t & \text{if } v_{\text{cmd\_out}} > v_{\text{deadband}}\;(\approx 0.05\text{ m/s}) \\ 0 & \text{otherwise (e.g. pivots)} \end{cases}$$
   where $k_v$ is calibrated $\text{(m/s)} / \text{unit\_cmd}$ ($\approx 1.0$ if `cmd_vel` is already in m/s, tuned on grass/gravel for skid-steer slip).
3. **Midpoint rigid-body inverse transform:**
   $$\Delta x_r = \Delta s \cos(\tfrac{\Delta\psi}{2}), \qquad \Delta y_r = \Delta s \sin(\tfrac{\Delta\psi}{2})$$
   $$x' = (x - \Delta x_r)\cos(\Delta\psi) + (y - \Delta y_r)\sin(\Delta\psi)$$
   $$y' = -(x - \Delta x_r)\sin(\Delta\psi) + (y - \Delta y_r)\cos(\Delta\psi)$$

#### Age-out, cap count, clearing rules, and merging
- **Age-out:** **`max_age = 2.5 s`** (range $2.0\text{–}3.0\text{ s}$). Without odom, dead-reckoned drift accumulates $\sim 10\text{–}20\%$ of travel; $2.5\text{ s}$ at $0.35\text{ m/s}$ is $\sim 0.88\text{ m}$ of travel (long enough to keep blind-spot/rear-corner awareness, short enough to bound drift). Also drop points beyond $r > 2.5\text{ m}$ in `base_link`.
- **Cap count & voxel deduplication:** Snap propagated points onto a **$0.05\text{ m}$ grid** (keeping the newest timestamp per occupied cell) and cap at **`max_points = 400`** (evict oldest first).
- **Clearing rule (ray-consistent free-space clearing):**
  1. Transform surviving memory points from `base_link` $\to$ **`laser`** frame using the static TF (crucial: bearings/ranges must be evaluated from the LiDAR origin, not `base_link`).
  2. Compute polar $(r_{\text{mem}}, \phi_{\text{mem}})$ and map $\phi_{\text{mem}}$ to live scan ray indices within a $\pm 2^\circ$ angular cone (`±2` to `±3` beams on A2M8).
  3. **Clear** a memory point **only if** the live scan has **valid, finite** returns (`range_min <= r_live <= range_max`, not `NaN`/`inf`/`0.0`) along that cone that are **farther** than the stored point:
     $$r_{\text{live}} > r_{\text{mem}} + \delta_{\text{clear}}, \qquad \delta_{\text{clear}} = 0.15\text{ m}$$
  - **Do NOT clear** on `inf` / `NaN` / `0.0` (A2M8 drops returns on dark surfaces/sunlight) and **do NOT clear** points occluded behind a closer live obstacle ($r_{\text{live}} < r_{\text{mem}} - \delta_{\text{clear}}$) or inside `range_min` ($0.15\text{ m}$).
- **Merging with live scan:** Transform valid finite live `/scan_filtered` points into `base_link` (`age = 0`), concatenate `live_pts` + `surviving_mem_pts` for the planner's arc check and speed ramp, and insert downsampled (`0.05 m` grid, $r \le 2.5\text{ m}$) live points into memory for the next cycle.

#### Numerical pitfalls
1. **Yaw wraparound ($\pm\pi$ / $0\text{–}2\pi$):** Never subtract or linearly interpolate raw wrapped angles across $\pm\pi$; always unwrap consecutive `/stm/yaw` samples before interpolating and use `atan2(sin, cos)` for $\Delta\psi$.
2. **10 Hz `/stm/yaw` vs 13 Hz `/scan` skew & stale yaw:** Two scans can arrive between one `/stm/yaw` update, producing $\Delta\psi = 0$ then a $2\times$ jump during an $80^\circ/\text{s}$ pivot ($\sim 11^\circ$ jump $\to 0.19\text{ m}$ lateral shift at $1\text{ m}$). Interpolate unwrapped `/stm/yaw` using arrival timestamps (plus calibrated serial latency if known), and if `/stm/yaw` is stale (`age > 0.3 s`), set $\Delta\psi = 0$ and halve `max_age` (or flush memory).
3. **Pivots (`linear.x == 0`):** An $80^\circ/\text{s}$ ($1.40\text{ rad/s}$) pivot with $100\text{ ms}$ yaw lag shifts points at $1\text{ m}$ by $0.14\text{ m}$—which is why $\delta_{\text{clear}} = 0.15\text{ m}$ and the $\pm 2^\circ\text{–}3^\circ$ angular cone are needed. Ensure $\Delta s = 0$ during pivots and never propagate from pre-CM `cmd_vel`.

---

### 4. `laser_filters` Chain Without the 3-Scan Temporal Median

Removing the 3-scan temporal median eliminates $77\text{–}154\text{ ms}$ of lag and rotational smearing during $80^\circ/\text{s}$ pivots. To suppress A2M8 noise in a single scan, keep a spatial chain in `ros-jazzy-laser-filters` ([`ros-perception/laser_filters` `ros2`](https://github.com/ros-perception/laser_filters/tree/ros2)):

1. **(Optional) `LaserScanBoxFilter` / `LaserScanRangeFilter`:** Mask any chassis/mast self-hits inside `[-0.52, 0.31] x [-0.23, 0.23]` and enforce A2M8 valid range (`0.15..12.0 m`).
2. **`laser_filters/ScanShadowsFilter`:** Removes veiling / mixed-pixel edge points before speckle clustering.
3. **`laser_filters/LaserScanSpeckleFilter`:** Removes isolated single/pair flying points (dust, grass blades, sunlight glints).

#### Recommended Jazzy YAML for RPLIDAR A2M8 ($13\text{ Hz}$, $\Delta\phi \approx 0.6^\circ\text{–}1.2^\circ$)
ROS 2 `laser_filters` uses sequential map keys (`filter1`, `filter2`, ...) under `ros__parameters` ([`speckle_filter.cpp`](https://github.com/ros-perception/laser_filters/blob/ros2/src/speckle_filter.cpp), [`scan_shadows_filter.cpp`](https://github.com/ros-perception/laser_filters/blob/ros2/src/scan_shadows_filter.cpp)):

```yaml
scan_to_scan_filter_chain:
  ros__parameters:
    filter1:
      name: range_filter
      type: laser_filters/LaserScanRangeFilter
      params:
        use_message_range_limits: false
        lower_threshold: 0.15
        upper_threshold: 12.0
        lower_replacement_value: .nan
        upper_replacement_value: .inf

    filter2:
      name: shadows
      type: laser_filters/ScanShadowsFilter
      params:
        min_angle: 10.0                   # deg; flags acute/grazing incidence
        max_angle: 170.0                  # deg
        neighbors: 1                      # CRITICAL: DO NOT use 20 (for 0.25° Hokuyo); 1-2 for A2M8 (~1° step)
        window: 1                         # Adjacent beam window on each side
        remove_shadow_start_point: false  # Keeps foreground obstacle corner; drops trailing shadow points

    filter3:
      name: speckle_filter
      type: laser_filters/LaserScanSpeckleFilter
      params:
        filter_type: 1                    # 1 = RadiusOutlier (2D Euclidean), 0 = Distance (consecutive beams)
        max_range: 5.0                    # Only filter <= 5.0 m (beyond ~5 m A2M8 spacing exceeds radius)
        max_range_difference: 0.15        # Search radius (m) for filter_type=1
        filter_window: 2                  # Min neighbors within 0.15 m to keep (use 3 if grass noise is heavy)
```
*(If using `filter_type: 0` Distance mode instead of `1` RadiusOutlier: `max_range: 4.0`, `max_range_difference: 0.12`, `filter_window: 2`; `filter_type: 1` is preferred on A2M8 because 2D Euclidean radius handles grazing surfaces better and rejects 2-point same-range bursts.)*

---

### 5. Variable Speed Ramp, Avoiding Fighting, and Stuck Detection

#### Obstacle-distance speed ramp ($v_{\text{cruise}} = 0.35\text{–}0.45\text{ m/s}$, latency $\tau \approx 0.20\text{ s}$)
Physical stopping distance at $0.45\text{ m/s}$ with $\tau = 0.20\text{ s}$ latency and skid-steer deceleration $a \approx 1.0\text{ m/s}^2$:
$$d_{\text{phys}} = v\tau + \frac{v^2}{2a} = 0.45(0.20) + \frac{0.45^2}{2(1.0)} = 0.09 + 0.101 \approx 0.19\text{ m}$$

Define $d$ as forward clearance **ahead of the physical front bumper** ($x_{\text{obs}} - 0.31\text{ m}$) for merged live+memory points in the forward corridor ($|y| \le 0.30\text{ m}$) or along the planned arc:
- **$d \ge d_{\text{full}} = 1.20\text{ m}$:** Full cruise $v_{\text{cruise}} = 0.35\text{–}0.45\text{ m/s}$.
- **$d_{\text{stop}} < d < d_{\text{full}}$ ($0.35\text{–}1.20\text{ m}$):** Linear ramp clamped to a skid-steer minimum creep floor $v_{\min} = 0.12\text{ m/s}$ (avoids motor deadband/stiction stalls):
  $$v_{\text{ramp}}(d) = \max\!\left(v_{\min},\; v_{\text{cruise}} \cdot \frac{d - d_{\text{stop}}}{d_{\text{full}} - d_{\text{stop}}}\right)$$
- **$d \le d_{\text{stop}} = 0.35\text{ m}$** (i.e. $x \le +0.66\text{ m}$ in `base_link`): Command $v = 0$ and pivot in place. Add **$0.10\text{ m}$ hysteresis** (resume forward only when $d \ge 0.45\text{ m}$) so A2M8 $\pm 0.02\text{ m}$ noise doesn't chatter between forward and pivot.

#### Interplay without fighting
Keep strict non-overlapping zones and a single speed-modulation owner:
1. **Planner speed ramp ($d \in [0.35, 1.20]\text{ m}$ ahead of bumper):** Computes $v_{\text{ramp}}(d)$ first.
2. **Planner arc check ($T = 1.5\text{ s}$, margin $m = 0.07\text{ m}$):** Uses $v_{\text{ramp}}(d)$ as its upper bound and only lowers $v$ / adjusts $\omega$ / falls back to pivot if a curved path or rear-corner swing would collide.
3. **`nav2_collision_monitor` (`PolygonStop` ONLY at $x_{\text{front}} = +0.45\text{ m}$, i.e. $0.14\text{ m}$ ahead of bumper):** Leave `PolygonSlow` and `PolygonApproach` disabled in `collision_monitor`. The **$0.21\text{ m}$ buffer** between the planner's forward-stop ($0.35\text{ m}$ ahead of bumper) and `PolygonStop` ($0.14\text{ m}$ ahead of bumper) ensures `collision_monitor` never alters $v/\omega$ during normal deceleration or blocks normal pivots—it only fires on planner lag/crash or sudden dynamic intrusions.

#### Preventing stuck detection from triggering during `collision_monitor` holds
Because `collision_monitor` clamps `cmd_vel_out` to `(0, 0, 0)` while the planner is still publishing non-zero `cmd_vel_in`, a naive progress/yaw-rate stuck detector will false-trigger:
1. Enable `state_topic: "collision_monitor_state"` (`nav2_msgs/msg/CollisionMonitorState`, [`CollisionMonitorState.msg`](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/msg/CollisionMonitorState.msg): `DO_NOTHING = 0`, `STOP = 1`, `SLOWDOWN = 2`, `APPROACH = 3`).
2. In your planner/stuck-detector node, subscribe to `collision_monitor_state` and `/cmd_vel` (post-CM output).
3. **Pause/reset the stuck timer** whenever `state.action_type == CollisionMonitorState.STOP` (plus a **$0.5\text{ s}$ post-release grace window**), and only accumulate stuck time when `cmd_vel_out` is actually commanding non-zero motion (`|v_out| > 0.05` or `|w_out| > 0.15`).
4. Note `stop_pub_timeout: 2.0`: if `STOP` persists longer than $2.0\text{ s}$, `collision_monitor` stops publishing `/cmd_vel`, while `collision_monitor_state` continues reporting the active `STOP` state—so gating stuck detection on `collision_monitor_state` remains valid indefinitely.
