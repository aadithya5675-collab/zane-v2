### 1. Research: Waypoint Acceptance & Switching Rules

1. **ArduPilot Rover (`WP_RADIUS` & `WP_PIVOT_ANGLE`)**
   * **Waypoint acceptance (`WP_RADIUS`):** The rover is considered to have reached a waypoint when it enters `WP_RADIUS` (or `TURN_RADIUS`, whichever is larger, for S-curves) and slows down if needed to hit that radius.
   * **Pivot vs. smooth turn (`WP_PIVOT_ANGLE`):** Crucially, ArduPilot does **not** decide to pivot based on the geometric angle between the incoming and outgoing path legs alone. At waypoint transition, it measures the **actual heading error** ($\Delta\psi = |\psi_{\text{rover}} - \psi_{\text{next\_leg}}|$). If `WP_PIVOT_ANGLE > 0` (typically `30°–60°`) and $\Delta\psi \ge \text{WP\_PIVOT\_ANGLE}$, it stops forward throttle (`0 m/s`), pivots in place at `WP_PIVOT_RATE`, and only resumes forward motion once $\Delta\psi \le 10^\circ$.
   * **Sources:** [ArduPilot Rover Pivot Turns](https://ardupilot.org/rover/docs/rover-pivot-turns.html) | [ArduPilot Rover Parameters (`WP_PIVOT_ANGLE`, `WP_RADIUS`)](https://ardupilot.org/rover/docs/parameters.html)

2. **ROS 2 Nav2 (`WaypointFollower` vs. `NavigateThroughPoses`)**
   * **`WaypointFollower`:** Sequential stop-and-go (`NavigateToPose` per point) using `SimpleGoalChecker` / `PositionGoalChecker` ($XY$ + yaw tolerance) before executing a task or advancing.
   * **`NavigateThroughPoses`:** Continuous motion; intermediate waypoints are culled by `RemovePassedGoals` (radius-based) without forcing a stop, while strict $XY$ + yaw checking is reserved for the final pose.
   * **Sources:** [Nav2 Waypoint Follower](https://docs.nav2.org/configuration/packages/configuring-waypoint-follower.html) | [Nav2 `RemovePassedGoals`](https://docs.nav2.org/behavior_trees/overview/detailed_behavior_tree_walkthrough.html)

3. **Pure Pursuit Lookahead Switching**
   * Switches target segment when distance to the current waypoint drops below a threshold **or** when the robot's orthogonal projection crosses the perpendicular line through the waypoint (preventing backward looping).
   * **Mitigating corner cutting & oscillation:** Regulated Pure Pursuit scales lookahead $L_d$ down and slows linear velocity on high-curvature turns, or clamps the lookahead point to the waypoint until cleared.
   * **Sources:** [Regulated Pure Pursuit (arXiv)](https://arxiv.org/abs/2305.20026) | [Pure Pursuit Path Tracking (MathWorks)](https://www.mathworks.com/help/robotics/ug/pure-pursuit-controller.html)

4. **Marine LOS Guidance (Fossen Circle of Acceptance)**
   * **Enclosure criterion:** Switch from $\mathbf{p}_k$ to $\mathbf{p}_{k+1}$ when $\|\mathbf{p}_k - \mathbf{p}(t)\| \le R_k$ (typically $1\text{–}3\times$ vehicle length).
   * **Along-track fallback:** If cross-track error is large (e.g., drift/detour), the vehicle may miss the circle; therefore, also switch when the along-track projection passes the perpendicular plane through $\mathbf{p}_k$.
   * **Sources:** [Fossen Marine Craft GNC / LOS Guidance](https://www.fossen.biz/)

---

### 2. Why Issue C Happened
Your current rule only checked the **leg-to-leg corner angle** ($\le 20^\circ \implies$ pass without stopping). Because `forward_avoid` had just curved the rover around obstacles, the rover arrived at the waypoint with a **49° actual heading error** relative to the next leg—even though the path legs themselves were within $20^\circ$. Passing without stopping forced a large heading correction while already close to obstacles, leading to low-speed curving (inner wheel at $27\text{–}60\text{ }\mu\text{s}$, below the $80\text{ }\mu\text{s}$ deadband) and boxing the rover in.

---

### 3. Concrete Decision Rule for Your Rover

At waypoint $W_k$ (arrived when $\|p_{\text{rover}} - W_k\| \le 0.05\text{ m}$ **or** past the perpendicular line through $W_k$):

1. **Compute both angles:**
   * $\theta_{\text{corner}} = |\text{bearing}(W_{k-1}\to W_k) - \text{bearing}(W_k\to W_{k+1})|$
   * $\Delta\psi_{\text{actual}} = |\psi_{\text{rover}} - \text{bearing}(W_k\to W_{k+1})|$
   * Use the **worst-case** angle: $\theta_{\text{eff}} = \max(\theta_{\text{corner}}, \Delta\psi_{\text{actual}})$

2. **Three-tier transition rule:**
   * **Pass without stopping ($\theta_{\text{eff}} \le 20^\circ$):** Switch immediately to $W_{k+1}$ and let the heading controller correct at $\ge 0.30\text{ rad/s}$ while cruising.
   * **Curve without stopping ($20^\circ < \theta_{\text{eff}} \le 40^\circ$, AND `forward_avoid` reports clear):** Execute your $0.28\text{ m/s}$, $0.45\text{ rad/s}$ corner curve. *(Note: $0.28\text{ m/s}$ + $0.45\text{ rad/s}$ keeps the inner wheel above the $80\text{ }\mu\text{s}$ deadband; if obstacles force speed below $0.22\text{ m/s}$, do **not** curve—fall through to Stop & Pivot).*
   * **Stop and Pivot ($\theta_{\text{eff}} > 40^\circ$, OR hold requested, OR obstacle/low-speed blocks curving):**
     1. Command `0 m/s` (stop).
     2. Trigger STM32 `turn-by-angle` to face $\text{bearing}(W_k \to W_{k+1})$ until $\Delta\psi_{\text{actual}} \le 10^\circ$ (matching ArduPilot's $10^\circ$ pivot exit hysteresis).
     3. Resume forward motion at $\ge 0.22\text{ m/s}$ ($110\text{ }\mu\text{s}$).

3. **Why $40^\circ$ for your rover:**
   * ArduPilot's typical `WP_PIVOT_ANGLE` is $30^\circ\text{–}60^\circ$. On loose sand with a $0.85 \times 0.48\text{ m}$ skid-steer chassis and an $80\text{ }\mu\text{s}$ wheel deadband, $40^\circ$ prevents the $49^\circ$ case in Issue C from trying to curve near obstacles, while still allowing smooth $20^\circ\text{–}40^\circ$ corners when the path is clear.
