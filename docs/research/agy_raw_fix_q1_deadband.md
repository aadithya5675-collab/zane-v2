Mature robotics stacks solve this by separating **safety scaling** (in ROS/Nav2) from **actuator deadband compensation** (at the motor/ESC output stage), so a safety slowdown never accidentally commands a sub-deadband pulse.

---

### 1. How Mature Systems Handle Deadband After Safety Slowdown

* **Nav2 `collision_monitor` (ROS 2 Jazzy)** ([Nav2 Collision Monitor Docs](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html)):
  * **`FootprintApproach` (`action_type: "approach"`)**: Projects the robot's footprint forward along its current velocity vector for `time_before_collision` seconds at `simulation_time_step` resolution (default `0.1` s), requiring `min_points` inside the projected footprint. It **scales velocity down proportionally** to time-to-collision. Because it is multiplicative, an already-slow planner command (e.g., `0.07` or `0.22 m/s`) gets scaled below your `80 us` wheel deadband.
  * **`Slowdown` (`action_type: "slowdown"`)**: Uses a fixed polygon (`points`) and multiplies incoming `cmd_vel` by `slowdown_ratio` (e.g., `0.3`–`0.5`) when `min_points` are inside. Still multiplicative, so it has the same sub-deadband risk if the planner is already slow.
  * **`Limit` (`action_type: "limit"`)**: Caps velocity to `linear_limit` / `angular_limit` instead of multiplying. It will never push a slow command lower than the limit itself.
* **Nav2 `velocity_smoother`** ([Nav2 Velocity Smoother Docs](https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html)):
  * Uses `deadband_velocity: [vx, vy, vtheta]` (e.g., `[0.05, 0.0, 0.05]`). However, `deadband_velocity` **zeros out** commands below the threshold to prevent motor stall/wear—it does *not* boost them. Putting it after `collision_monitor` would turn your `0.07 m/s` creep into `0.0 m/s` (still triggering your "not moving" escape).
* **ArduPilot Rover** ([ArduPilot Rover Parameters](https://ardupilot.org/rover/docs/parameters.html)):
  * Uses **`MOT_THR_MIN`** (0–20%) at the **low-level motor/ESC output stage** to map any non-zero throttle request above `0%` to at least `MOT_THR_MIN` (the exact pulse where the wheels start turning), while higher-level speed controllers (`CRUISE_SPEED`, `ATC_SPEED_*`) operate in physical units above that.
* **Commercial AMRs**:
  * Keep the safety layer (`collision_monitor` / safety PLC) strictly as a **monotonically non-increasing** limiter or **stop/pass** gate, and handle deadband **in the drive/firmware** by mapping any non-zero wheel command `|u| > 0` to `[u_deadband + margin, u_max]`.

---

### 2. Safest Minimal Fix for Your Pipeline (`planner -> collision_monitor -> STM32`)

#### A. Deadband Floor in the STM32 (or ROS-to-STM32 Bridge)
Apply a **non-zero minimum pulse floor** *after* `collision_monitor`, right before driving the ESCs:
* **Rule**:
  * If `cmd_vel` is **exact zero** (`v == 0` and `w == 0`, e.g., `collision_monitor` stop): output **`0 us`** offset.
  * If a wheel's commanded pulse offset `|u| > 0` (non-zero motion requested): clamp its magnitude up to **`95–105 us`** (just above the `80 us` stall threshold on loose sand, and just below your `110 us` planner minimum):
    ```text
    if |u| > 0 and |u| < 95 us:
        u = sign(u) * 95 us
    ```
* **Why this works**: `collision_monitor` can still slow the rover down from `178–230 us` to `95 us` (~`0.18–0.20 m/s`), and can still hard-stop it (`0 us`), but it can never command a `27–60 us` stall.

#### B. `collision_monitor` Tuning (Nav2 Jazzy)
To prevent `FootprintApproach` from over-reacting when passing boxes `4 cm` off the side:
* **`FootprintApproach`**:
  * `min_points`: `4` (prevents single-point lidar noise from triggering).
  * `simulation_time_step`: `0.1`
  * `time_before_collision`: `0.8`–`1.0` (tighter horizon so side-grazing obstacles don't trigger early slowdowns).
* **Alternative to `FootprintApproach` if side-grazing persists**:
  * Replace `FootprintApproach` with a forward-only **`Slowdown`** or **`Limit`** polygon (`points` covering `0.0` to `0.6 m` ahead of the bumper, width = rover width) with `action_type: "limit"`, `linear_limit: 0.22` (`~110 us`), `min_points: 4`.

---

### 3. Risks & Mitigations

* **Slightly higher minimum speed near obstacles**: Flooring non-zero commands to `95–105 us` means that when `collision_monitor` requests `0.05 m/s`, the rover will actually move at `~0.18–0.20 m/s`.
  * *Mitigation*: Ensure your `collision_monitor` **Stop** polygon (or `FootprintApproach` zero-velocity trigger) is still active so `v == 0` outputs `0 us` immediately.
* **Loose sand variance**: `80 us` is the no-load/flat deadband; under load or turning in loose sand, `95–105 us` is safer than `85 us` to reliably break static friction.
