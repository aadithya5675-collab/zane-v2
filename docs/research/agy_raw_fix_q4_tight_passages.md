### How Reactive Planners Handle Tight Passages Without Crawling or Stalling

1. **VFH+ (Vector Field Histogram+)**
   - **Kinematic coupling ($R_{\min}$):** VFH+ filters candidate directions using the vehicle's minimum turning radius $R_{\min} = v / \omega$ at the current speed, blocking arcs the robot cannot physically execute without clipping obstacles ([CMU VFH+](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFOtg4QJNYhzPYKeDMWTLvU-1_MbLJKsvR_7R7DJnTor6MbQTywTpVcoT6biicn9T7JtIXvIQVEDS_pxYyZQ25hvMcXR4aIRzM3M5ksMvuriYBywImMk8n4PRq1yi-FZWh5), [MathWorks `controllerVFH`](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQF04-SPJpysv6I_u6ab-7wHAso1ZRyCL3fX8DDy8r5WaRHh8jEShPz0HyEs5ezLI92iw4HzIpX56XxNbq0IyxTsgXpf6dDMjDhLxPNK9xbKP8iZZdQxjhx7IV_Vm3BR7c7NpmBB4AA1-YSJRTei9R7QmN3HbumkYUudOEZhprZcanEhn1FvKgvBvNg=)).
   - **Valley centering:** Rather than hugging one side of a gap, VFH+ selects steering directions centered in free-space "valleys" ([CMU](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFV0iaaKjQEEYZ67FCmfW7vmvEKdxl2DQULfKuLtB1ZfwFF7Kg46YmCJ-358RzuaATIkMLDapb4Yxm-urQFqSq1bTCB93dFiCDt8Pnm30XLAqhafnC77WLI2nT46S5jilJFo6ssKN2NxW75XbyLsZTZcNgaUu5AQU59-oPzCy5mJgEw3R9-mlmL28FMlyql3de8)).

2. **Follow-the-Gap (FGM)**
   - **Safety bubble / disparity extension:** Expands only the closest obstacle point by a small clearance radius rather than inflating the entire map, keeping narrow-but-passable gaps open ([StackOverflow FGM](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGxcMd6p9cYjv7uuynwUXKj-m32TR7v_7isvp48oHJNViZwDGAkc74NyzE8MaYEsqcBFpIWYWR8RqJx6-3PET9aMifxm2QwOaeqzOIgWskr71VtcGg_dd6qq8U5zapou89CsAypMDlI1k76a4RZddlPqkus3l_JBJ6AT4fNRtYqnvlWf_C9JE4kjQuhuFWqUeUZNL_wyjjxHZ80GqO4uZ9gTsUM_ymo3O1AexhaCeIt4QIeVQ==)).
   - **Speed–steering coupling:** Scales linear speed inversely with steering magnitude, or caps steering when speed is already near minimum.

3. **DWA (Dynamic Window Approach) on Skid-Steer**
   - **Curvature–deadband trap:** Because $R = v / \omega$, enforcing a positive minimum linear speed $v_{\min}$ (to stay above motor deadbands) bounds the tightest forward arc to $R_{\min} = v_{\min} / \omega_{\max}$ ([ROS DWA](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFzwwReF6jhznP1yxJBqgZqNlzgABww9-13GskRPIyL8qIN5UgZXrpBB9RTi2dwoiPQYbX3nKikxv_YIuIaSpu7nk7TjoL19ib93_E064AbFjx73V5HKlOJGWcGAg==), [Fictionlab](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQE7bPv8ibzQitChlExXZCUkLPS1CYSPKzvMGFN88QuIeCdUE_Mdb73IWHP_dZJNP3iy2PIXQkY4UHNpHTbIGt0TsphZrQxfC0xZWTEVvbT_-8RkvfsOOx10HQV6D2oaJN444nBxkPU1qq4l4mEjenPo5NUcjWf6XPIZJTVOkaP270suXhWmy7Uj8dsadhoyAJrtzt13yqkgPEVYdj_P_pNRtAFsWRXrh38FuQ==)).
   - **In-place rotation fallback:** When a forward arc requires $v$ below the deadband (so the inner wheel stalls while the outer wheel drags—worse on loose sand due to scrub), DWA transitions to an **in-place rotation** ($v = 0$) instead of crawling ([Columbia](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQF7rRFGmk6-lUXuNEmC33J282DloXz5KPk5B_Ot-9f2_aspFtryUaKlrMRaF-1_O1WRBATfAPZISCbgXVjQ0_MrFxcAfe9xgsR9RlzkNgTe0GAUZDNRwYzYThCe8ylp2u2958YWhvFop1D5CyKRrCiQsTcOBA==), [Joydeep Biswas](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGzsrw-1y_r-nHc8TJ2fGFGYt_vjhXGJYQJvk4YesP3z1xMwCyzSvTL8BVq0XheTcHFD_fhC1EcztRNk-WVKfUQHDDkQlRmEkbo-FBTgvMG1-9f-6KB-V5-i3GaLxM-52naS89Emh5qqJ8NcZgz4-7errLr)).

4. **ArduPilot BendyRuler**
   - **Tight-passage tuning:** Shrinks `OA_MARGIN_MAX` to just above half-width + a small buffer and shortens `OA_BR_LOOKAHEAD` (e.g., 2–3 m) so distant clutter does not saturate the local planner and force constant stops ([ArduPilot OA](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQEH_HaJIWQ6r96ovd5Qp8yLrYwzlDrP5q0N9e67G1tbO25Ym8Wthv7KnJfqrd9GJYDyJMl9terWjR2rJEKk95zP4wzU_CBxWQa0gCemrQ1CSFI7hEgy04MMRBLh5sOA6iey3v7mXlPUl8hCUqUA7OU=), [GitHub ArduPilot](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGDv06tl1_GcjtFWGeQkG9dr_3XK8EXM0Wq89fBwIiKspyKCNQyXW-CJHgJiAGzYh9PGloeMFKWETOb3iyD-74x5W55w9fr11o2USPciw5JWJe1IV7DOffbnxRaxjY_D88ykoBIQdjw0ZZ95FtT)).

---

### Why Issue C Happened on Your Rover
In differential/skid-steer kinematics, the inner wheel velocity is:
$$v_{\text{inner}} = v - \frac{b}{2}\omega$$
With $b = 0.48\text{ m}$ and $\omega = 0.3\text{ rad/s}$, $\frac{b}{2}\omega = 0.072\text{ m/s}$. When the variable speed planner or `collision_monitor` slowed $v$ down near obstacles, the inner wheel command dropped to `27–60 us`—**below your `80 us` wheel deadband**. The inner wheels stalled while the outer wheels pushed, turning a intended steer-zone curve into a ~5 s nearly-in-place pivot on sand.

---

### Concrete, Implementable Recommendations

#### 1. Steer Zone: Enforce an Inner-Wheel Deadband Floor (Keep `0.3 rad/s`, Raise or Gate $v$)
Because the STM32 yaw-rate PID tracks `0.3 rad/s` reliably (and tracks small rates poorly), **keep $\omega \in \{0, \pm 0.3\text{ rad/s}\}$** rather than scaling $\omega$ down to small values. Instead:
- **Define $v_{\min,\text{arc}}$:** The minimum linear speed at which the inner wheel stays $\ge 90\text{–}95\text{ us}$ while commanding $\omega = \pm 0.3\text{ rad/s}$ (in practice, ensure $v$ does not drop below your `110 us` / `0.22 m/s` floor during an active steer-zone curve).
- **Gate the curve on $v$:** If `collision_monitor` or the variable speed planner scales $v$ below $v_{\min,\text{arc}}$, **do not** command a `0.3 rad/s` curve—either hold $\omega = 0$ (if the strip ahead is clear) or escalate immediately to a stop-zone pivot.

#### 2. Stop-Zone Pivot Logic: Escalate Early Instead of Slow-Curving
- **Deadband escalation:** Whenever `forward_avoid` wants to steer ($\omega = \pm 0.3\text{ rad/s}$) but the post-`collision_monitor` linear speed would put the inner wheel $< 85\text{ us}$, immediately trigger the **stop-zone pivot** (STM32 `turn-by-angle` to the nearest clear gap).
- **Duration / angle cap:** Add a `1.5–2.0 s` timeout on continuous steer-zone curving; if the body-width strip is still blocked after `1.5–2.0 s` (or if the target gap is $> 25^\circ\text{–}30^\circ$ off heading), stop and pivot on the spot instead of grinding through sand.

#### 3. Small Clearance Margin Without Blocking Tight Gaps
- **Keep `side_margin = 0` for passability** so narrow gaps remain open.
- **Add a corridor-centering rule in the steer zone:**
  - If an obstacle is within `5–10 cm` of **one** side of the body-width strip and the **opposite** side has $> 10\text{ cm}$ clearance, apply the `0.3 rad/s` steer away from the close side.
  - If **both** sides are within `5–10 cm` (a tight passage), command $\omega = 0$ (engaging STM32 heading hold) and drive straight through at $\ge 110\text{ us}$ rather than curving into the opposite wall.
