### Why Issue B Happens

On a **0.85 × 0.48 m** skid-steer rover with **0.3 m** breadcrumbs and **10 cm** Douglas-Peucker (DP) tolerance:
1. A turn-on-the-spot + 5–30 cm forward coast creates a short **0.3 m** lateral/diagonal jog.
2. Because 0.3 m > 10 cm DP epsilon, DP preserves that jog as a real vertex.
3. On retrace, `route mode` enters a **20–75° corner curve** (`0.28 m/s`, `0.45 rad/s`), hits the next waypoint a few centimetres later (because the leg is shorter than the curve's arc/lookahead), stops to pivot **114°**, and then has leftover curve state.

---

### What Teach-and-Repeat & Field Robotics Literature Recommends

1. **Topometric / Keyframe-Based Path Representation (VT&R / VT&R3, Furgale & Barfoot)**
   - Instead of replaying every raw pose, T&R systems store **vertices** (keyframes/submaps) spaced by a minimum translation/rotation threshold and **edges** (relative transforms) between them ([ASRL VT&R](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHvBJjo3xLhP2S2jJIwGS1bEGeYKSAQPQC6n6rFybSC1dAY3O8Xtv0n7ByB2P9sT9oDcjQL4R48ZvPXq7aw1WJcfkGNZaGV4GTySBuaJNIOqSUbtUyiznbI0m3rhJoGZYSw7qaRigXcRZ3KhXEl30oUC-10NTAqyPvhyN9kxAScr2SB_LxthCTClprNKIvAXlvTS_mbwhBe), [VT&R3](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQHxVEi3etBu97nGRE2sr0xt4Y5iVVYTVswHz5OpiHyYkSjz-fidxrbCxt3Xj_57MtwJ7oCO6bnJQ223IR8ed9lvT5kJZ3kR-JSSijWoyPov4nCG)).
   - High-curvature singularities (spot turns, cusps) are explicitly separated from continuous-curvature segments so the local planner/controller does not try to curve through a pivot ([arXiv: Curvilinear VT&R3 Planning](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFkGVglCHQPkiNWhLICgXVRV5Enyobkd21mD1wHsYSjlANRKYy-NaL4LqAxEK7v8RXIwQZ_vZ0o8idMfhSqR2ZxXj-gmS4hzZvjXssqnW_zcFTMnYivKyZ2nA==)).

2. **Post-DP Micro-Segment & Cusp Cleaning (ROS Path Post-Processing)**
   - Standard practice after Ramer-Douglas-Peucker is a **two-pass geometric cleanup**: (a) **minimum segment length filter** to drop micro-segments smaller than the controller's lookahead/turning footprint, and (b) **corner merging / blending** (or `nav2_smoother` / Bezier blending) so two close vertices don't trigger back-to-back turns ([ROS RDP Post-Processing](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGjb5wtU0MmEgHgkesnNiMIEl56dHdmiKIKn1O7rkDqTww1uz650D2Q0-6RlWJ9pGbHWqCHSZuRHQ1OnR9bCJCYZiX3XwjjLTt_An0eUKMQnLe6J-d1q3p9J_iC2MSq68VIrwnMW2re)).

3. **Lateral-Error (Crosstrack) Correction on Skid-Steer T&R**
   - Skid-steer rovers on loose/slippery terrain experience lateral slip ("crabbing") during turns, so pure waypoint-to-waypoint heading hold accumulates crosstrack drift ([MDPI Skid-Steer T&R](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQG-fAAEqUqe8tUV7KdTQ_uPy3NBspwhBXkIt7K5bDLZSySF9CxO9_mMtzeTC5jfw9fitHN81blEbaYb4NWXFX4fk8y17Tv3G6YtYpMoXbLeEXzs36j8yD45FPRTh_o=), [OpenReview Skid-Steer T&R](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQGgRKjdiPsB5C7DEY3iBwbckU01rzJqwhO3BewdcWz6xdbJrDbjR64lS-Uc9H-FXJZfzPQA-BCD9qk6Ycq7BUCit6yDzRHsGDgosn8REqh_P27fHCtaahgjlRq-12LkbU_RcfwE3Aw75b0tHiDF)).
   - However, aggressive crosstrack PID causes **chattering** on skid-steer ([PoliTo Skid-Steer Control](https://vertexaisearch.cloud.google.com/grounding-api-redirect/AUZIYQFLJrA7i79gmOyOQ32EQKxdxkNbbJeW7RFhPLhYJ40LkpqYxBMXLRUun32Z4x9JYZYsqhCoXK6IVNWMwGrZ1Qw6m6xXsDrHizyAa9yhP1425vikEBUQ0_9gxgvZyqX_E8b3ypft1JjzZw==)). Using a **lookahead / carrot-point** (pure-pursuit style) or **bounded crosstrack-to-heading bias** avoids chattering while keeping the rover on the taught corridor.

---

### Concrete Post-Processing Recipe (for Your Pipeline)

Apply these steps **in order** between `DP (10 cm)` and `reverse` (or right after `reverse`):

1. **Suppress Turn-on-the-Spot & Coast Artefacts at Record Time (Optional but High-Value)**
   - Do not drop a breadcrumb while `turn_on_spot` is active or for **0.4 m** (or **1.0 s**) after a spot-turn finishes. That prevents the 5–30 cm post-turn coast from ever entering the breadcrumb list.

2. **Minimum Segment Length Filter (`L_min = 0.65 m`)**
   - Your rover is **0.85 m** long, and your corner curve (`0.28 m/s`, `0.45 rad/s`) has a turning radius of $R = v/\omega = 0.28 / 0.45 \approx 0.62\text{ m}$.
   - Any leg shorter than **0.65 m** (≈ 0.75 × rover length, ≈ 1 × corner radius) cannot be curved cleanly.
   - **Rule:** Walk the DP-simplified list. If `dist(P[i], P[i+1]) < 0.65 m`, drop `P[i+1]` (unless `P[i+1]` is the final goal, in which case drop `P[i]` instead).

3. **Merge Close Corners (`D_merge = 0.85 m`, `θ_total`)**
   - If two consecutive vertices `P[i]` and `P[i+1]` are `< 0.85 m` apart (1 × rover length), merge them into their midpoint `M = 0.5 * (P[i] + P[i+1])` (or keep the one with the larger turn angle) so the rover executes **one** clean turn instead of two back-to-back turns.

4. **Curvature / Corner-Curve Guard at Execution Time**
   - Even after cleaning, **never** start a `20–75°` corner curve if the incoming or outgoing leg is `< 0.90 m` (1.45 × turning radius), or if `dist_to_waypoint < 0.45 m`. Fall back to `stop + turn_on_spot` for short legs, and **always** clear any active corner-curve state immediately upon waypoint arrival.

5. **Lateral-Error (Crosstrack) Correction: Use a Bounded Carrot, Not Raw Crosstrack PID**
   - **Recommendation:** **Yes**, add light lateral-error correction, **not** by commanding small yaw rates (which your STM32 tracks poorly below `0.3 rad/s`), but by shifting the target heading toward a **carrot point** `0.8–1.0 m` ahead on the current leg `P[i] -> P[i+1]`.
   - Keep your existing `> 4°` deadband and `0.35 rad/s` heading-correction pulses. Because the carrot is `0.8–1.0 m` ahead on the leg, any lateral drift (e.g., from sand slip or an obstacle detour) naturallyaims the rover back onto the taught line without chattering or violating your `0.3 rad/s` minimum yaw-rate floor.
