Based on [cam_detect.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py), [camera_hazards.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/camera_hazards.py), and [ground_align.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/ground_align.py), here is the analysis for **real dry tilled sand outdoors**:

### 1. Failure Modes on Dry Tilled Sand
- **(a) Rejecting most frames (rover stands still):**
  - `near_mad_h` (`0.025` m in [cam_detect.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py#L24)): Tilled furrows and clods easily exceed 2.5 cm MAD in the near field (`0.35–0.8` m), triggering `near ground not flat`.
  - `min_inliers` (`0.55` in [camera_hazards.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/camera_hazards.py#L64)) + `tol` (`0.08` in [ground_align.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/ground_align.py#L26)): Rough sand breaks the 8% plane-inlier tolerance, dropping inliers below 55% (`ground fit rejected`).
  - `near_ratio_ok` (`(0.80, 1.20)` in [cam_detect.py](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py#L24)): Wheel sinkage in soft sand or pitch changes shift `Z/Zg`, triggering `near ground scale wrong`.
- **(b) False rocks / craters:**
  - **False rocks:** `rock_h` (`0.045`), `rock_p90` (`0.06`), `face_dh` (`0.04`), `face_cols` (`4`) will flag 5–6 cm tilled clods/furrow crests.
  - **False craters:** `crater_h` (`0.04`), `crater_deep_h` (`0.06`) combined with `dark_rel` (`0.18`) / `dark_support` (`0.2`) will confirm shadowed sand furrows as craters.
- **(c) Missing a 10 cm rock or 45×15 cm crater:**
  - **10 cm rock:** `face_dx` (`0.08` m) and `face_rows` (`(4, 16)`) reject sloped or partially buried rocks whose face spans >8 cm in depth.
  - **45×15 cm crater:** `crater_w_m` (`(0.15, 0.85)`) puts 15 cm right on the minimum cutoff; `crater_x` (`(0.35, 1.3)`) ignores anything >1.3 m; and in overhead sun (`dark_frac < 0.2`), DAv2 depth smoothing can keep `E` below `jump_m` (`0.12` m), dropping it.

---

### 2. Ranked Tuning Table

| Rank | Parameter | Current | Symptom in JSON / Overlay | Change to Try | Why |
| :--- | :--- | :--- | :--- | :--- | :--- |
| 1 | `near_mad_h` | `0.025` | `INVALID: near ground not flat` (`mad > 2.5cm`) | `0.045`–`0.055` | Tilled sand micro-relief/furrows exceed 2.5 cm MAD. |
| 2 | `min_inliers` (`camera_hazards.py`) | `0.55` | `INVALID: ground fit rejected (inliers < 0.55)` | `0.40` (or `tol=0.12` in `ground_align.py`) | Rough sand scatters RANSAC residuals beyond 8%. |
| 3 | `near_ratio_ok` | `(0.80, 1.20)` | `INVALID: near ground scale wrong` | `(0.70, 1.30)` | Absorbs pitch/sinkage on loose sand without rejecting frames. |
| 4 | `dark_support` / `dark_rel` | `0.2` / `0.18` | Blue+yellow patches on normal furrows (`craters > 0`) | `0.35` / `0.25` | Prevents harsh sunlight shadows in shallow furrows from confirming craters. |
| 5 | `rock_h` / `rock_p90` | `0.045` / `0.06` | Red blobs on sand clods (`rocks > 0` on flat sand) | `0.06` / `0.075` | Filters 5 cm clods while still catching 10 cm rocks. |
| 6 | `face_dx` | `0.08` | Red rock candidate in overlay, but `rocks: 0` in JSON | `0.14` | Allows sloped/partially buried 10 cm rocks to pass the face check. |
| 7 | `crater_w_m` / `crater_x` | `(0.15, 0.85)` / `(0.35, 1.3)` | Blue depression in overlay, `craters: 0` in JSON | `(0.10, 0.85)` / `(0.35, 1.6)` | 15 cm width is right on the 0.15 m cutoff; extends range. |

---

### 3. Concrete Code Bugs (with Line Numbers)
1. **Missing `fy` in ray projection** — [cam_detect.py#L40](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py#L40): `b = (v - cfg['cy']) / cfg['fx']` uses `fx` instead of `fy` (safe only while `fx == fy == 982.0`).
2. **Crater jump check can read outside/above crater** — [cam_detect.py#L153-L154](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py#L153-L154): `E[near_rows[u] - 4, u] - E[min(near_rows[u] + 2, g.H - 1), u]` assumes 4 rows above the lowest pixel is inside the crater; for thin/far craters (<5 px tall), `near_rows[u] - 4` overshoots onto the far ground, making `E` ~ 0 and missing the jump.
3. **Unchecked empty `near` mask** — [cam_detect.py#L111-L115](file:///C:/Users/Aadithya/AppData/Local/Temp/claude/s/850413567619/scratchpad/camres/cam_detect.py#L111-L115): If `near_x` falls outside `g.Xg` (e.g., high pitch), `mad` defaults to `1.0` and permanently rejects every frame as `near ground not flat`.
