**Do not enable autonomous camera-assisted driving tomorrow as committed.** The main failures are in safety gating and crater handling.

### Critical

1. **`forward_avoid.py:210–216` — Invalid frames still permit driving.** `_camera_ok()` ignores `cam_state`. An explicitly rejected frame or stopped camera permits motion for up to 3 s since the last good capture. Require `cam_state == 'ok'`, stop immediately on invalid, and require two consecutive valid captures before restarting.

2. **`forward_avoid.py:552–563`, `camera_hazards.py:213–216` — No crater stop veto.** Hazard types are discarded during publication. Craters become ordinary obstacles that can trigger automatic spot turns, sweeping the rear bucket into the opening. Publish crater points separately, latch an in-path crater stop, and prohibit automatic turns pending clearance.

3. **`forward_avoid.yaml:130–132`, `forward_avoid.py:740–741` — Speed exceeds the design envelope.** At 0.25 m/s, the design's 3 s timing budget requires detection at **1.58 m** from base_link. The crater search ends at 1.53 m even geometrically. Use 0.10 m/s initially. If 0.18 m/s is the minimum controllable speed, use supervised stop-and-look increments.

4. **`forward_avoid.py:206–216,559–563` — Missing camera points or odometry fails open.** Fresh status permits driving with empty, delayed or never-received hazard data. Missing odometry silently skips the merge. Publish one stamped, sequenced status-plus-points message and require fresh current odometry before motion.

5. **`cam_detect.py:175–203` — Completely misses visually obvious craters reconstructed as flat ground.** Darkness and depth jumps are only evaluated inside already-detected depressions. Add independent compact-opening and depth-interruption checks that request an inspection stop in the driving corridor.

### High

6. **`camera_hazards.py:107–122,127–139,165` — Capture timestamp is unreliable.** `read(65536)` can wait for bytes from the next frame, adding approximately 200 ms at 5 Hz. Arrival minus 80 ms is then incorrect. Use sensor capture timestamps or `read1()` with measured latency. Verify YALIO header stamps share the camera clock domain. Reject odometry gaps and clock jumps. The supplied files cannot establish that the clocks actually match.

7. **`camera_hazards.py:207–214` — Unbounded memory and CPU growth.** One nearby point retains every same-kind point from that frame indefinitely. A stationary rover beside a crater accumulates hundreds of duplicate points per second, repeatedly serialized at 10 Hz. Use deduplicated 5 cm odometry cells, per-cell expiry and a hard capacity. Clear memory on odometry reset.

8. **`cam_detect.py:68–78,95–111` — Hazards can become their own ground reference.** Every positive finite sector counts as ground. Side strips exclude only the immediate neighbours, so a nearby wide crater contaminates its own reference and suppresses its depression. Exclude candidate extents when estimating side ground, require sufficient uncontaminated support, and invalidate unsupported rows instead of interpolating arbitrarily.

9. **`ground_align.py:27`, `cam_detect.py:24–25,128–131` — Ground acceptance is substantially weaker than designed.** Restore ≥55% inliers, near ratio 0.80–1.20, median residual ≤2.5 cm and P90 ≤5 cm. Reject nonfinite residuals explicitly. Apply these gates in the camera node without changing unrelated bench users.

10. **`camera_hazards.py:129,177–187,203–216` — Inconsistent threaded state.** Memory and validity are updated separately. The publisher can send old points with fresh validity, and an in-flight inference can overwrite camera EOF with `ok`. Commit and snapshot memory, status, capture timestamp and stream health under one lock. Catch worker exceptions and immediately invalidate.

### Other fixes

- **`camera_hazards.py:71–79`** — `cam_h` overrides detector geometry but leaves the aligner at 0.24 m. Pass matching calibration to `GroundAligner`.
- **`camera_hazards.py:28–38,157–159`; `ground_align.py:83–91`** — ONNX's two-thread limit does not constrain BLAS. Set `OPENBLAS_NUM_THREADS=1` before importing NumPy. Resize before float conversion to avoid full-resolution float allocations.
- **`cam_detect.py:153–160`** — The steep-face test samples outside the component without validating either endpoint. Require valid samples belonging to the candidate and adjacent ground.

### Coordinate and integration checks

- Pitch sign, optical-axis depth, forward projection, left-positive lateral sign and camera translation are mathematically consistent.
- Both odometry transforms and wrapped yaw interpolation are correct.
- The camera merge follows lidar world-memory processing, which avoids lidar clearing camera hazards. The diff lacks the complete control loop, so I cannot verify every motion branch uses the merged points or obeys the speed cap.

**Review scope:** Static inspection of the supplied files and commit. The synthetic tests do not exercise ROS timing, stale data, memory growth, crater vetoes or actual Pi latency.