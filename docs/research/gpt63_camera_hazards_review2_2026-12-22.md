Assuming `camera:=true`, AUTO, angle turns, escape enabled, and no route. Static review, most severe first.

1. **Escape ignores newly detected hazards mid-move.** `forward_avoid.py:382–390,556–558`  
   Escape starts a 0.5 m forward move. The next camera frame detects a crater 0.2 m beyond the bumper. The grid updates, but `_escape()` continues the original command until distance or timeout. A valid hazard frame leaves `cam_block=False`.  
   **Fix:** Recheck the remaining swept move against the updated grid every scan. Brake and discard the move and queued plan on conflict.

2. **Lidar rays erase camera hazards from the escape grid.** `forward_avoid.py:556`, `escape.py:63–74`  
   Lidar sees a wall beyond a camera-detected crater. Multiple free-space samples cross the crater cell. Two misses subtract 0.30 from a single 0.60 hit, leaving 0.30, below the 0.40 occupancy threshold. Escape can plan through it.  
   **Fix:** Ray-clear lidar alone, then force current camera cells occupied after clearing.

3. **Avoidance pivots begin while still travelling.** `forward_avoid.py:333–338,402–407,697–708`  
   A hazard triggers an angle turn while driving. Both ordinary avoidance and escape publish the turn immediately. The rover coasts into the hazard during a pivot checked from its earlier position. Previous runs already recorded 34 cm of coast.  
   **Fix:** Publish zero and require `_still(now)` before either turn. Recheck clearance after stopping.

4. **Fresh camera status can authorize driving with missing hazard data.** `camera_hazards.py:240–243`, `forward_avoid.py:207–235`  
   Hazard messages stop arriving while status continues. The last received array was empty. `_camera_ok()` stays true indefinitely despite subsequent detections.  
   **Fix:** Publish status and points together, or require matching frame sequence numbers and freshness before driving.

5. **Sand stall can produce repeated escape turns instead of forward progress.** `forward_avoid.py:757–773`, `speed_plan.py:55–70`, `escape.py:351–365`  
   The camera cap is **127 µs**, above `min_us=110` but below startup's 178 µs. If sand requires more than 127 µs, the first boost triggers escape before being transmitted. Escape marks the clear heading forbidden and turns. The same stall repeats after exit.  
   **Fix:** Establish a working sand startup effort within the speed limit. Suppress heading-based escape for a clear-corridor traction stall and use a bounded startup retry.

6. **Steering drops below the configured movement threshold.** `forward_avoid.py:180,324–325`, `forward_avoid.yaml:15,27,77`  
   Near the stop boundary, 110 µs × 0.7 becomes 77 µs. If the bridge permits that offset, the rover can stall and its own pulse estimator reports zero travel, triggering escape after two seconds.  
   **Fix:** Apply the 110 µs minimum after steering scaling, before the camera cap.