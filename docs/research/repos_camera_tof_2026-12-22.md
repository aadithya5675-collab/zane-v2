# Repo survey for the camera's two jobs (small obstacles; craters with a ToF), 2026-12-22

The operator's list of ~35 repos, source read by three Sonnet agents, nothing run. Marked J = judgement, not read in code.

**Reuse:** `adityakamath/tof_imager_ros` (Apache-2.0, VL53L5CX node) with the Abstract-Horizon library, after two fixes: it switches target
status off (`tof_imager_publisher.py:152`), and the library reads the signed distance as unsigned (`vl53l5cx.py:1004`: a negative value
becomes ~16 m = a false crater). From Nav2's costmap: clearing what is seen free (built as `cam_detect.forget_flat`).
**Nothing else:** no crater detector works at our 10-20 deg view (all trained on overhead orbital images or elevation maps; the
"trained yolo11n.pt" is the stock COCO model). `gmathy2104/pi-camera-service` is a 404. No camera or depth repo beats what we run.

**ToF facts (datasheets):** VL53L0X one zone, 25 deg, ~0.5 m on grey when overcast. VL53L5CX 45x45 deg, 8x8 zones, ~0.65-0.8 m on grey
at 5 klx; direct sun not characterised for either. Accept only valid status (L5CX: 5).
**Mount (J):** 0.20-0.24 m high at the front edge, 40 deg down, looks ~0.2-0.6 m ahead. 2x VL53L5CX at y = +-12 cm, or 3x VL53L0X.
**Fusion (J, not built):** camera crater = suspect in the odom frame (`/camera/craters`). ToF ground over its whole area deletes it, a hole
(> 5 cm below the flat-ground range, 2+ zones, 2 of 3 frames) confirms it and stops the rover, also without any camera suspicion.
A raw ToF Range must not go into nav2_collision_monitor: it marks near returns as obstacles and ignores missing floor.

**Tried and rejected tonight:** sky crop (ground scale lost), 336x182 (22 extra detections, 0/19 room frames), ncnn fp16 (1008 ms), half-size
output head, indoor checkpoint (42/54 yard obstacles), INTER_AREA / cubic resize (no difference).
