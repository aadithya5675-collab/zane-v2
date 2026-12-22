# Design request: camera detection of LOW rocks and CRATERS on sand, Raspberry Pi 5, for a skid-steer rover (deploy tomorrow)

## Task
Design (concretely, with numbers) how the Pi should detect, from a monocular camera:
 (a) small positive obstacles the lidar cannot see: rocks ~8-27 cm tall (lidar scan plane is 27 cm above ground), and
 (b) craters (negative obstacles), up to 40-50 cm wide, depth unknown (assume 10-30 cm), in ~30 cm tilled dry sand,
and feed them into the existing lidar obstacle avoider so the rover stops/steers away in time. Output: the algorithm,
thresholds, timing/latency handling, speed policy, integration, failure modes on sand, and a motors-off test plan.
Be critical: say what monocular depth CANNOT do here and what the fallback is. Prefer the simplest thing that works.

## Rover (measured)
- Skid steer, 125 mm wheels. base_link at the lidar centre. Outline x -0.54 (bucket at back) .. +0.31 (front bumper), y +-0.24.
- Real driving speed in recent runs (lidar odometry): median 0.35 m/s, 90th pct 0.60, max 0.71 m/s. Turns on the spot
  by angle with an STM32 gyro (asked vs turned within ~3 deg). Accel/braking: stops in ~0.1-0.2 s, coasts a few cm.
- Avoider (forward_avoid / avoid.decide, rover-frame 2D points): stop zone 0.60 m past the bumper -> turn on the spot to the
  best gap; steer zone a further 0.60 m -> curve away; slows from 1.6 m down to min speed at the stop zone.
  It accepts extra points: plan is a LaserScan /scan_camera (one beam per image column, range = nearest hazard) merged
  with the lidar points ("camera may add obstacles, never remove"; per bearing nearer wins; points older than ~0.8 s dropped).
- Optional obstacle memory (points kept in the odometry frame for 10 s) exists, for the lidar.

## Camera
- Pi Camera Module 3 Wide NoIR (imx708_wide_noir, no IR-cut filter: pinkish colour in sun), on the front edge of the deck:
  x +0.23 m, height ~0.24 m, pitched ~14 deg nose DOWN (fitted on many frames: -13.7..-14.3), roll ~0.
  **Correction, same evening:** that was fitted with a depth model, never against the lidar. Real tilt in the 04:40-04:53 runs: 22.9 deg.
- Frames 1536x864 (2x2 binned crop), fx=fy=982 px at that size, cx 768, cy 452 (cy measured when the camera was level).
- Settings found: manual focus lens-position 12; shutter capped at 20 ms via tuning file (sport ramp allows 60 ms = blur);
  denoise/sharpness/AWB/HDR no effect on depth. Pipeline crop has no lens distortion issue (<2 px rms).

## Depth model (measured)
- Depth-Anything-V2-Metric-Outdoor-Small, int8 dynamic ONNX, input 448x252. Fine-tunes on our lidar labels were NOT better.
- Per-frame ground-plane alignment (RANSAC on the lower picture, inverse depth linear in image coords; modes: scale/affine
  with known pitch/auto-sky). With the known -14 deg pitch (affine mode) indoors: a chair tube at 0.66 m read 0.67 m, near
  floor within 5 %, but beyond ~1 m the floor reads progressively short (1.5 m vs 2.36 m): the model's floor is not flat in
  inverse depth (it is the model, not the camera).
- Outdoor accuracy (lidar truth, held-out runs): <1 m median err 0.08 m; 1-2 m 0.42 m (reads 20-35 % short); 2-4 m 0.82 m;
  >4 m useless. Solid objects can read up to ~28 % too far; thin objects/edges sometimes many times too far.
  Rejected ground fit on bumpy/steep terrain ~31 % of frames (then everything read ~half distance).
- Pi 5 speed (onnxruntime 1.31 CPU, 2 threads, the other 2 cores run the lidar chain; 4 threads caused a power brown-out):
  448x252: 907 ms/frame; 392x224: 640 ms; 336x182: 380 ms (OK on open floor, but ground fit failed/went wild in a cluttered
  indoor scene); 280x154: 253 ms. Static int8 quantization rejected (unsafe). DA3-Small: 1093 ms. More threads = slower.
- So: ~1 Hz at 448, ~2.5 Hz at 336, plus capture/JPEG/fit (~50 ms). Frame latency at decision time ~1-1.5 s at 448.
- Camera sees the ground from roughly 0.3-0.6 m ahead of the lens (depends on crop and pitch).

## Earlier (v1 rover, different camera mount) experience
- A YOLO11n detector (rocks/craters, 320 px, 57 ms on the Pi with OpenCV 5) trained mostly on sim + few real frames gave real
  false positives on plain concrete; never validated on sand.
- Height-above-ground test that worked outdoors for obstacles: metric height >= 4.5 cm + a steep-face test (removed mound/grass
  false positives, bricks and chair legs kept).

## Constraints
- Must run on the Pi 5 (4 GB) with <= 2 threads for vision. No new sensors tomorrow (a ToF sensor is a later idea).
- Rulebook: no walls for localization; IMU ok. Lidar remains the primary obstacle sensor.
- The operator will test on real sand tomorrow: small rocks below the lidar plane and craters.

## Questions to answer
1. Detection rule(s) for low rocks and for craters from the aligned depth (height above/below the fitted plane? slope? depth
   discontinuity? occlusion shadow behind a rock / far rim of a crater?), with thresholds in cm/px and how many pixels must agree.
   Is monocular metric depth able to see a 10 cm rock or a 15 cm-deep crater at 1-2 m at all? If not, what cue is better
   (e.g. a learned detector, the ground fit residual, image appearance)?
2. Which resolution (448 vs 336) and why; what detection range is needed given speed + latency; should the rover cap its speed
   when the camera is the only sensor that can see these hazards (number)?
3. Latency/motion: how to place a 1 s old detection in the current rover frame (odometry), and whether to keep hazards in a
   short memory (odom frame) instead of a live LaserScan.
4. False positives on sand (tilled furrows, shadows, own shadow, footprints, sun glare, NoIR pink) and how to keep them low.
5. A motors-off test protocol with tape-measured rocks/craters, and pass/fail numbers.
Give concrete numbers. Keep it implementable in ~300 lines of Python (numpy + onnxruntime) by tonight.
