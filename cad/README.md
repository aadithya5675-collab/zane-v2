# CAD, 28 December 2026

Drawings that were never fitted (ToF mounts, two other lift pulleys) were deleted on 31 December; they are in git, commit 00f743e.

- `rover_2026-12-28.stl`: the operator's new rover design. Lidar 40 mm ahead of the wheel middle, tyres' front 317 mm, bucket's end 448 mm behind, 454 mm wide. The driving settings still
  have the measured size of the rover before it; change them after measuring the rebuilt one.
- `cam_mount.stl` / `.step`: one-piece camera mount, 10 deg down, lens 22.5 cm above the ground (top 24.7 cm, lidar plane 28) and 225 mm ahead of the wheel middle. The operator's "RasPi Camera V3 (Wide Angle) Module Cover" snaps
  onto it. Two 3.3 mm holes for M3, 41 mm apart, 16 mm behind the deck's front edge, on its middle. Prints standing, PETG, without supports.
- `rover_2026-12-28.f3d`: both in Fusion. `cam_mount.py` makes the last three files (`TILT` is the angle), `tray_layers.py` its input from the operator's camera back.

**Why 10 deg:** `bench/cam_approach.py` with the rover's network, 33 runs of 40-50 simulated drives, 0 to 18 deg. Craters on the map 20 cm before the bumper: 78 % at 0, 77 at 5, 73 at 8, 79 at 10,
77 at 13, 80 at 18 (chance: about +-5); stones 91-95 %; false stops 13-16 in 100 m. With the tilt 2 deg wrong 10 deg still finds 75-85 %. So the angle hardly matters; 10 is in the middle of the
flat range and sees the ground from about 25 cm ahead of the tyres. Simulated sand only. These runs had the lens at 24 cm; at 22.5 cm and 10 deg: craters 75 %, stones 95 %, the same within chance.

- `pulley_20mm.stl` / `.step` (from `pulley_20mm.py`): lift pulley with a 20 mm drum instead of 15, otherwise the operator's pulley. The old one's gear pocket was empty and is filled; the cable
  through the drum and the motor shaft's hole locks them together. **The lift poses in the STM32 (0..344 deg) are for the 15 mm drum: with this one the same travel is about 258 deg. Set them again before
  the lift is driven.**
- `print_all_3_parts.3mf`: Bambu Studio project (A1, PETG) with pulley (100 %, 6 walls), mount (30 % gyroid, 5 walls) and the operator's cover (`cam_cover.stl`, turned front face down).

- `pulley_25mm.stl`, `lift_mount_base.stl`, `lift_mount_cap.stl` (+ `lift_mount.step`, from `lift_mount.py`): lift pulley with a 25 mm drum (was 20) and 8 mm high walls (were 5), and **one** mount for its encoder end and the encoder
  board, on the three M4 holes of the old encoder bracket (operator 29 December); the motor mount stays. The pulley's 20 mm journal turns in the mount with 0.2 mm play, a collar on it keeps the magnet's distance; the AS5600 board (24 mm,
  holes 15.9 mm) sits on the same block, chip 2 mm from the magnet (the AS5600 needs 0.5 to 3) and 10 mm behind the block for its wires, so both move together. Cap: two M3 x 10 into M3 x 3 brass inserts, grease hole on top; board: four M3 x 6 to x 10, four inserts. Insert seats: 4.1 mm
  (`INS`), 3.5 mm deep, guiding edge, room for the screw behind. All inner corners rounded 2 to 3 mm. Calculated, not tested: at 2 kg on the cable the plastic carries about 1 MPa at most, at 20 kg about 10. **The lift poses are for the 20 mm drum: set all of them again before AUTO; the cable moves 25 % more per degree.** Replaces `pulley_support*`, the separate support after the operator's "Motor Alignment 11". Print: mount and cap in ABS+, pulley in
  PETG, no supports, as they lie. Not printed, not tried.
  Why: on 25 December the lift's measured speed changed between 360 and 540 deg/s in one turn, which fits a chip about 1 mm off the turning axis = about 6 deg wrong (model of magnet and sensor); 0.5 mm gives 1.4 deg, 0.2 mm 0.2 deg.
  A loose magnet is not cured by this: glue it.

- **In use again since 1 January 2027: `tof_mount` (printed) with `tof_luna_holder` glued on, only the TF-Luna, no VL53L0X, no servo.** Wiring: docs/SENSOR_WIRING.pdf.
- `tof_mount.stl` (+ `.step`, from `tof_mount.py`; picture `tof_mount.png`): mount for **two VL53L0X** (GY-VL53L0XV2 boards, 25 x 10.7 mm, holes 19.3 to 20 mm apart, taken from a drawing on the web: **compare with your board first**), fixed, no servo (operator 2026-12-29).
  One piece under the deck, held from below by the camera mount's two holes: two **M3 x 16** from above through camera foot, deck and mount, nuts pressed into the mount from below. The boards go in from the
  front with four M3 x 6 that cut their own thread; solder their pins to the back; the plugs sit behind them, the cables run back under the arm, tied through the arrows.
  Sensors 15 cm above the ground, 28 cm ahead of the rover's middle (3 cm behind the tyres' front), 45 deg down and 20 deg outwards; lowest point 14 cm; the mount stays below the camera's picture.
  `print_tof_mount.3mf` (only in git, `00f743e`) is the Bambu Studio project (A1, PETG, 0.2 mm, 4 walls, 30 % gyroid, 4 mm brim, no supports, lying on its side): 98 min, 31 g; the slicer finds no place that needs support, a few slivers up to 3 mm inside the sensor frames may hang a little. `print_tof_mount_pla.3mf`: the same part in PLA (Bambu PLA Basic, 5 walls, 5 mm brim, no supports): 84 min, 37 g. PLA goes soft at 55 to 60 C: never leave the rover in a hot car, and check the screws and the 45 deg after a hot day. Taking out the two screws moves the camera:
  check its 9.6 deg again afterwards. Both boards have the same address: XSHUT of one goes to a free pin of the Pi. Not printed, not tried, and there is no program for the sensors on the rover yet.
  For **craters** (low stones are left to the camera). 45 deg down is the angle of zane v1, whose one sensor worked: at 25 to 40 deg the sensor no longer reads the sand at all when the sun shortens its reach to 24 cm (estimate), at 50 deg it finds fewer.
  Rule as in v1: longer than flat sand, or no echo, several readings in a row, only while driving forward. Simulated only (0.3 m/s, 160 craters 34 to 50 cm wide, 8 to 13 cm deep; the model gives v1's measured readings): sensors alone, at one false alarm in 30 m and 50 cm reach, 40 % in time, 62 % of the
  deep ones in the middle; 25 % at 30 cm reach, none at 24 cm. They look at two spots 42 cm ahead of the rover's middle (10 cm before the tyres' front), 2 to 11 cm beside the middle: what only one wheel meets they never see.
  With the camera (100 craters): camera alone, seen in two pictures 81 %; camera or sensors 89 to 91 %. So they confirm the camera at the last moment, they do not map. **Before printing, measure in midday sun how far one sensor reads on dry sand** (at 45 deg it needs 21 cm). Another angle: `DOWN`, `SIDE` in `tof_mount.py`.
- `tof_luna_holder.stl` (+ `.step`, `.png`, from `tof_luna_holder.py`): open holder for one TF-Luna, glued on top of the arm of the printed `tof_mount` (operator 29 December); 56 x 39 x 19.5 mm, 5 cm3. The foot is as wide as the arm and its point fills
  the inside of the arm's front arrow; it covers the two rear arrows, so cable ties go through the front one. The sensor stands on its socket edge, its ears against two posts, back open. 25 deg down, lens 19 cm above the ground, meets flat sand 41 cm ahead of the lens (45 cm of beam).
  It stays 2.6 deg below the camera's picture (calculated). PLA, on its foot as it lies, 0.2 mm, 4 walls, no supports. Sensor size from Benewake's drawing (A05). Not printed, not tried, no program for it on the rover.
- Put aside on 1 January 2027 (the servo with the XIAO is not used): `luna_servo_bracket.stl`, `luna_servo_head.stl`, `luna_servo_clamp.stl` (+ `.step`, from `luna_servo_mount.py`; picture with the wiring `luna_xiao.png`): the TF-Luna on an SG90
  servo, below the camera, and behind it, flat under the deck, the XIAO ESP32-C3 without header pins, pads down, USB to the deck's round hole (operator 31 December). Held by the camera mount's two
  holes. Looks 20 deg down, turns 32 deg to each side; lens 18.6 cm above the ground, 24 cm ahead of the rover's middle, meets flat sand about 43 cm before the bumper. Its top is 19.9 cm high, 7 cm under the lidar's beam.
  Only M3: six M3 x 3 brass inserts (4.1 mm holes), pressed in from the side away from the screw's head; M3 x 16 for the camera mount, M3 x 12 for the clamp over the servo's ears, M3 x 10 for the sensor. The board is held by a
  cable tie, the wires by another. Prints without supports: bracket on its right side, the others flat. Checked in Fusion: nothing touches over the whole swing. Drawn for a typical SG90 (case 22.8 x 12.4 mm) and XIAO (21 x 17.8 mm,
  socket 1.5 mm longer, that is not from a data sheet): measure yours first. Not printed, not tried.

- `canopy/` (from `canopy.py`, then `canopy_fusion.py`; picture `canopy/canopy.png`): the canopy **UVIRA APEX** (operator 31 December). Eight laser-cut panels from 3 mm sheet with tabs and slots, `all_parts.dxf` = all on 498 x 355 mm (layer CUT red, ENGRAVE blue),
  222 g in plywood, 388 g in acrylic. Six printed brackets on the deck's holes (115, -60 / -5 / 50) and (-120, -50 / 30), (-110, -90), each with a washer below: 12 M3 x 10, 12 M3 x 3 inserts. Highest point z 71 = 25.8 cm above the ground, 12 mm under the
  lidar's beam. Open in the nose for the camera and at the back for the lift's rope; it goes on from above. Another sheet thickness: `T` in `canopy.py`. Checked against the rover's model: nothing touches, except the old placeholder box of the buck converter (5.5 mm).
  Not cut, not tried; how high the arm swings forward is estimated (stays about 19 mm behind it).
