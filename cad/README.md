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

- `luna_servo_bracket.stl`, `luna_servo_head.stl`, `luna_servo_clamp.stl` (+ `.step`, from `luna_servo_mount.py`; picture with the wiring `luna_xiao.png`): the TF-Luna on an SG90
  servo, below the camera, and behind it, flat under the deck, the XIAO ESP32-C3 without header pins, pads down, USB to the deck's round hole (operator 31 December). Held by the camera mount's two
  holes. Looks 20 deg down, turns 32 deg to each side; lens 18.6 cm above the ground, 24 cm ahead of the rover's middle, meets flat sand about 43 cm before the bumper. Its top is 19.9 cm high, 7 cm under the lidar's beam.
  Only M3: six M3 x 3 brass inserts (4.1 mm holes), pressed in from the side away from the screw's head; M3 x 16 for the camera mount, M3 x 12 for the clamp over the servo's ears, M3 x 10 for the sensor. The board is held by a
  cable tie, the wires by another. Prints without supports: bracket on its right side, the others flat. Checked in Fusion: nothing touches over the whole swing. Drawn for a typical SG90 (case 22.8 x 12.4 mm) and XIAO (21 x 17.8 mm,
  socket 1.5 mm longer, that is not from a data sheet): measure yours first. Not printed, not tried.
