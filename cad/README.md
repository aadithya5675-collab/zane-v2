# CAD, 28 December 2026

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

- `tof_mount.stl` (+ `.step`, from `tof_mount.py`; picture `tof_mount.png`): mount for **two VL53L0X** (GY-VL53L0XV2 boards, 25 x 10.7 mm, holes 19.3 to 20 mm apart, taken from a drawing on the web: **compare with your board first**), fixed, no servo (operator 2026-12-29).
  One piece under the deck, held from below by the camera mount's two holes: two **M3 x 16** from above through camera foot, deck and mount, nuts pressed into the mount from below. The boards go in from the
  front with four M3 x 6 that cut their own thread; solder their pins to the back; the plugs sit behind them, the cables run back under the arm, tied through the arrows.
  Sensors 15 cm above the ground, 28 cm ahead of the rover's middle (3 cm behind the tyres' front), 45 deg down and 20 deg outwards; lowest point 14 cm; the mount stays below the camera's picture.
  `print_tof_mount.3mf` is the Bambu Studio project (A1, PETG, 0.2 mm, 4 walls, 30 % gyroid, 4 mm brim, no supports, lying on its side): 98 min, 31 g; the slicer finds no place that needs support, a few slivers up to 3 mm inside the sensor frames may hang a little. `print_tof_mount_pla.3mf`: the same part in PLA (Bambu PLA Basic, 5 walls, 5 mm brim, no supports): 84 min, 37 g. PLA goes soft at 55 to 60 C: never leave the rover in a hot car, and check the screws and the 45 deg after a hot day. Taking out the two screws moves the camera:
  check its 9.6 deg again afterwards. Both boards have the same address: XSHUT of one goes to a free pin of the Pi. Not printed, not tried, and there is no program for the sensors on the rover yet.
  For **craters** (low stones are left to the camera). 45 deg down is the angle of zane v1, whose one sensor worked: at 25 to 40 deg the sensor no longer reads the sand at all when the sun shortens its reach to 24 cm (estimate), at 50 deg it finds fewer.
  Rule as in v1: longer than flat sand, or no echo, several readings in a row, only while driving forward. Simulated only (0.3 m/s, 160 craters 34 to 50 cm wide, 8 to 13 cm deep; the model gives v1's measured readings): sensors alone, at one false alarm in 30 m and 50 cm reach, 40 % in time, 62 % of the
  deep ones in the middle; 25 % at 30 cm reach, none at 24 cm. They look at two spots 42 cm ahead of the rover's middle (10 cm before the tyres' front), 2 to 11 cm beside the middle: what only one wheel meets they never see.
  With the camera (100 craters): camera alone, seen in two pictures 81 %; camera or sensors 89 to 91 %. So they confirm the camera at the last moment, they do not map. **Before printing, measure in midday sun how far one sensor reads on dry sand** (at 45 deg it needs 21 cm). Another angle: `DOWN`, `SIDE` in `tof_mount.py`.
