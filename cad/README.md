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
