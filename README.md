# Zane v2

Rover software, rebuilt from scratch.

## Setup (on the Pi)

Reuses upstream packages; nothing here is vendored.

```bash
sudo apt install $(cat apt-packages.txt)
mkdir -p src && vcs import src < zane.repos
colcon build --symlink-install --base-paths src packages --packages-skip multirobot_map_merge \
  --cmake-args "-DCMAKE_CXX_FLAGS=-include array"   # ros2_mpu6050 lacks #include <array>
```

`src/` (upstream, from `zane.repos`) is not committed. Our own packages are in `packages/`.

## Locked settings

- **Depth:** Depth Anything 3 Small, fine-tuned on hollows and low rocks (`da3s_336x182_half_all12_mm.onnx`), 336x182, about 2.5 frames/s on the Pi 5.
  See [docs/CAMERA_TUNING.md](docs/CAMERA_TUNING.md); the arena procedure is in [docs/ARENA_TESTS.md](docs/ARENA_TESTS.md).
- **Pi:** stock 2.4 GHz (the overclock made depth slower), zram swap, unused services disabled.
