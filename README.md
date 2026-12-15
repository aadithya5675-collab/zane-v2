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

- **Depth:** [`config/depth.yaml`](config/depth.yaml) is the best mode measured on the Pi 5.
  It uses Depth Anything V2 Small int8 at 252 px on ONNX Runtime, 2 threads pinned to cores 2–3, with spinning off, and runs at about 2.3 FPS.
  Reuse it as is; [PI_SETUP_LOG.md](PI_SETUP_LOG.md) has the measurements behind it.
- **Pi:** stock 2.4 GHz (the overclock made depth slower), zram swap, unused services disabled.
