# Zane v2

Rover software, rebuilt from scratch.

## Setup (on the Pi)

Reuses upstream packages; nothing here is vendored.

```bash
sudo apt install $(cat apt-packages.txt)
mkdir -p src && vcs import src < zane.repos
colcon build --symlink-install --cmake-args "-DCMAKE_CXX_FLAGS=-include array"   # ros2_mpu6050 lacks #include <array>
```

`src/` is not committed (see `.gitignore`); `zane.repos` pins what goes in it.
