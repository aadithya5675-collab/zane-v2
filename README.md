# Zane v2

Rover software, rebuilt from scratch.

## Setup (on the Pi)

Reuses upstream packages; nothing here is vendored.

```bash
sudo apt install $(cat apt-packages.txt)
mkdir -p src && vcs import src < zane.repos
colcon build --symlink-install
```

`src/` is not committed (see `.gitignore`); `zane.repos` pins what goes in it.
