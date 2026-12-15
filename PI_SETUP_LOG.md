# Pi setup log

Pi 5 4 GB, hostname `Zane`, user `zane`. The IP is 192.168.137.15 (Windows hotspot), but it may change.

## 2026-12-15

### 1. Connect: done
SSH host key matches the known key (`SHA256:dRUW23nx…xOE`).
Starting state: Ubuntu 24.04.4, kernel 6.8.0-1068-raspi, ROS 2 Jazzy (227 packages), 29 GB SD card with 16 GB free, no throttling.

### 2. Old files: archived, not deleted
Everything in `~` (zane_v1, bags, pairs, bench, src, models, logs; 4.1 GB) was moved to `~/v1_archive_20261215/`.
Delete that folder later if you don't need it.
`~/.bashrc` line `source ~/zane_v1/install/setup.bash` is commented out.
The Pi libcamera fork and rpicam-apps that v1 built stay installed in `/usr/local`. Only their source moved to the archive.

### 3. Versions and optimization: done
- Bootloader EEPROM 2024-09-23, already the latest on its release channel. Python 3.12.3. ONNX Runtime 1.31.1, OpenCV 4.x (cv2 5.0.0), NumPy 2.5.3.
- Disabled these unneeded services: ModemManager, open-iscsi, multipathd, open-vm-tools, vgauth, lttng-sessiond, pollinate, apport, ua-reboot-cmds.
  cloud-init was left on because it manages the network config.
- Added zram swap (`zram-tools`, zstd, 50 % of RAM = 1.9 GB).
- The CPU governor stays `ondemand`. The fan (pwm-fan) is present. Idle temperature is 44 °C.
- Existing config to know about: `dtoverlay=i2c-gpio,bus=5,…sda=22,scl=23` (ToF bus, bit-banged), `uart0-pi5`, `i2c_arm=on`.

### 4. System update: done
- `apt full-upgrade` updated about 300 packages.
- Two ROS packages failed: `ros-jazzy-mrpt-core` 3.x tried to overwrite a file owned by the old `ros-jazzy-mrpt-libbase` 2.x (upstream packaging split).
  Nothing on the Pi depends on MRPT, so all `ros-jazzy-mrpt-*` and `ros-jazzy-nanoflann-vendor` were removed and the upgrade finished.
  Result: 0 upgradable, 0 broken.

### 5. Pi Camera: in progress
- `rpicam-hello --list-cameras` said "No cameras available", and dmesg showed no camera sensor.
- `config.txt` was backed up to `/boot/firmware/config.txt.bak-20261215`.
  Then `camera_auto_detect=1` was changed to `camera_auto_detect=0`, and `dtoverlay=imx708` was added. That overlay is for the CAM1 port.
  The Pi was rebooted (the kernel update also needed one).
- ⚠ **The Pi did not come back on the network after this reboot** (no ping or SSH for more than 7 minutes).
  Check its screen or LEDs. To undo the camera change, put the SD card in a PC and copy `config.txt.bak-20261215` over `config.txt`.
  If the ribbon cable is in the CAM0 port, the overlay line should be `dtoverlay=imx708,cam0`.

### Not started yet
- Lidar + SLAM packages (`apt-packages.txt`, `zane.repos`). Lidar is seen on USB: CP210x at `/dev/ttyUSB0`.
- Depth model benchmark.
