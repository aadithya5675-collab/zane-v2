#!/bin/bash
# Motors-off camera check on the Pi: bash ~/zane-v2/bench/cam_check.sh [seconds]. Live picture: http://<pi>:8080/
# Stops zane-run (it holds the UART) and leaves it stopped, so nothing can drive afterwards until you start it.
T=${1:-60}
sudo -n systemctl stop zane-run
source /opt/ros/jazzy/setup.bash; source ~/zane-v2/install/setup.bash
echo "motors OFF, camera on for $T s ..."
timeout -s INT "$T" ros2 launch zane_bringup run.launch.py motors:=false nav:=false explore:=false simple:=true stm:=true \
  camera:=true > /tmp/cam_check.log 2>&1
python3 ~/zane-v2/bench/cam_summary.py
grep -a "camera stream ended\|worker" /tmp/cam_check.log | tail -2
vcgencmd get_throttled
echo "zane-run is stopped. Arm it again with: sudo systemctl start zane-run   (CH6 must not be in AUTO)"
