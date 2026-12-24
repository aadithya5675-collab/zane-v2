#!/bin/bash
# The four arena tests (operator 2026-12-24). On the Pi: writes what the next switch to AUTO starts; it starts and drives nothing itself.
#   arena_test.sh 1            lidar alone (tall obstacles)          arena_test.sh 3      + craters
#   arena_test.sh 2            + camera: low rocks too, no craters   arena_test.sh 4      + the camera measures the way driven (fusion)
#   arena_test.sh 3 bucket     the whole sequence: 8 m ahead, turn, EXCAVATE, 4 m to the left of that, turn, DUMP. Without 'bucket' the same way without digging
#   arena_test.sh 3 '6,0;6,-3' another way (x ahead, y left of the start, m)      more after that goes to run.launch.py, e.g. lidar_mode:=Stability
#   arena_test.sh              what is set now
F=~/.zane/run_args
case "$1" in
  1) ON="frames:=true" ;;                          # only records pictures, for later
  2) ON="camera:=true craters:=false" ;;
  3) ON="camera:=true" ;;
  4) ON="camera:=true fusion:=true" ;;
  '') cat $F; exit ;;
  *) sed -n 2,7p "$0"; exit 1 ;;
esac
case "$2" in
  '') WAY='8,0;8,-4' ;;
  bucket) WAY='8,0,E180;8,-4,D180' ;;
  *) WAY="$2" ;;
esac
[[ "$WAY" =~ ^[-0-9.,\;EDback]+$ ]] || { echo "not a way: $WAY"; exit 1; }
mkdir -p ~/.zane
{ echo "# arena test $1 (bench/arena_test.sh)"; printf '%s\n' arena:=true $ON "'route:=$WAY'" "${@:3}"; } > $F
cat $F
