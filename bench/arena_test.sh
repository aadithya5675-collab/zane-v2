#!/bin/bash
# The bucket test and the five arena tests (operator 2026-12-26). On the Pi: writes what the next switch to AUTO starts; it starts and drives nothing itself.
#   arena_test.sh 0     bucket only: EXCAVATE, then DUMP, where it stands (it backs up while digging and rolls forward while dumping)
#   arena_test.sh 1     lidar only, forward round obstacles, no goal
#   arena_test.sh 2     lidar only, the whole sequence
#   arena_test.sh 3     camera only, forward round obstacles, no goal (the lidar and craters are only recorded)
#   arena_test.sh 4     lidar and camera together, the whole sequence, tall and small obstacles
#   arena_test.sh 5     as 4, and craters
#   sequence: 8 m ahead, turn 180, EXCAVATE, 4 m to its left, turn 180, DUMP, back to the start
#   arena_test.sh 5 '8,0,E180;8,4,D180;0,0'      the dump point 4 m to the left seen from the start, as in the rulebook's drawing (without it: to the right)
#   arena_test.sh 2 '6,0,E180;6,-3,D180;0,0'     another way for 2, 4, 5 (x ahead, y left of the start, m)      more after that goes to run.launch.py, e.g. fusion:=false
#   arena_test.sh 2 '8,0,T180;8,-4,T180;0,0'     the sequence without EXCAVATE and DUMP: T180 only turns (operator 2026-12-26)
#   arena_test.sh       what is set now
F=~/.zane/run_args
WAY=${2:-'8,0,E180;8,-4,D180;0,0'}
case "$1" in
  0) ON="arena:=true seq:=0.01" ;;
  1) ON="arena:=true frames:=true" ;;                                 # frames: only records pictures, for later
  2) ON="arena:=true frames:=true 'route:=$WAY'" ;;
  3) ON="arena:=true camera:=true fusion:=true craters:=false lidar:=false" ;;       # fusion: without the lidar only the camera can measure the way
  4) ON="arena:=true camera:=true fusion:=true craters:=false 'route:=$WAY'" ;;
  5) ON="arena:=true camera:=true fusion:=true 'route:=$WAY'" ;;
  '') cat $F; exit ;;
  *) sed -n 2,13p "$0"; exit 1 ;;
esac
case "$1" in 0|1|3) [ -z "$2" ] || { echo "test $1 has no way"; exit 1; } ;; esac
[[ "$WAY" =~ ^[-0-9.,\;EDTback]+$ ]] || { echo "not a way: $WAY"; exit 1; }
mkdir -p ~/.zane
{ echo "# arena test $1 (bench/arena_test.sh)"; printf '%s\n' "$ON" "${@:3}"; } > $F
cat $F
