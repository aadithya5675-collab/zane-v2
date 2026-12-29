#!/bin/bash
# The bucket test and the five arena tests (operator 2026-12-26). On the Pi: writes what the next switch to AUTO starts; it starts and drives nothing itself.
#   arena_test.sh 0     bucket only: EXCAVATE, then DUMP, where it stands (it backs up while digging and rolls forward while dumping)
#   arena_test.sh 0 '' loop:=true     the same again and again until CH6 leaves AUTO
#   arena_test.sh 1     lidar only, forward round obstacles, no goal
#   arena_test.sh 2     lidar only, the whole sequence
#   arena_test.sh 3     camera only, forward round obstacles, no goal (the lidar and craters are only recorded)
#   arena_test.sh 4     lidar and camera together, the whole sequence, tall and small obstacles
#   arena_test.sh 5     as 4, and craters
#   sequence (rulebook of 28 December 2026): 7.2 m ahead into the excavation zone, turn 90 left, EXCAVATE, to the berm 3.25 m right of the start, DUMP, back to the
#   start, and again until CH6 leaves AUTO (no time limit, operator 2026-12-29)
#   arena_test.sh 5 '8,0,E180;8,-4,D180;0,0' loop:=false     another way for 2, 4, 5 (x ahead, y left of the start, m; the angle from the direction it drives there) and, after it,
#                                                        more for run.launch.py: here only one round. '' = the way above
#   arena_test.sh 2 '8,0,T180;8,-4,T180;0,0'     the sequence without EXCAVATE and DUMP: T180 only turns (operator 2026-12-26)
#   arena_test.sh       what is set now
F=~/.zane/run_args
WAY=${2:-'7.2,0,E90;0,-2.85,D-112;0,0'}
case "$1" in
  0) ON="arena:=true seq:=0.01" ;;
  1) ON="arena:=true frames:=true" ;;                                 # frames: only records pictures, for later
  2) ON="arena:=true frames:=true 'route:=$WAY' loop:=true" ;;
  3) ON="arena:=true camera:=true fusion:=true craters:=false lidar:=false" ;;       # fusion: without the lidar only the camera can measure the way
  4) ON="arena:=true camera:=true fusion:=true craters:=false 'route:=$WAY' loop:=true" ;;
  5) ON="arena:=true camera:=true fusion:=true 'route:=$WAY' loop:=true" ;;
  '') cat $F; exit ;;
  *) sed -n 2,16p "$0"; exit 1 ;;
esac
case "$1" in 0|1|3) [ -z "$2" ] || { echo "test $1 has no way"; exit 1; } ;; esac
[[ "$WAY" =~ ^[-0-9.,\;EDTback]+$ ]] || { echo "not a way: $WAY"; exit 1; }
mkdir -p ~/.zane
{ echo "# arena test $1 (bench/arena_test.sh)"; printf '%s\n' "$ON" "${@:3}"; } > $F
cat $F
