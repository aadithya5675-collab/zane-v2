#!/usr/bin/env bash
# Offline lidar odometry comparison (bench only; runs in WSL Ubuntu 24.04 + ROS Jazzy, never on the rover).
#   bash run_compare.sh <rover_bag_dir> <out_dir>
# Replays /scan, /tf_static, /stm/yaw, /esc/pulse_us at real time (with /clock) into:
#   cartographer 2D (gyro as IMU)   -> /tracked_pose
#   PL-ICP scan matcher (csm)       -> /odom_csm
#   yalio PL-ICP                    -> /odom_icp
# records them (+ /imu made from the STM32 yaw) to <out_dir>/replay, then runs MOLA 2D lidar odometry offline on that
# bag (-> <out_dir>/mola.tum). CPU seconds per candidate go to <out_dir>/cpu.txt.
# One-time setup: apt ros-jazzy-cartographer-ros ros-jazzy-mola-lidar-odometry; ~/lidar_odom_ws with csm,
# ros2_laser_scan_matcher (tf2_geometry_msgs .h -> .hpp) and yalio-ros2 built.

BAG=$(realpath "$1"); OUT=$(realpath -m "$2"); HERE=$(dirname "$(realpath "$0")")
source /opt/ros/jazzy/setup.bash
source ~/lidar_odom_ws/install/setup.bash
mkdir -p "$OUT"; [ -n "${MOLA_ONLY:-}" ] || rm -rf "$OUT/replay"
LOG="$OUT/logs"; mkdir -p "$LOG"
ST='-p use_sim_time:=true'

# yalio takes the laser pose as parameters (calibration 2026-12-19), set at component load below
cat > "$OUT/yalio_mgr.yaml" <<EOF
lifecycle_manager:
  ros__parameters: {use_sim_time: true, autostart: true, node_names: ["yalio"], bond_timeout: 4.0}
EOF

pids=()
if [ -z "${MOLA_ONLY:-}" ]; then
python3 "$HERE/yaw_to_imu.py" --ros-args $ST > "$LOG/yaw_to_imu.log" 2>&1 & pids+=($!)
/opt/ros/jazzy/lib/cartographer_ros/cartographer_node -configuration_directory "$HERE" -configuration_basename cartographer_2d.lua \
  --ros-args $ST > "$LOG/cartographer.log" 2>&1 & CARTO=$!; pids+=($CARTO)
~/lidar_odom_ws/install/ros2_laser_scan_matcher/lib/ros2_laser_scan_matcher/laser_scan_matcher --ros-args $ST -p base_frame:=base_link -p odom_frame:=csm_odom \
  -p laser_frame:=laser -p publish_odom:=/odom_csm -p publish_tf:=false > "$LOG/csm.log" 2>&1 & CSM=$!; pids+=($CSM)
/opt/ros/jazzy/lib/rclcpp_components/component_container_mt --ros-args -r __node:=yalio_container $ST > "$LOG/yalio.log" 2>&1 & YAL=$!; pids+=($YAL)
sleep 3
ros2 component load /yalio_container yalio_component yalio::YalioComponent -n yalio -r scan:=/scan -r odom:=/odom_icp \
  -p use_sim_time:=true -p frames.odom_frame:=yalio_odom -p frames.base_frame:=base_link -p frames.laser_frame:=laser \
  -p frames.publish_tf:=false -p frames.laser_x:=0.0 -p frames.laser_y:=0.040 -p frames.laser_yaw:=-2.047 \
  -p preproc.range_min:=0.30 -p preproc.range_max:=6.0 >> "$LOG/yalio.log" 2>&1
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager --params-file "$OUT/yalio_mgr.yaml" \
  > "$LOG/yalio_mgr.log" 2>&1 & pids+=($!)
sleep 4
ros2 bag record -s mcap -o "$OUT/replay" /tracked_pose /odom_csm /odom_icp /imu /scan /tf_static /stm/yaw /esc/pulse_us \
  > "$LOG/record.log" 2>&1 & REC=$!
sleep 3
echo "replaying $(basename "$BAG") ..."
ros2 bag play "$BAG" --clock 100 --topics /scan /tf_static /stm/yaw /esc/pulse_us > "$LOG/play.log" 2>&1
sleep 3
cpu() { awk '{printf "%.1f", ($14+$15+$16+$17)/100}' /proc/$1/stat 2>/dev/null; }
{ echo "cartographer $(cpu $CARTO) s"; echo "csm $(cpu $CSM) s"; echo "yalio $(cpu $YAL) s"; } > "$OUT/cpu.txt"
kill -TERM $REC; wait $REC         # SIGTERM: background jobs of a script ignore SIGINT; rosbag2 then writes its index
kill -TERM "${pids[@]}" 2>/dev/null; sleep 2; kill "${pids[@]}" 2>/dev/null
fi
cpu() { awk '{printf "%.1f", ($14+$15+$16+$17)/100}' /proc/$1/stat 2>/dev/null; }

if [ -n "${SKIP_MOLA:-}" ]; then cat "$OUT/cpu.txt"; echo "done (no MOLA): $OUT"; exit 0; fi
echo "MOLA (second replay; its bag reader fails on our LaserScan, so it runs live through its ROS 2 bridge) ..."
rm -rf "$OUT/replay_mola" sed -i '/^mola/d' "$OUT/cpu.txt" 2>/dev/null
python3 "$HERE/yaw_to_imu.py" --ros-args $ST > "$LOG/yaw_to_imu2.log" 2>&1 & IMU2=$!
SHARE=$(ros2 pkg prefix mola_lidar_odometry)/share/mola_lidar_odometry
MOLA_DROP_STALE_SCANS=false ros2 launch mola_lidar_odometry ros2-lidar-odometry.launch.py \
  lidar_topic_name:=/scan lidar_topic_type:=LaserScan imu_topic_name:=/imu use_rviz:=False use_mola_gui:=False \
  publish_local_map:=False enforce_planar_motion:=True publish_localization_following_rep105:=False mola_lo_pipeline:="$SHARE/pipelines/lidar2d.yaml" \
  mola_lo_reference_frame:=mola_map mola_bridge_odometry_frame:=mola_odom mola_state_estimator_reference_frame:=mola_map \
  > "$LOG/mola.log" 2>&1 & MOLA=$!
sleep 8
ros2 bag record -s mcap -o "$OUT/replay_mola" -a --exclude-regex '/scan.*|/tf_static|/esc/.*|/stm/.*|/clock|/imu|/rosout|/parameter_events' > "$LOG/record_mola.log" 2>&1 & REC2=$!
sleep 3
ros2 bag play "$BAG" --clock 100 --topics /scan /tf_static /stm/yaw /esc/pulse_us > "$LOG/play_mola.log" 2>&1
sleep 3
MPID=$(pgrep -f mola-cli | head -1)
echo "mola $(cpu $MPID) s" >> "$OUT/cpu${MOLA_ONLY:+_mola}.txt"   # own file when run in parallel with the main pass
kill -TERM $REC2; wait $REC2
kill -TERM $MOLA $IMU2 2>/dev/null; sleep 3; pkill -f mola-cli 2>/dev/null
cat "$OUT/cpu.txt"
echo "done: $OUT"
