"""Everything: frames, sensors, odometry, SLAM, Nav2, exploration, drive, bag; live map view (:8081) with view:=true.
  ros2 launch zane_bringup run.launch.py                 # dry run, motors off
  ros2 launch zane_bringup run.launch.py motors:=true    # drives (only with permission + clear area)
  ros2 launch zane_bringup run.launch.py motors:=true nav:=false explore:=false simple:=true stm:=true
      # the simple lidar run through the STM32: moves only while the transmitter CH6 is at AUTO
  ... simple:=true stm:=true goal:=5.8   # simple run that stops at the point 5.8 m ahead of where AUTO started
  ... simple:=true stm:=true route:='5.8,0;5.8,-4,5;0,0'   # waypoints (x ahead, y left of the start, hold s)
  ... simple:=true stm:=true arena:=true   # sand: position from gyro_odom, forward_avoid_arena.yaml over all other drive settings
      # the bucket test and the arena tests 1-5 are set by bench/arena_test.sh
Start order is staggered so each layer finds the TF/topics it needs."""
import os
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import AGAIN, NAV_CPUS, RT_PREFIX, cfg  # noqa: E402

BAG_TOPICS = ['/stm/mode', '/turn_cmd', '/turn_done', '/rosout', '/camera/hazards', '/camera/craters', '/camera/map', '/camera/status', '/camera/motion', '/camera/tags', '/stm/yaw', '/stm/serial', '/stm/channels', '/battery', '/tof', '/luna', '/stm/tilt', '/camera/dips', '/cmd_vel_raw', '/collision_monitor_state', '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed', '/esc/pulse_us', '/odometry/filtered',
              '/odom_yalio', '/odom_gyro', '/imu/data', '/scan', '/scan_raw', '/plan', '/tf', '/tf_static', '/explore/frontiers']


def inc(pkg, name, args=None, cond=None):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(pkg), 'launch', name]),
        launch_arguments=(args or {}).items(), condition=cond)


def on_nav_cores(launch_file, cond=None):
    """Start a layer as its own `ros2 launch` under taskset, so all of its nodes inherit cores 2-3."""
    return ExecuteProcess(cmd=['taskset', '-c', NAV_CPUS, 'ros2', 'launch', 'zane_bringup', launch_file],
                          output='screen', condition=cond)


def planner(context):
    """forward_avoid. In the arena its position comes from gyro_odom, and the arena file wins over run_args. It is merged in here: as a file of its own
    it loses to every launch argument, wherever it stands in the list (dry launch 2026-12-26: 110 us and no obstacle memory in the arena)."""
    arena = LaunchConfiguration('arena').perform(context) == 'true'
    conf = os.path.join(get_package_share_directory('zane_drive'), 'config')

    def arg(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)
    given = {'goal_m': arg('goal', float), 'seq_m': arg('seq', float), 'route': arg('route', str), 'loop': arg('loop', bool), 'world_memory': arg('memory', bool),
             'use_camera': arg('camera', bool), 'camera_max_speed': arg('camera_speed', float), 'min_us': arg('min_us', float),
             'escape': arg('escape', bool), 'snap': arg('snap', bool)}
    keep = {'keep_state': arg('keep', bool)} if arena else {}
    if arena:
        with open(os.path.join(conf, 'forward_avoid_arena.yaml')) as f:
            conf_all = yaml.safe_load(f)
        given.update(conf_all['forward_avoid']['ros__parameters'], tag_cm=conf_all['camera_hazards']['ros__parameters']['tag_cm'])
    on = IfCondition(LaunchConfiguration('simple'))
    nodes = [Node(package='zane_drive', executable='forward_avoid', name='forward_avoid', output='screen',
                  parameters=[os.path.join(conf, 'forward_avoid.yaml'), given | keep],
                  remappings=[('cmd_vel', PythonExpression(["'cmd_vel_raw' if '", LaunchConfiguration('cm'), "' == 'true' else 'cmd_vel'"]))]
                  + [('odom_yalio', 'odom_gyro')] * arena, prefix=RT_PREFIX, condition=on, **AGAIN)]
    if arena:
        nodes.insert(0, Node(package='zane_drive', executable='gyro_odom', name='gyro_odom', output='screen', parameters=[{'fusion': arg('fusion', bool)} | keep],
                             prefix=RT_PREFIX, condition=on, **AGAIN))
    return nodes


def generate_launch_description():
    session = time.strftime('run_%Y%m%d_%H%M%S')   # bag and depth frames share this name
    lidar_args = {a: LaunchConfiguration(a) for a in ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw')}
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        DeclareLaunchArgument('explore', default_value='true'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('keep', default_value='false'),      # auto_launcher: a program or a run that ended goes on where it was (zane_drive/state.py)
        DeclareLaunchArgument('nav', default_value='true'),   # false = scan mode: sensors, odometry, SLAM, map view only
        DeclareLaunchArgument('simple', default_value='false'),   # true = forward + lidar avoid (no Nav2, no costmaps)
        DeclareLaunchArgument('frames', default_value='false'),
        DeclareLaunchArgument('stm', default_value='false'),
        DeclareLaunchArgument('view', default_value='false'),
        DeclareLaunchArgument('memory', default_value='false'),   # simple run: remembered obstacles (world_memory)
        DeclareLaunchArgument('camera', default_value='false'),   # simple run: camera low rocks / craters (camera_hazards)
        DeclareLaunchArgument('craters', default_value='true'),   # false: the camera's rocks count, its craters are only recorded
        DeclareLaunchArgument('fusion', default_value='false'),   # arena + camera: the camera measures the way driven too and gyro_odom uses it
        DeclareLaunchArgument('lidar', default_value='true'),     # false: drive by the camera alone (arena test 3)
        DeclareLaunchArgument('lidar_mode', default_value='Sensitivity'),   # bench/lidar_modes.py shows which one sees most in the light of the day
        DeclareLaunchArgument('tof', default_value='false'),      # true: the two VL53L0X at the front look for craters (zane_drive/tof.py; only with camera:=true)
        DeclareLaunchArgument('luna', default_value='false'),     # true: the TF-Luna is read (zane_drive/luna.py; only with camera:=true)
        # field tuning (~/.zane/run_args), defaults = forward_avoid.yaml; detector thresholds are in ~/.zane/cam_tune.json
        DeclareLaunchArgument('camera_speed', default_value='0.25'),   # m/s cap while the camera is on (floor figure 0.00197 m/s per us)
        DeclareLaunchArgument('camera_model', default_value=os.path.expanduser('~/models/da3s_336x182_half_all12_mm.onnx')),
        DeclareLaunchArgument('min_us', default_value='110.0'),        # arena:=true has its own
        DeclareLaunchArgument('arena', default_value='false'),
        DeclareLaunchArgument('escape', default_value='true'),
        DeclareLaunchArgument('snap', default_value='false'),   # route: align to the start scan on the last leg
        DeclareLaunchArgument('goal', default_value='0.0'),
        DeclareLaunchArgument('seq', default_value='0.0'),   # simple run: forward + avoid for this many m, then EXCAVATE, DUMP, stop
        DeclareLaunchArgument('loop', default_value='false'),   # simple run: the route again and again until AUTO is switched off
        DeclareLaunchArgument('route', default_value=''),   # simple run: 'x,y[,hold_s];...' waypoints from the start pose   # simple run: m to the goal along the start heading; 0 = no goal
        DeclareLaunchArgument('cm', default_value='true'),   # simple run: nav2 collision monitor between planner and drive   # true = live map image on :8081 (off: saves CPU, 2026-12-18)   # true = STM32 worker drives the ESC and reads the IMU   # true = record Pi Cam frames for depth training
        DeclareLaunchArgument('lidar_x', default_value='0.0'),   # 4-face test 2026-12-19 (lidar remounted)
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.28'),
        DeclareLaunchArgument('lidar_yaw', default_value='-0.400'),  # -22.9 deg: turned by 90 deg on 2026-12-31, from where it sees the rover's own rear parts and from driving straight (bench/run_report.py)
        inc('zane_description', 'description.launch.py', lidar_args),
        inc('zane_bringup', 'sensors.launch.py', {'imu': PythonExpression(["'stm' if '", LaunchConfiguration('stm'), "' == 'true' else 'pi'"]),
                                                  'lidar_mode': LaunchConfiguration('lidar_mode'), 'lidar': LaunchConfiguration('lidar')}),
        inc('zane_bringup', 'drive.launch.py', {'motors': LaunchConfiguration('motors'), 'keep': LaunchConfiguration('keep'),
                                                'drive': PythonExpression(["'stm' if '", LaunchConfiguration('stm'), "' == 'true' else 'gpio'"])}),
        Node(package='zane_viz', executable='map_view', name='map_view', prefix=f'taskset -c {NAV_CPUS}',
             condition=IfCondition(LaunchConfiguration('view'))),
        TimerAction(period=8.0, actions=[OpaqueFunction(function=planner)]),
        # camera hazards on the nav cores (2 ONNX threads; the lidar chain keeps cores 0-1); frames go beside the bag
        TimerAction(period=5.0, actions=[Node(
            package='zane_drive', executable='camera_hazards', name='camera_hazards', output='screen',
            parameters=[PathJoinSubstitution([FindPackageShare('zane_drive'), 'config', 'forward_avoid_arena.yaml']),
                        {'session': session, 'model': ParameterValue(LaunchConfiguration('camera_model'), value_type=str),
                         'crater_act': ParameterValue(LaunchConfiguration('craters'), value_type=bool),
                         'tof': ParameterValue(LaunchConfiguration('tof'), value_type=bool), 'luna': ParameterValue(LaunchConfiguration('luna'), value_type=bool),
                         'fusion': ParameterValue(LaunchConfiguration('fusion'), value_type=bool)}],
            prefix='taskset -c 1,2,3',   # still 2 threads; core 1 is free beside the lidar chain (which has RT priority)
            remappings=[('odom_yalio', PythonExpression(["'odom_gyro' if '", LaunchConfiguration('arena'), "' == 'true' else 'odom_yalio'"]))],
            condition=IfCondition(LaunchConfiguration('camera')), **AGAIN)]),
        # last-resort brake (plan item G): cmd_vel_raw -> collision_monitor -> cmd_vel; it starts itself (autostart_node)
        TimerAction(period=6.0, actions=[
            Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                 output='screen', parameters=[cfg('collision_monitor_simple.yaml')], prefix=f'taskset -c {NAV_CPUS}',
                 condition=IfCondition(PythonExpression(["'", LaunchConfiguration('simple'), "' == 'true' and '",
                                                        LaunchConfiguration('cm'), "' == 'true'"])), **AGAIN)]),
        # --max-cache-size 0: write every message straight to disk (the crash bag of 2026-12-15 was 0 bytes).
        ExecuteProcess(cmd=['taskset', '-c', NAV_CPUS, 'ros2', 'bag', 'record', '--max-cache-size', '0', '-o',
                            os.path.expanduser(f'~/bags/{session}')] + BAG_TOPICS,
                       condition=IfCondition(LaunchConfiguration('record'))),
        ExecuteProcess(cmd=['taskset', '-c', NAV_CPUS, 'python3', os.path.expanduser('~/zane-v2/bench/record_frames.py'),
                            session], output='screen',        # with camera:=true camera_hazards keeps the pictures: only one of them can have the camera
                       condition=IfCondition(PythonExpression(["'", LaunchConfiguration('frames'), "' == 'true' and '", LaunchConfiguration('camera'), "' != 'true'"]))),
        # not in the arena: they work with its walls (not allowed), nothing there uses them, and the processor has other things to do
        TimerAction(period=4.0, actions=[inc('zane_bringup', 'localization.launch.py', cond=UnlessCondition(LaunchConfiguration('arena')))]),
        TimerAction(period=7.0, actions=[on_nav_cores('slam.launch.py', UnlessCondition(LaunchConfiguration('arena')))]),
        TimerAction(period=12.0, actions=[on_nav_cores('navigation.launch.py',
                                                       IfCondition(LaunchConfiguration('nav')))]),
        TimerAction(period=25.0, actions=[on_nav_cores('explore.launch.py',
                                                       IfCondition(LaunchConfiguration('explore')))]),
    ])
