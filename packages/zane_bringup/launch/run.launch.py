"""The rover's program in the sand arena: frames, sensors, position, planner, camera, brake, drive, recording.
  ros2 launch zane_bringup run.launch.py                 # dry run, motors off
  ros2 launch zane_bringup run.launch.py motors:=true    # drives while the transmitter CH6 is at AUTO (only with permission + clear area)
  ... route:='5.8,0;5.8,-4,5;0,0'   # waypoints (x ahead, y left of the start, hold s)
zane_drive/auto_launcher.py starts it on the rover; bench/arena_test.sh sets what it is started with.
Start order is staggered so each layer finds the TF/topics it needs."""
import os
import sys
import time

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import AGAIN, NAV_CPUS, RT_PREFIX, cfg  # noqa: E402

BAG_TOPICS = ['/stm/mode', '/turn_cmd', '/turn_done', '/rosout', '/camera/hazards', '/camera/craters', '/camera/map', '/camera/status', '/camera/motion', '/camera/tags', '/stm/yaw', '/stm/serial', '/stm/channels', '/battery', '/tof', '/luna', '/stm/tilt', '/camera/dips', '/cmd_vel_raw', '/collision_monitor_state', '/cmd_vel', '/cmd_vel_nav', '/cmd_vel_smoothed', '/esc/pulse_us', '/odometry/filtered',
              '/odom_gyro', '/scan', '/scan_raw', '/tf', '/tf_static']


def inc(pkg, name, args):
    return IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare(pkg), 'launch', name]), launch_arguments=args.items())


def planner(context):
    """forward_avoid and gyro_odom, where it gets its position from. forward_avoid_arena.yaml wins over run_args. It is merged in here: as a file of its own
    it loses to every launch argument, wherever it stands in the list (dry launch 2026-12-26: 110 us and no obstacle memory in the arena)."""
    conf = os.path.join(get_package_share_directory('zane_drive'), 'config')

    def arg(name, kind):
        return ParameterValue(LaunchConfiguration(name), value_type=kind)
    keep = {'keep_state': arg('keep', bool)}
    with open(os.path.join(conf, 'forward_avoid_arena.yaml')) as f:
        conf_all = yaml.safe_load(f)
    given = {'goal_m': arg('goal', float), 'seq_m': arg('seq', float), 'route': arg('route', str), 'loop': arg('loop', bool), 'use_camera': arg('camera', bool)}
    given.update(conf_all['forward_avoid']['ros__parameters'], tag_cm=conf_all['camera_hazards']['ros__parameters']['tag_cm'])
    return [Node(package='zane_drive', executable='gyro_odom', name='gyro_odom', output='screen', parameters=[{'fusion': arg('fusion', bool)} | keep],
                 prefix=RT_PREFIX, **AGAIN),
            Node(package='zane_drive', executable='forward_avoid', name='forward_avoid', output='screen',
                 parameters=[os.path.join(conf, 'forward_avoid.yaml'), given | keep],
                 remappings=[('cmd_vel', PythonExpression(["'cmd_vel_raw' if '", LaunchConfiguration('cm'), "' == 'true' else 'cmd_vel'"])), ('odom_yalio', 'odom_gyro')],
                 prefix=RT_PREFIX, **AGAIN)]


def generate_launch_description():
    session = time.strftime('run_%Y%m%d_%H%M%S')   # bag and depth frames share this name
    lidar_args = {a: LaunchConfiguration(a) for a in ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw')}
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        DeclareLaunchArgument('record', default_value='true'),
        DeclareLaunchArgument('keep', default_value='false'),      # auto_launcher: a program or a run that ended goes on where it was (zane_drive/state.py)
        DeclareLaunchArgument('frames', default_value='false'),   # record Pi Cam frames for depth training
        DeclareLaunchArgument('camera', default_value='false'),   # camera low rocks / craters (camera_hazards)
        DeclareLaunchArgument('craters', default_value='true'),   # false: the camera's rocks count, its craters are only recorded
        DeclareLaunchArgument('fusion', default_value='false'),   # arena + camera: the camera measures the way driven too and gyro_odom uses it
        DeclareLaunchArgument('lidar', default_value='true'),     # false: drive by the camera alone (arena test 3)
        DeclareLaunchArgument('lidar_mode', default_value='Sensitivity'),   # bench/lidar_modes.py shows which one sees most in the light of the day
        DeclareLaunchArgument('tof', default_value='false'),      # true: the two VL53L0X at the front look for craters (zane_drive/tof.py; only with camera:=true)
        DeclareLaunchArgument('luna', default_value='false'),     # true: the TF-Luna is read (zane_drive/luna.py; only with camera:=true)
        DeclareLaunchArgument('camera_model', default_value=os.path.expanduser('~/models/da3s_336x182_half_all12_mm.onnx')),
        DeclareLaunchArgument('goal', default_value='0.0'),   # m to the goal along the start heading; 0 = no goal
        DeclareLaunchArgument('seq', default_value='0.0'),   # forward + avoid for this many m, then EXCAVATE, DUMP, stop
        DeclareLaunchArgument('loop', default_value='false'),   # the route again and again until AUTO is switched off
        DeclareLaunchArgument('route', default_value=''),   # 'x,y[,hold_s];...' waypoints from the start pose
        DeclareLaunchArgument('cm', default_value='true'),   # nav2's collision monitor between planner and drive
        DeclareLaunchArgument('lidar_x', default_value='0.0'),   # 4-face test 2026-12-19 (lidar remounted)
        DeclareLaunchArgument('lidar_y', default_value='0.0'),
        DeclareLaunchArgument('lidar_z', default_value='0.28'),
        DeclareLaunchArgument('lidar_yaw', default_value='-0.400'),  # -22.9 deg: turned by 90 deg on 2026-12-31, from where it sees the rover's own rear parts and from driving straight (bench/run_report.py)
        inc('zane_description', 'description.launch.py', lidar_args),
        inc('zane_bringup', 'sensors.launch.py', {'lidar_mode': LaunchConfiguration('lidar_mode'), 'lidar': LaunchConfiguration('lidar')}),
        inc('zane_bringup', 'drive.launch.py', {'motors': LaunchConfiguration('motors'), 'keep': LaunchConfiguration('keep')}),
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
            remappings=[('odom_yalio', 'odom_gyro')],
            condition=IfCondition(LaunchConfiguration('camera')), **AGAIN)]),
        # last-resort brake (plan item G): cmd_vel_raw -> collision_monitor -> cmd_vel; it starts itself (autostart_node)
        TimerAction(period=6.0, actions=[
            Node(package='nav2_collision_monitor', executable='collision_monitor', name='collision_monitor',
                 output='screen', parameters=[cfg('collision_monitor_simple.yaml')], prefix=f'taskset -c {NAV_CPUS}',
                 condition=IfCondition(LaunchConfiguration('cm')), **AGAIN)]),
        # --max-cache-size 0: write every message straight to disk (the crash bag of 2026-12-15 was 0 bytes).
        ExecuteProcess(cmd=['taskset', '-c', NAV_CPUS, 'ros2', 'bag', 'record', '--max-cache-size', '0', '-o',
                            os.path.expanduser(f'~/bags/{session}')] + BAG_TOPICS,
                       condition=IfCondition(LaunchConfiguration('record'))),
        ExecuteProcess(cmd=['taskset', '-c', NAV_CPUS, 'python3', os.path.expanduser('~/zane-v2/bench/record_frames.py'),
                            session], output='screen',        # with camera:=true camera_hazards keeps the pictures: only one of them can have the camera
                       condition=IfCondition(PythonExpression(["'", LaunchConfiguration('frames'), "' == 'true' and '", LaunchConfiguration('camera'), "' != 'true'"]))),
    ])
