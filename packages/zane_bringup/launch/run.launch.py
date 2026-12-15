"""Everything: frames, sensors, odometry, SLAM, Nav2, exploration, drive.
  ros2 launch zane_bringup run.launch.py                 # dry run, motors off
  ros2 launch zane_bringup run.launch.py motors:=true    # drives (only with permission + clear area)
Start order is staggered so each layer finds the TF/topics it needs."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def inc(pkg, name, args=None, cond=None):
    return IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare(pkg), 'launch', name]),
        launch_arguments=(args or {}).items(), condition=cond)


def generate_launch_description():
    lidar_args = {a: LaunchConfiguration(a) for a in ('lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw')}
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        DeclareLaunchArgument('explore', default_value='true'),
        DeclareLaunchArgument('lidar_x', default_value='0.015'),
        DeclareLaunchArgument('lidar_y', default_value='-0.030'),
        DeclareLaunchArgument('lidar_z', default_value='0.27'),
        DeclareLaunchArgument('lidar_yaw', default_value='-0.908')  # -52 deg, hand test,
        inc('zane_description', 'description.launch.py', lidar_args),
        inc('zane_bringup', 'sensors.launch.py'),
        inc('zane_bringup', 'drive.launch.py', {'motors': LaunchConfiguration('motors')}),
        TimerAction(period=4.0, actions=[inc('zane_bringup', 'localization.launch.py')]),
        TimerAction(period=7.0, actions=[inc('zane_bringup', 'slam.launch.py')]),
        TimerAction(period=12.0, actions=[inc('zane_bringup', 'navigation.launch.py')]),
        TimerAction(period=25.0, actions=[inc('zane_bringup', 'explore.launch.py',
                                              cond=IfCondition(LaunchConfiguration('explore')))]),
    ])
