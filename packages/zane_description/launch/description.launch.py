from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    args = ['lidar_x', 'lidar_y', 'lidar_z', 'lidar_yaw']
    defaults = {'lidar_x': '0.0', 'lidar_y': '0.0', 'lidar_z': '0.28', 'lidar_yaw': '-1.971'}   # yaw: right and front wall 2026-12-28
    xacro_file = PathJoinSubstitution([FindPackageShare('zane_description'), 'urdf', 'zane.urdf.xacro'])
    cmd = ['xacro ', xacro_file]
    for a in args:
        cmd += [f' {a}:=', LaunchConfiguration(a)]
    return LaunchDescription(
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            Node(package='robot_state_publisher', executable='robot_state_publisher', respawn=True, respawn_delay=1.0,
                 parameters=[{'robot_description': ParameterValue(Command(cmd), value_type=str)}]),
        ])
