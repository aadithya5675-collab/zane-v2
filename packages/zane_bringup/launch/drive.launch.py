"""ESC driver. motors:=false (default) is a dry run: pulses are only published on /esc/pulse_us."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import RT_PREFIX  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        Node(package='zane_drive', executable='esc_driver', name='esc_driver', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('zane_drive'), 'config', 'esc.yaml']),
                         {'enabled': ParameterValue(LaunchConfiguration('motors'), value_type=bool)}],
             prefix=RT_PREFIX),
    ])
