"""stm_bridge: the link to the STM32, which drives the motors and streams the gyro. motors:=false (default) is a dry run: it is sent stop only."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import AGAIN, RT_PREFIX  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        DeclareLaunchArgument('keep', default_value='false'),      # run.launch.py
        Node(package='zane_drive', executable='stm_bridge', name='stm_bridge', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('zane_drive'), 'config', 'stm.yaml']),
                         {'enabled': ParameterValue(LaunchConfiguration('motors'), value_type=bool),
                          'keep_state': ParameterValue(LaunchConfiguration('keep'), value_type=bool)}],
             prefix=RT_PREFIX, **AGAIN),
    ])
