"""Drive output. motors:=false (default) is a dry run.
  drive:=gpio (default): esc_driver, pulses from Pi pins 32/33 (pulses only published on /esc/pulse_us when dry).
  drive:=stm: stm_bridge, the STM32 worker makes the pulses and streams the IMU (dry: it is sent stop only)."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import AGAIN, RT_PREFIX  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('motors', default_value='false'),
        DeclareLaunchArgument('drive', default_value='gpio'),
        DeclareLaunchArgument('keep', default_value='false'),      # run.launch.py
        Node(package='zane_drive', executable='esc_driver', name='esc_driver', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('zane_drive'), 'config', 'esc.yaml']),
                         {'enabled': ParameterValue(LaunchConfiguration('motors'), value_type=bool)}],
             prefix=RT_PREFIX, condition=LaunchConfigurationEquals('drive', 'gpio')),
        Node(package='zane_drive', executable='stm_bridge', name='stm_bridge', output='screen',
             parameters=[PathJoinSubstitution([FindPackageShare('zane_drive'), 'config', 'stm.yaml']),
                         {'enabled': ParameterValue(LaunchConfiguration('motors'), value_type=bool),
                          'keep_state': ParameterValue(LaunchConfiguration('keep'), value_type=bool)}],
             prefix=RT_PREFIX, condition=LaunchConfigurationEquals('drive', 'stm'), **AGAIN),
    ])
