"""Nav2 (stock navigation_launch.py, our params): NavFn A* planner + Regulated Pure Pursuit.
Velocity chain: controller -> /cmd_vel_nav -> velocity_smoother -> collision_monitor -> /cmd_vel"""
import os
import sys

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import cfg  # noqa: E402


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py']),
        launch_arguments={'params_file': cfg('nav2.yaml'), 'use_sim_time': 'false',
                          'autostart': 'true'}.items())])
