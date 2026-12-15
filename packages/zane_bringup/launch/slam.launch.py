"""slam_toolbox online async (stock launch file, our params). Publishes /map and TF map->odom."""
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
        PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch', 'online_async_launch.py']),
        launch_arguments={'slam_params_file': cfg('slam.yaml'), 'use_sim_time': 'false'}.items())])
