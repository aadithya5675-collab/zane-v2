"""explore_lite: picks the next unexplored frontier on /map and sends it to Nav2, forever."""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from common import cfg  # noqa: E402


def generate_launch_description():
    return LaunchDescription([Node(package='explore_lite', executable='explore', name='explore_node',
                                   parameters=[cfg('explore.yaml')], output='screen')])
