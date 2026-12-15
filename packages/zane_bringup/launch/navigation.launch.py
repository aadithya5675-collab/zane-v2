"""Nav2 (stock navigation_launch.py, our params): Smac Hybrid-A* planner + Regulated Pure Pursuit.
Velocity chain: controller -> /cmd_vel_nav -> velocity_smoother -> collision_monitor -> /cmd_vel
The behaviour tree is our bt_no_reverse.xml (stock tree minus BackUp); its installed path is
written into the params here because Nav2 needs an absolute file path."""
import os
import sys

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml

sys.path.insert(0, os.path.dirname(__file__))
from common import cfg  # noqa: E402


def generate_launch_description():
    params = RewrittenYaml(source_file=cfg('nav2.yaml'), root_key='',
                           param_rewrites={'default_nav_to_pose_bt_xml': cfg('bt_no_reverse.xml'),
                                           'default_nav_through_poses_bt_xml':
                                               cfg('bt_through_poses_no_reverse.xml')},
                           convert_types=True)
    return LaunchDescription([IncludeLaunchDescription(
        PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py']),
        launch_arguments={'params_file': params, 'use_sim_time': 'false',
                          'autostart': 'true'}.items())])
