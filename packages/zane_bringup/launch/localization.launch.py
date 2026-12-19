"""Odometry with no wheel encoders: yalio (lidar scan matching) + IMU yaw rate -> EKF.
/odom_yalio + /imu/data -> ekf -> /odometry/filtered and TF odom->base_link"""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from common import RT_PREFIX, cfg  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        Node(package='yalio_component', executable='yalio_component_node', name='yalio',
             parameters=[cfg('yalio.yaml')], remappings=[('odom', '/odom_yalio')], prefix=RT_PREFIX),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='yalio_lifecycle_manager',
             parameters=[cfg('yalio.yaml')]),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[cfg('ekf.yaml')], prefix=RT_PREFIX),
    ])
