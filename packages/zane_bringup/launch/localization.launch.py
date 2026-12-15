"""Odometry with no wheel encoders: rf2o (lidar scan matching) + IMU yaw rate -> EKF.
/odom_rf2o + /imu/data -> ekf -> /odometry/filtered and TF odom->base_link"""
import os
import sys

from launch import LaunchDescription
from launch_ros.actions import Node

sys.path.insert(0, os.path.dirname(__file__))
from common import RT_PREFIX, cfg  # noqa: E402


def generate_launch_description():
    return LaunchDescription([
        Node(package='rf2o_laser_odometry', executable='rf2o_laser_odometry_node',
             name='rf2o_laser_odometry', parameters=[cfg('rf2o.yaml')], prefix=RT_PREFIX),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[cfg('ekf.yaml')], prefix=RT_PREFIX),
    ])
