"""Lidar (+ self filter) and IMU (+ complementary filter).
Topics: /scan_raw -> laser_filters -> /scan ; /imu/mpu6050 -> complementary filter -> /imu/data"""
import os
import sys

from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node, SetRemap
from launch_ros.substitutions import FindPackageShare

sys.path.insert(0, os.path.dirname(__file__))
from common import cfg  # noqa: E402


def generate_launch_description():
    lidar = GroupAction([
        SetRemap(src='scan', dst='scan_raw'),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('sllidar_ros2'), 'launch', 'sllidar_a2m8_launch.py']),
            launch_arguments={'serial_port': '/dev/rplidar', 'frame_id': 'laser'}.items()),
    ])
    return LaunchDescription([
        lidar,
        Node(package='laser_filters', executable='scan_to_scan_filter_chain',
             parameters=[cfg('laser_filter.yaml')],
             remappings=[('scan', 'scan_raw'), ('scan_filtered', 'scan')]),
        Node(package='ros2_mpu6050', executable='ros2_mpu6050', name='mpu6050_sensor',
             parameters=[cfg('imu.yaml')]),
        Node(package='imu_complementary_filter', executable='complementary_filter_node',
             name='complementary_filter_gain_node', parameters=[cfg('imu_filter.yaml')],
             remappings=[('imu/data_raw', 'imu/mpu6050')]),
    ])
