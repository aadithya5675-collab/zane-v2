"""Lidar (+ self filter) and IMU (+ complementary filter).
Topics: /scan_raw -> laser_filters -> /scan ; /imu/mpu6050 -> complementary filter -> /imu/data
level:=true: /scan_raw -> level_scan (echoes of the sand out, by the STM32's tilt) -> /scan_level -> laser_filters. Only after bench/tilt_check.py on the rover
imu:=pi (default) reads the MPU6050 on the Pi's I2C; imu:=stm leaves /imu/mpu6050 to stm_bridge (drive:=stm)."""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from common import RT_PREFIX, cfg  # noqa: E402


def generate_launch_description():
    # A2M8 settings measured on the Pi 2026-12-15 (PI_SETUP_LOG step 18):
    #   Sensitivity mode (v1: near-blind in Standard), angle_compensate on.
    #   scan_frequency only sizes the scan array (the A2 motor runs ~13.4 Hz whatever it says):
    #   10 -> 1080 bins, ~781 returns/scan; 13 -> 720 bins, ~519 returns. 10 keeps the most points.
    lidar = Node(package='sllidar_ros2', executable='sllidar_node', name='sllidar_node',
                 parameters=[{'channel_type': 'serial', 'serial_port': '/dev/rplidar',
                              'serial_baudrate': 115200, 'frame_id': 'laser', 'inverted': False,
                              'angle_compensate': True, 'scan_mode': LaunchConfiguration('lidar_mode'),
                              'scan_frequency': 10.0}],
                 remappings=[('scan', 'scan_raw')], prefix=RT_PREFIX)
    return LaunchDescription([
        DeclareLaunchArgument('imu', default_value='pi'),
        DeclareLaunchArgument('lidar_mode', default_value='Sensitivity'),
        DeclareLaunchArgument('lidar', default_value='true'),   # false: /scan is empty for everything that drives, /scan_raw is still recorded
        DeclareLaunchArgument('level', default_value='false'),
        lidar,
        Node(package='zane_drive', executable='level_scan', name='level_scan', output='screen', prefix=RT_PREFIX, condition=LaunchConfigurationEquals('level', 'true')),
        Node(package='laser_filters', executable='scan_to_scan_filter_chain',
             parameters=[cfg('laser_filter.yaml'), {'filter1.params.upper_threshold': ParameterValue(
                 PythonExpression(["8.0 if '", LaunchConfiguration('lidar'), "' == 'true' else 0.151"]), value_type=float)}],
             remappings=[('scan', PythonExpression(["'scan_level' if '", LaunchConfiguration('level'), "' == 'true' else 'scan_raw'"])), ('scan_filtered', 'scan')], prefix=RT_PREFIX),
        Node(package='ros2_mpu6050', executable='ros2_mpu6050', name='mpu6050_sensor',
             parameters=[cfg('imu.yaml')], prefix=RT_PREFIX, condition=LaunchConfigurationEquals('imu', 'pi')),
        Node(package='imu_complementary_filter', executable='complementary_filter_node',
             name='complementary_filter_gain_node', parameters=[cfg('imu_filter.yaml')],
             remappings=[('imu/data_raw', 'imu/mpu6050')], prefix=RT_PREFIX),
    ])
