#!/usr/bin/env python3
"""Offline helper for the lidar odometry comparison (bench only, not on the rover).
/stm/yaw (Float32, rad, integrated on the STM32) -> /imu (sensor_msgs/Imu) for Cartographer and MOLA:
orientation = yaw, angular_velocity.z = d(yaw)/dt, linear_acceleration = gravity (2D, no accelerometer data)."""
import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32


class YawToImu(Node):
    def __init__(self):
        super().__init__('yaw_to_imu')
        self.frame = self.declare_parameter('frame_id', 'base_link').value
        self.pub = self.create_publisher(Imu, 'imu', 50)
        self.create_subscription(Float32, 'stm/yaw', self.on_yaw, 50)
        self.last = None

    def on_yaw(self, m):
        now = self.get_clock().now()
        t, y = now.nanoseconds * 1e-9, float(m.data)
        rate = 0.0
        if self.last is not None and t > self.last[0]:
            dy = (y - self.last[1] + math.pi) % (2 * math.pi) - math.pi
            rate = dy / (t - self.last[0])
        self.last = (t, y)
        msg = Imu()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame
        msg.orientation.z, msg.orientation.w = math.sin(y / 2), math.cos(y / 2)
        msg.orientation_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e-4]
        msg.angular_velocity.z = rate
        msg.angular_velocity_covariance = [1e6, 0.0, 0.0, 0.0, 1e6, 0.0, 0.0, 0.0, 1e-4]
        msg.linear_acceleration.z = 9.81
        msg.linear_acceleration_covariance = [1e-2, 0.0, 0.0, 0.0, 1e-2, 0.0, 0.0, 0.0, 1e-2]
        self.pub.publish(msg)


def main():
    rclpy.init()
    rclpy.spin(YawToImu())


if __name__ == '__main__':
    main()
