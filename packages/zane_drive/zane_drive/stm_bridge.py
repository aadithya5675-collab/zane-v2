"""ROS 2 node: the Pi side of the STM32 drive worker (operator 2026-12-17). Replaces esc_driver + ros2_mpu6050.

Out: /cmd_vel (planner Twist) -> '$C' frames at send_hz (also the STM32's keep-alive; it goes neutral after 300 ms).
  straight (w == 0): hold the heading locked when the rover started going straight (the STM32 PID keeps it);
  curving (w != 0): yaw rate; v == 0 and w != 0: pivot at pivot_us; else stop. Never backward.
In:  '#I' -> /imu/mpu6050 (sensor_msgs/Imu, base_link, same as the old driver, so the complementary filter, EKF
     and rf2o stay unchanged) and /stm/yaw (Float32, rad, the STM32's integrated heading);
     '#S' -> /esc/pulse_us (Int32MultiArray [right, left], as esc_driver published) and warnings on failsafe/I2C.
enabled=false (motors:=false): frames are still sent but always 'S', so IMU data flows and nothing moves.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Int32MultiArray

from zane_drive import stm_link


class StmBridge(Node):
    def __init__(self):
        super().__init__('stm_bridge')
        p = {'enabled': False, 'port': '/dev/ttyAMA0', 'baud': 115200, 'send_hz': 20.0, 'cmd_timeout_s': 0.5,
             'pivot_us': 236, 'max_drive_us': 300, 'min_drive_us': 60, 'frame_id': 'base_link',
             'kp_head': 2.0, 'kff_rate': 75.0, 'kp_rate': 45.0, 'ki_rate': 25.0, 'i_max': 120.0, 'w_max': 1.2}
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in p}
        import serial
        self.ser = serial.Serial(self.cfg['port'], self.cfg['baud'], timeout=0.05)
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.yaw = None
        self.held = None            # heading locked for straight driving (rad, STM32 yaw frame)
        self.seq = 0
        self.last_status = None
        self.imu_pub = self.create_publisher(Imu, 'imu/mpu6050', 50)
        self.yaw_pub = self.create_publisher(Float32, 'stm/yaw', 10)
        self.pulse_pub = self.create_publisher(Int32MultiArray, 'esc/pulse_us', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        c = self.cfg
        self.ser.write(stm_link.gains(c['kp_head'], c['kff_rate'], c['kp_rate'], c['ki_rate'], c['i_max'], c['w_max']))
        self.create_timer(1.0 / c['send_hz'], self._send)
        threading.Thread(target=self._read, daemon=True).start()
        self.get_logger().warn(f"stm_bridge on {c['port']}: " + ('MOTORS ENABLED' if c['enabled'] else 'dry run (stop only)'))

    def _on_cmd(self, m):
        with self.lock:
            self.cmd = (m.linear.x, m.angular.z)
            self.cmd_time = time.monotonic()

    def _send(self):
        with self.lock:
            v, w = self.cmd
            stale = time.monotonic() - self.cmd_time > self.cfg['cmd_timeout_s']
            yaw = self.yaw
        if not self.cfg['enabled'] or stale or yaw is None:
            v, w = 0.0, 0.0                     # no IMU yet = no heading to hold: stay stopped
        if v > 0.0 and abs(w) < 1e-3:
            if self.held is None:
                self.held = yaw                 # lock the heading when straight driving starts
        else:
            self.held = None
        c = self.cfg
        mode, effort, arg = stm_link.twist_to_cmd(v, w, self.held or 0.0, c['pivot_us'], c['max_drive_us'],
                                                  c['min_drive_us'])
        self.seq += 1
        self.ser.write(stm_link.cmd(self.seq, mode, effort, arg))

    def _read(self):
        while rclpy.ok():
            try:
                line = self.ser.readline()
            except Exception as e:      # noqa: BLE001  (serial errors must not kill the reader)
                self.get_logger().error(f'serial read: {e}', throttle_duration_sec=2.0)
                time.sleep(0.1)
                continue
            msg = stm_link.parse(line) if line else None
            if msg is None:
                continue
            kind, d = msg
            if kind == 'I':
                with self.lock:
                    self.yaw = d['yaw']
                imu = Imu()
                imu.header.stamp = self.get_clock().now().to_msg()
                imu.header.frame_id = self.cfg['frame_id']
                imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = d['gx'], d['gy'], d['gz']
                imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = d['ax'], d['ay'], d['az']
                imu.orientation_covariance[0] = -1.0     # no orientation from the worker; the filter computes it
                self.imu_pub.publish(imu)
                self.yaw_pub.publish(Float32(data=float(d['yaw'])))
            else:
                self.pulse_pub.publish(Int32MultiArray(data=[d['right_us'], d['left_us']]))
                prev = self.last_status
                if prev is None or (prev['failsafe'], prev['i2c_error'], prev['calibrated']) != \
                        (d['failsafe'], d['i2c_error'], d['calibrated']):
                    self.get_logger().info(f"STM32: failsafe={d['failsafe']} gyro_calibrated={d['calibrated']} "
                                           f"i2c_error={d['i2c_error']}")
                self.last_status = d

    def stop(self):
        try:
            for _ in range(3):
                self.ser.write(stm_link.cmd(self.seq + 1, 'S', 0, 0))
                time.sleep(0.02)
            self.ser.close()       # the STM32 also goes neutral by itself 300 ms after the last frame
        except Exception:          # noqa: BLE001
            pass


def main():
    rclpy.init()
    node = StmBridge()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
