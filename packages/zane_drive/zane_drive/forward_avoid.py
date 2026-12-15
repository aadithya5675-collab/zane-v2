"""ROS 2 node: simple run mode. Drive forward; when the lidar sees something in the strip ahead,
turn on the spot toward the open side until the strip is clear; never reverse. Event-driven: one
decision per filtered scan (/scan, ~13 Hz), published as /cmd_vel for esc_driver.
Logic is in avoid.decide (unit-tested); this file only converts the scan to rover-frame points."""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from zane_drive.avoid import decide


class ForwardAvoid(Node):
    def __init__(self):
        super().__init__('forward_avoid')
        defaults = {'forward_speed': 0.15, 'turn_rate': 0.6, 'half_width': 0.23, 'side_margin': 0.05,
                    'front_x': 0.31, 'stop_distance': 0.60, 'clear_margin': 0.15, 'steer_distance': 0.60,
                    'steer_rate': 0.3, 'steer_speed_factor': 0.7, 'swing_radius': 0.60,
                    'front_swing_radius': 0.42, 'side_window': 1.5, 'max_range': 3.0}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.turning = 0
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.create_subscription(LaserScan, 'scan', self._scan, qos_profile_sensor_data)
        self.get_logger().info(f'forward_avoid: {self.cfg}')

    def _scan(self, m):
        try:
            t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
        except Exception:
            return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = t.translation.x, t.translation.y
        pts = []
        a = m.angle_min
        for r in m.ranges:
            if math.isfinite(r) and m.range_min < r < self.cfg['max_range']:
                pts.append((lx + r * math.cos(a + yaw), ly + r * math.sin(a + yaw)))
            a += m.angle_increment
        v, w, new_turn = decide(pts, self.cfg, self.turning)
        if new_turn != self.turning:
            self.get_logger().info('clear: forward' if new_turn == 0 else f'blocked: turning {"left" if new_turn > 0 else "right"}')
        self.turning = new_turn
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ForwardAvoid()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub.publish(Twist())   # stop
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
