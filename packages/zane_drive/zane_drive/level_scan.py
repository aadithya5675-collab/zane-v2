"""ROS 2 node: takes the echoes of the sand out of the scan (operator 2026-12-28). On uneven sand the rover rocks, its scan plane dips and draws a wall
where there is none. The tilt from the STM32 (/stm/tilt) tells how high above the ground each echo came from.
/scan_raw + /stm/tilt -> /scan_level (-> laser_filters -> /scan). Without a fresh tilt (another drive, STM32 off) the scan goes on as it is."""
import math

import numpy as np

LOW = 0.08                             # m: an echo from lower than this is the sand. A boulder seen that low is seen higher from nearer; what is no higher is for the camera


def is_sand(r, a, nose, left, lidar_z, low=LOW):
    """Mask of the echoes at r m in the directions a (rad, + left of straight ahead) that came from the ground, on level ground; nose, left: how far the nose
    and the left side are up, rad."""
    return lidar_z + r * (math.sin(nose) * np.cos(a) + math.sin(left) * np.sin(a)) < low


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import Float32MultiArray
    from tf2_ros import Buffer, TransformListener

    class LevelScan(Node):
        def __init__(self):
            super().__init__('level_scan')
            self.tilt, self.tilt_t, self.n, self.sand = (0.0, 0.0), -9.0, 0, 0
            self.tf = Buffer()
            self.tfl = TransformListener(self.tf, self)
            self.pub = self.create_publisher(LaserScan, 'scan_level', 10)
            self.create_subscription(Float32MultiArray, 'stm/tilt', self._on_tilt, 10)
            self.create_subscription(LaserScan, 'scan_raw', self._on_scan, qos_profile_sensor_data)

        def _now(self):
            return self.get_clock().now().nanoseconds * 1e-9

        def _on_tilt(self, m):
            self.tilt, self.tilt_t = tuple(m.data), self._now()

        def _on_scan(self, m):
            if self._now() - self.tilt_t < 0.3:
                try:
                    t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
                except Exception:
                    self.pub.publish(m)
                    return
                r = np.asarray(m.ranges, np.float32)
                a = m.angle_min + np.arange(len(r)) * m.angle_increment + 2 * math.atan2(t.rotation.z, t.rotation.w)
                with np.errstate(invalid='ignore'):
                    sand = np.isfinite(r) & is_sand(r, a, *self.tilt, t.translation.z)
                m.ranges = np.where(sand, np.nan, r).tolist()
                self.sand += int(sand.sum())
            self.n += 1
            if self.n % 134 == 0:                       # every 10 s
                self.get_logger().info(f'{self.sand / 134:.0f} echoes of the sand taken out of each scan; nose {math.degrees(self.tilt[0]):+.1f} deg up, left side '
                                       f'{math.degrees(self.tilt[1]):+.1f}' + ('' if self._now() - self.tilt_t < 0.3 else ' (OLD: no tilt from the STM32)'))
                self.sand = 0
            self.pub.publish(m)

    rclpy.init()
    node = LevelScan()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
