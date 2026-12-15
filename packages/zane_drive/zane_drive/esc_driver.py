"""ROS 2 node: /cmd_vel -> two servo-pulse channels for the ElectroCraze 20D-BD v2.

Threading: the cmd_vel subscription and the 50 Hz output timer are in separate callback groups
on a MultiThreadedExecutor, sharing state under a lock, so a slow callback never delays the
other. lgpio generates the pulses in its own thread. Safety: neutral if cmd_vel stops for
cmd_timeout_s, neutral + pulses off on shutdown, and no GPIO is touched unless enabled=true.
allow_reverse=false (default) drops any backward linear command.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

from zane_drive.mixing import skid_mix, speed_to_pulse


class EscDriver(Node):
    def __init__(self):
        super().__init__('esc_driver')
        p = {
            'enabled': False, 'gpio_chip': 4, 'right_gpio': 12, 'left_gpio': 13,
            'neutral_us': 1500, 'min_offset_us': 50, 'max_offset_us': 100,
            'invert_right': True, 'invert_left': True, 'max_wheel_speed_mps': 0.15,
            'track_width_m': 0.367, 'cmd_timeout_s': 0.5, 'rate_hz': 50.0, 'arm_time_s': 1.0,
            'allow_reverse': False,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in p}

        self._lock = threading.Lock()
        self._v = 0.0
        self._w = 0.0
        self._last_cmd = 0.0
        self._start = time.monotonic()
        self._sent = None
        self._gpio = None

        if self.cfg['enabled']:
            import lgpio
            self._lg = lgpio
            self._gpio = lgpio.gpiochip_open(self.cfg['gpio_chip'])
            for pin in (self.cfg['right_gpio'], self.cfg['left_gpio']):
                lgpio.gpio_claim_output(self._gpio, pin, 0)
            self.get_logger().warn('MOTORS ENABLED')
        else:
            self.get_logger().info('dry run: motors disabled, publishing pulses on esc/pulse_us only')

        self._pub = self.create_publisher(Int32MultiArray, 'esc/pulse_us', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / self.cfg['rate_hz'], self._on_timer,
                          callback_group=MutuallyExclusiveCallbackGroup())

    def _on_cmd(self, msg):
        with self._lock:
            self._v, self._w = msg.linear.x, msg.angular.z
            self._last_cmd = time.monotonic()

    def _on_timer(self):
        c, now = self.cfg, time.monotonic()
        with self._lock:
            v, w, fresh = self._v, self._w, (now - self._last_cmd) < c['cmd_timeout_s']
        if not fresh or now - self._start < c['arm_time_s']:
            v = w = 0.0
        if not c['allow_reverse'] and v < 0.0:
            v = 0.0   # never drive the rover backward (operator 2026-12-15); pivots still turn one side back
        left, right = skid_mix(v, w, c['track_width_m'])
        args = (c['max_wheel_speed_mps'], c['neutral_us'], c['min_offset_us'], c['max_offset_us'])
        pr = speed_to_pulse(right, *args, c['invert_right'])
        pl = speed_to_pulse(left, *args, c['invert_left'])
        if (pr, pl) != self._sent:
            self._write(pr, pl)
            self._sent = (pr, pl)
            self._pub.publish(Int32MultiArray(data=[pr, pl]))

    def _write(self, right_us, left_us):
        if self._gpio is not None:
            self._lg.tx_servo(self._gpio, self.cfg['right_gpio'], right_us, 50)
            self._lg.tx_servo(self._gpio, self.cfg['left_gpio'], left_us, 50)

    def stop(self):
        if self._gpio is None:
            return
        n = self.cfg['neutral_us']
        self._write(n, n)
        time.sleep(0.3)
        for pin in (self.cfg['right_gpio'], self.cfg['left_gpio']):
            self._lg.tx_servo(self._gpio, pin, 0)
            self._lg.gpio_write(self._gpio, pin, 0)
        self._lg.gpiochip_close(self._gpio)
        self._gpio = None


def main():
    rclpy.init()
    node = EscDriver()
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
