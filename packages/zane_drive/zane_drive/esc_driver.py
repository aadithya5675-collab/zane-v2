"""ROS 2 node: /cmd_vel -> two servo-pulse channels for the ElectroCraze 20D-BD v2.

Event-driven (operator 2026-12-15, RTOS-style instead of a polling loop):
- each /cmd_vel message writes the new pulse widths at once (no waiting for a loop tick);
- lgpio keeps generating the 50 Hz pulse train by itself between commands;
- a slow watchdog only checks that commands keep coming, and sends neutral if they stop.
The subscription and the watchdog are in separate callback groups on a MultiThreadedExecutor and
share state under a lock. Safety: neutral during arming, neutral if cmd_vel stops for cmd_timeout_s,
neutral + pulses off on shutdown, no GPIO touched unless enabled=true.
allow_reverse=false (default) drops any backward linear command.
output='serial' (PLAN_2026-12-17 B): pulses go as frames to the STM32 (firmware/stm32_esc) instead of Pi GPIO;
the watchdog then also repeats the last frame every tick, because the STM32 goes neutral after 300 ms without one.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray

from zane_drive.mixing import esc_frame, skid_mix, speed_to_pulse


class EscDriver(Node):
    def __init__(self):
        super().__init__('esc_driver')
        p = {
            'enabled': False, 'gpio_chip': 4, 'right_gpio': 12, 'left_gpio': 13,
            'neutral_us': 1500, 'min_offset_us': 50, 'max_offset_us': 100,
            'invert_right': True, 'invert_left': True, 'max_wheel_speed_mps': 0.15,
            'track_width_m': 0.367, 'cmd_timeout_s': 0.5, 'watchdog_hz': 10.0, 'arm_time_s': 1.0,
            'allow_reverse': False, 'pivot_offset_us': 100,
            'output': 'gpio', 'serial_port': '/dev/ttyAMA0', 'serial_baud': 115200,
        }
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in p}

        self._lock = threading.Lock()
        self._last_cmd = 0.0
        self._start = time.monotonic()
        self._sent = None
        self._gpio = None
        self._serial = None

        if self.cfg['enabled'] and self.cfg['output'] == 'serial':
            import serial
            self._serial = serial.Serial(self.cfg['serial_port'], self.cfg['serial_baud'], timeout=0)
            self.get_logger().warn(f"MOTORS ENABLED via STM32 on {self.cfg['serial_port']}")
        elif self.cfg['enabled']:
            import lgpio
            self._lg = lgpio
            self._gpio = lgpio.gpiochip_open(self.cfg['gpio_chip'])
            for pin in (self.cfg['right_gpio'], self.cfg['left_gpio']):
                lgpio.gpio_claim_output(self._gpio, pin, 0)
            self.get_logger().warn('MOTORS ENABLED')
        else:
            self.get_logger().info('dry run: motors disabled, publishing pulses on esc/pulse_us only')

        self._pub = self.create_publisher(Int32MultiArray, 'esc/pulse_us', 10)
        n = self.cfg['neutral_us']
        self._apply(n, n)   # arm: neutral straight away
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10,
                                 callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(1.0 / self.cfg['watchdog_hz'], self._watchdog,
                          callback_group=MutuallyExclusiveCallbackGroup())

    def _pulses(self, v, w):
        c = self.cfg
        if not c['allow_reverse'] and v < 0.0:
            v = 0.0   # never drive the rover backward; pivots still turn one side back
        left, right = skid_mix(v, w, c['track_width_m'])
        if abs(v) < 1e-3 and abs(w) > 1e-3:
            # turn on the spot: small pulses don't turn a skid-steer rover (2026-12-15 run: 11 % of the asked
            # rotation; v1 commit 80cce13 had the same). Fixed offset, equal and opposite; the gyro tells Nav2 when to stop.
            off = c['pivot_offset_us']
            left, right = (-1.0, 1.0) if w > 0 else (1.0, -1.0)
            args = (1.0, c['neutral_us'], off, off)
        else:
            args = (c['max_wheel_speed_mps'], c['neutral_us'], c['min_offset_us'], c['max_offset_us'])
        return speed_to_pulse(right, *args, c['invert_right']), speed_to_pulse(left, *args, c['invert_left'])

    def _on_cmd(self, msg):
        now = time.monotonic()
        if now - self._start < self.cfg['arm_time_s']:
            return   # still arming: stay at neutral
        with self._lock:
            self._last_cmd = now
            self._apply(*self._pulses(msg.linear.x, msg.angular.z))

    def _watchdog(self):
        n = self.cfg['neutral_us']
        with self._lock:
            stale = time.monotonic() - self._last_cmd > self.cfg['cmd_timeout_s']
            if stale and self._sent != (n, n):
                self._apply(n, n)
            elif self._serial is not None:
                self._serial.write(esc_frame(*self._sent))   # keep the STM32 watchdog fed

    def _apply(self, right_us, left_us):
        """Write only on change. Callers hold the lock (or are in __init__)."""
        if (right_us, left_us) == self._sent:
            return
        if self._serial is not None:
            self._serial.write(esc_frame(right_us, left_us))
        if self._gpio is not None:
            self._lg.tx_servo(self._gpio, self.cfg['right_gpio'], right_us, 50)
            self._lg.tx_servo(self._gpio, self.cfg['left_gpio'], left_us, 50)
        self._sent = (right_us, left_us)
        self._pub.publish(Int32MultiArray(data=[right_us, left_us]))

    def stop(self):
        n = self.cfg['neutral_us']
        if self._serial is not None:
            with self._lock:
                self._apply(n, n)
            self._serial.flush()
            self._serial.close()   # STM32 also goes neutral by itself 300 ms after the last frame
            self._serial = None
        if self._gpio is None:
            return
        with self._lock:
            self._apply(n, n)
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
