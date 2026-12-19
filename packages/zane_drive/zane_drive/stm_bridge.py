"""ROS 2 node: Pi side of the STM32 controller (operator 2026-12-17). Replaces esc_driver when drive:=stm.

The transmitter's CH6 sets the mode on the STM32 (~1000 OFF, ~1500 MANUAL, ~2000 AUTO). On a change the STM32
sends an event at once; on AUTO the Pi takes over. This node only matters in AUTO:
  /cmd_vel (planner Twist) -> drive frames at send_hz (also the keep-alive; the STM32 stops 300 ms after the last).
     straight (w == 0): the STM32 holds its heading; curving: yaw rate; v == 0, w != 0: pivot at pivot_us; never back.
  /servo_cmd (Int32MultiArray [tilt_us, lift_us], 0 = release) -> servo frames (on change and every second).
  Outside AUTO, or before the STM32 has armed, it sends stop frames.
From the STM32: acks (each command executed or refused: OK / NOTAUTO / FAILSAFE / BAD) and a 10 Hz status ->
  /stm/mode (String O/M/A), /stm/yaw (Float32 rad), /esc/pulse_us (Int32MultiArray [right, left]),
  /stm/channels (Int32MultiArray, receiver CH1-6 in us, 0 = lost), logs.
enabled=false (motors:=false): only stop frames, so nothing moves whatever the switch says.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32, Int32MultiArray, String

from zane_drive import stm_link


class StmBridge(Node):
    def __init__(self):
        super().__init__('stm_bridge')
        p = {'enabled': False, 'port': '/dev/ttyAMA0', 'baud': 115200, 'send_hz': 20.0, 'cmd_timeout_s': 0.5,
             'pivot_us': 236, 'max_drive_us': 300, 'min_drive_us': 60, 'pivot_min_w': 0.3,
             'kp_head': 2.0, 'kff_rate': 75.0, 'kp_rate': 45.0, 'ki_rate': 25.0, 'i_max': 120.0, 'w_max': 1.2}
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in p}
        import serial
        self.ser = serial.Serial(self.cfg['port'], self.cfg['baud'], timeout=0.05)
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.servo = (0, 0)
        self.servo_sent = None
        self.servo_time = 0.0
        self.seq = 0
        self.status = None
        self.need_gains = True
        self.last_ack = None
        self.refused = 0
        self.last_event = None
        self.mode_pub = self.create_publisher(String, 'stm/mode', 10)
        self.yaw_pub = self.create_publisher(Float32, 'stm/yaw', 10)
        self.pulse_pub = self.create_publisher(Int32MultiArray, 'esc/pulse_us', 10)
        self.ch_pub = self.create_publisher(Int32MultiArray, 'stm/channels', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Int32MultiArray, 'servo_cmd', self._on_servo, 10)
        self.create_timer(1.0 / self.cfg['send_hz'], self._send)
        threading.Thread(target=self._read, daemon=True).start()
        self.get_logger().warn(f"stm_bridge on {self.cfg['port']}: "
                               + ('MOTORS ENABLED (moves only in AUTO on the transmitter)' if self.cfg['enabled']
                                  else 'dry run (stop frames only)'))

    def _on_cmd(self, m):
        with self.lock:
            self.cmd = (m.linear.x, m.angular.z)
            self.cmd_time = time.monotonic()

    def _on_servo(self, m):
        if len(m.data) == 2:
            with self.lock:
                self.servo = (int(m.data[0]), int(m.data[1]))

    def _write(self, data):
        try:
            self.ser.write(data)
        except Exception as e:      # noqa: BLE001  (a serial hiccup must not kill the timer)
            self.get_logger().error(f'serial write: {e}', throttle_duration_sec=2.0)

    def _next(self):
        self.seq = (self.seq + 1) % 100000
        return self.seq

    def _send(self):
        c = self.cfg
        with self.lock:
            v, w = self.cmd
            stale = time.monotonic() - self.cmd_time > c['cmd_timeout_s']
            st, ack, servo = self.status, self.last_ack, self.servo
        if self.need_gains and st is not None:
            self._write(stm_link.gains(self._next(), c['kp_head'], c['kff_rate'], c['kp_rate'], c['ki_rate'],
                                       c['i_max'], c['w_max']))
            self.need_gains = False
        auto_armed = st is not None and st['mode'] == 'A' and not st['failsafe'] and ack != 'FAILSAFE'
        if not c['enabled'] or stale or not auto_armed:
            v, w = 0.0, 0.0           # stop; in AUTO this also re-arms the STM32 after a failsafe
        mode, effort, arg = stm_link.twist_to_cmd(v, w, c['pivot_us'], c['max_drive_us'], c['min_drive_us'],
                                                  c['pivot_min_w'])
        self._write(stm_link.cmd(self._next(), mode, effort, arg))
        now = time.monotonic()
        if c['enabled'] and st is not None and st['mode'] == 'A' and \
                (servo != self.servo_sent or now - self.servo_time > 1.0):
            self._write(stm_link.servos(self._next(), *servo))
            self.servo_sent, self.servo_time = servo, now

    def _read(self):
        while rclpy.ok():
            try:
                line = self.ser.readline()
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f'serial read: {e}', throttle_duration_sec=2.0)
                time.sleep(0.1)
                continue
            msg = stm_link.parse(line) if line else None
            if msg is None:
                continue
            kind, d = msg
            if kind == 'E':
                name = {'O': 'OFF', 'M': 'MANUAL', 'A': 'AUTONOMY: Pi in command'}[d['mode']]
                if d['mode'] != self.last_event:
                    self.get_logger().warn(f'STM32 switched to {name}')
                    self.last_event = d['mode']
                self.mode_pub.publish(String(data=d['mode']))
                continue
            if kind == 'R':
                self.ch_pub.publish(Int32MultiArray(data=d['ch']))
                continue
            if kind == 'A':
                with self.lock:
                    self.last_ack = d['result']
                if d['result'] in ('OK', 'NOTAUTO'):
                    continue
                self.refused += 1
                self.get_logger().warn(f"STM32 refused command {d['seq']}: {d['result']} ({self.refused} so far)",
                                       throttle_duration_sec=1.0)
                continue
            prev = self.status
            with self.lock:
                self.status = d
            if prev is not None and d['ms'] < prev['ms']:
                self.need_gains = True        # the STM32 restarted: send the gains again
                self.get_logger().warn('STM32 restarted')
            if prev is None or (prev['mode'], prev['rx'], prev['failsafe'], prev['calibrated'], prev['i2c_error']) != \
                    (d['mode'], d['rx'], d['failsafe'], d['calibrated'], d['i2c_error']):
                name = {'O': 'OFF', 'M': 'MANUAL', 'A': 'AUTO'}.get(d['mode'], d['mode'])
                self.get_logger().info(f"STM32: mode {name}, receiver {'ok' if d['rx'] else 'LOST'}, "
                                       f"pi_failsafe={d['failsafe']}, gyro_calibrated={d['calibrated']}, "
                                       f"i2c_error={d['i2c_error']}")
            self.mode_pub.publish(String(data=d['mode']))
            self.yaw_pub.publish(Float32(data=float(d['yaw'])))
            self.pulse_pub.publish(Int32MultiArray(data=[d['right_us'], d['left_us']]))

    def stop(self):
        try:
            for _ in range(3):
                self.ser.write(stm_link.cmd(self._next(), 'S', 0, 0))
                time.sleep(0.02)
            self.ser.close()       # the STM32 also stops by itself 300 ms after the last frame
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
