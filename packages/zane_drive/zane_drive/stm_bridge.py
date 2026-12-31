"""ROS 2 node: Pi side of the STM32 controller (operator 2026-12-17). Replaces esc_driver when drive:=stm.

The transmitter's CH6 sets the mode on the STM32 (~1000 OFF, ~1500 MANUAL, ~2000 AUTO). On a change the STM32
sends an event at once; on AUTO the Pi takes over. This node only matters in AUTO:
  /cmd_vel (planner Twist) -> drive frames at send_hz (also the keep-alive; the STM32 stops 300 ms after the last).
     straight (w == 0): the STM32 holds its heading; curving: yaw rate; v == 0, w != 0: pivot at pivot_us; never back.
  /servo_cmd (Int32MultiArray [tilt us, lift encoder value], 0 = release) -> servo frames (on change and every second).
  /turn_cmd (Float32, rad, + left) -> turn-by-angle on the STM32 (operator 2026-12-19): it turns that angle with its
     gyro at pivot_us and reports done; /turn_done (Float32MultiArray [asked, turned, ok 1/0]) is published then.
     While a turn runs, /cmd_vel is ignored (the turn's own frame is the keep-alive).
  /bucket_cmd (String EXCAVATE | DUMP) -> the bucket routine on the STM32 (operator 2026-12-22: its servo moves and
     drive run there); /bucket_done (String '<routine> OK|ABORT|JUMP|NOREPORT') when it ends (JUMP: done without the lift, its encoder jumped). While it runs, /cmd_vel and
     /servo_cmd wait; afterwards the servos are held where the routine left them (until the next /servo_cmd).
  Outside AUTO, or before the STM32 has armed, it sends stop frames.
From the STM32: acks (each command executed or refused: OK / NOTAUTO / FAILSAFE / BAD) and a 10 Hz status ->
  /stm/mode (String O/M/A), /stm/yaw (Float32 rad), /esc/pulse_us (Int32MultiArray [right, left]),
  /stm/serial (String 'ms=..,mode=..,yaw=..,...', once a second everything the STM32 measures, operator 2026-12-29),
  /stm/tilt (Float32MultiArray [nose up, left side up] rad, 50 Hz), /stm/channels (Int32MultiArray, receiver CH1-14 in us, 0 = lost), logs. Every line also goes to stm_link.SHOWN for the dashboard.
When the STM32 restarts in the middle of a run, its heading begins at 0 again: /stm/yaw goes on where it was, and the turn or routine it was in the middle of is over.
From the XIAO on USB (battery.py): the TF-Luna's distances -> /luna_raw, for camera_hazards; the data logger -> /battery (String 'volts=..,amps=..,wh=..', five times a second). battery_ref_v > 0: the powers for driving and turning
  grow as the battery empties, so the motors get the same voltage; /esc/pulse_us stays as if they did not (the speed is worked out from it).
enabled=false (motors:=false): only stop frames, so nothing moves whatever the switch says.
"""
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray, String

from zane_drive import battery, state, stm_link


class StmBridge(state.Steady, Node):
    def __init__(self):
        super().__init__('stm_bridge')
        p = {'enabled': False, 'port': '/dev/ttyAMA0', 'baud': 115200, 'send_hz': 20.0, 'cmd_timeout_s': 0.5,
             'pivot_us': 236, 'max_drive_us': 300, 'min_drive_us': 60, 'pivot_min_w': 0.3, 'allow_reverse': False,
             'require_gyro_cal': True, 'bucket_wait_s': 60.0, 'battery_ref_v': 0.0, 'keep_state': False,
             'kp_head': 2.0, 'kff_rate': 75.0, 'kp_rate': 45.0, 'ki_rate': 25.0, 'i_max': 120.0, 'w_max': 1.2}
        for k, v in p.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in p}
        import serial
        self.ser = serial.Serial(self.cfg['port'], self.cfg['baud'], timeout=0.05)
        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0)
        self.cmd_time = 0.0
        self.servo_sent = None
        self.servo_time = 0.0
        self.seq = 0
        self.status = None
        # known from before if this program was started again in the middle of a run: the STM32's last ms and yaw, how much /stm/yaw is ahead of it, the pose of
        # the bucket and the routine that was running
        self.was = {'ms': 0, 'yaw': 0.0, 'ahead': 0.0, **(state.load('yaw') if self.cfg['keep_state'] else {})}
        self.was_t, self.servo, going_on = 0.0, tuple(self.was.pop('servo', (0, 0))), self.was.pop('bucket', None)
        self.born = time.monotonic()
        self.need_gains = True
        self.last_ack = None
        self.refused = 0
        self.last_event = None
        self.mode_pub = self.create_publisher(String, 'stm/mode', 10)
        self.yaw_pub = self.create_publisher(Float32, 'stm/yaw', 10)
        self.serial_pub = self.create_publisher(String, 'stm/serial', 10)
        self.tilt_pub = self.create_publisher(Float32MultiArray, 'stm/tilt', 20)
        self.pulse_pub = self.create_publisher(Int32MultiArray, 'esc/pulse_us', 10)
        self.ch_pub = self.create_publisher(Int32MultiArray, 'stm/channels', 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_subscription(Int32MultiArray, 'servo_cmd', self._on_servo, 10)
        self.turn = None              # active turn: {'id', 'angle', 't'}
        # the STM32 keeps the last turn id across Pi runs and treats a repeat as a keep-alive, so starting at 1 every
        # run skipped the first turn (run A 2026-12-19, agy item 1): start from the clock, unique per run
        self.turn_id = (int(time.time()) % 1_000_000) * 1000
        self.no_cmd_since = None      # heartbeat: AUTO, no turn running, and no /cmd_vel arriving
        self.turn_pub = self.create_publisher(Float32MultiArray, 'turn_done', 10)
        self.create_subscription(Float32, 'turn_cmd', self._on_turn, 10)
        self.bucket = going_on        # active bucket routine: {'id', 'routine', 't'}. The STM32 repeats the report to the same id
        self.bucket_id = (int(time.time()) % 1_000_000) * 1000   # unique per run, as the turn ids
        self.bucket_pub = self.create_publisher(String, 'bucket_done', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))    # also for who comes later
        self.create_subscription(String, 'bucket_cmd', self._on_bucket, 10)
        self.battery_pub = self.create_publisher(String, 'battery', 10)
        self.volts, self.volts_t = None, -9.0
        luna_pub = self.create_publisher(String, 'luna_raw', 20)
        battery.Reader(self._on_battery, self.get_logger().info, lambda text: luna_pub.publish(String(data=text))).start()
        self.create_timer(1.0 / self.cfg['send_hz'], self._send)
        threading.Thread(target=self._read, daemon=True).start()
        self.get_logger().warn(f"stm_bridge on {self.cfg['port']}: "
                               + ('MOTORS ENABLED (moves only in AUTO on the transmitter)' if self.cfg['enabled']
                                  else 'dry run (stop frames only)'))

    def _on_battery(self, d):
        stm_link.show(battery.frame(d))
        self.battery_pub.publish(String(data=battery.text(d)))
        now, v = time.monotonic(), d['volts']
        self.volts = v if self.volts is None or now - self.volts_t > 3.0 else self.volts + 0.1 * (v - self.volts)      # over 2 s: the motors pull it down for moments
        self.volts_t = now

    def _factor(self):
        return battery.effort_factor(self.cfg['battery_ref_v'], self.volts if time.monotonic() - self.volts_t < 3.0 else None)

    def _on_cmd(self, m):
        with self.lock:
            self.cmd = (m.linear.x, m.angular.z)
            self.cmd_time = time.monotonic()

    def _on_servo(self, m):
        if len(m.data) == 2:
            with self.lock:
                self.servo = (int(m.data[0]), int(m.data[1]))

    def _on_turn(self, m):
        with self.lock:
            self.turn_id += 1
            self.turn = {'id': self.turn_id, 'angle': float(m.data), 't': time.monotonic()}
        self.get_logger().info(f'turn {self.turn_id}: {m.data * 57.3:+.0f} deg')

    def _on_bucket(self, m):
        routine = m.data.strip().upper()
        if routine not in ('EXCAVATE', 'DUMP'):
            self.get_logger().error(f'bucket_cmd: unknown routine {m.data!r} (EXCAVATE | DUMP)')
            return
        with self.lock:
            self.bucket_id += 1
            self.bucket, self.was_t = {'id': self.bucket_id, 'routine': routine, 't': time.monotonic()}, 0.0
        self.get_logger().info(f'bucket {self.bucket_id}: {routine}')

    def _bucket_over(self, result):
        b = self.bucket
        self.bucket, self.was_t = None, 0.0          # to be kept at once
        if b is not None:
            self.bucket_pub.publish(String(data=f"{b['routine']} {result}"))

    def _turn_over(self, turned, ok):
        t = self.turn
        self.turn = None
        if t is not None:
            self.turn_pub.publish(Float32MultiArray(data=[t['angle'], float(turned), 1.0 if ok else 0.0]))

    def _write(self, data):
        try:
            self.ser.write(data)
        except Exception as e:      # noqa: BLE001  (a serial hiccup must not kill the timer)
            self.get_logger().error(f'serial write: {e}', throttle_duration_sec=2.0)

    def _next(self):
        self.seq = (self.seq + 1) % 100000
        return self.seq

    def _send(self):
        c, k = self.cfg, self._factor()
        power = lambda us: min(int(round(us * k)), max(c['max_drive_us'], us))
        with self.lock:
            v, w = self.cmd
            stale = time.monotonic() - self.cmd_time > c['cmd_timeout_s']
            st, ack, servo = self.status, self.last_ack, self.servo
        if self.need_gains and st is not None:
            self._write(stm_link.gains(self._next(), c['kp_head'], c['kff_rate'], c['kp_rate'], c['ki_rate'],
                                       c['i_max'], c['w_max']))
            self.need_gains = False
        auto_armed = st is not None and st['mode'] == 'A' and not st['failsafe'] and ack != 'FAILSAFE'
        if auto_armed and c['require_gyro_cal'] and not st['calibrated']:
            # 2026-12-22 run 01:04: the STM32 gyro failed its power-on calibration (rover moved during it); every turn and
            # heading hold went wrong (gyro/yalio ratio -0.33). Never drive on an uncalibrated gyro: stop until it is.
            auto_armed = False
            self.get_logger().error('STM32 gyro NOT calibrated: holding the rover (keep it still ~1 s; if it stays, '
                                    'power-cycle the STM32 with the rover still)', throttle_duration_sec=5.0)
        with self.lock:
            bucket = self.bucket
        if bucket is not None:
            if st is not None and st['mode'] != 'A':
                with self.lock:
                    self._bucket_over('ABORT')      # left AUTO: the STM32 aborted it
            elif time.monotonic() - bucket['t'] > c['bucket_wait_s']:
                with self.lock:
                    self._bucket_over('NOREPORT')   # no report at all: give up, stop below
                self.get_logger().warn(f"bucket {bucket['id']}: no report from the STM32, stopping")
            elif c['enabled'] and auto_armed:
                self._write(stm_link.bucket(self._next(), bucket['id'], bucket['routine'][0]))
                return                               # the routine's frame is the keep-alive; cmd_vel and servos wait
        with self.lock:
            turn = self.turn
        if turn is not None:
            if not (c['enabled'] and auto_armed) and st is not None and st['mode'] != 'A':
                with self.lock:
                    self._turn_over(0.0, False)      # left AUTO: the STM32 aborted it
            elif time.monotonic() - turn['t'] > abs(turn['angle']) / 0.3 + 3.0:
                with self.lock:
                    self._turn_over(0.0, False)      # no report at all: give up, stop below
                self.get_logger().warn(f"turn {turn['id']}: no report from the STM32, stopping")
            elif c['enabled'] and auto_armed:
                self._write(stm_link.turn(self._next(), turn['id'], power(c['pivot_us']), turn['angle']))
                return                               # the turn frame is the keep-alive; cmd_vel waits
        # heartbeat (agy item 1): run B 2026-12-19 got no /cmd_vel at all from the collision monitor and only pivoted;
        # say so loudly instead of silently standing (report only, the stop below is unchanged)
        if c['enabled'] and st is not None and st['mode'] == 'A' and stale:
            if self.no_cmd_since is None:
                self.no_cmd_since = time.monotonic()
            elif time.monotonic() - self.no_cmd_since > 2.0:
                self.get_logger().error(f'no /cmd_vel for {time.monotonic() - self.no_cmd_since:.0f} s in AUTO: '
                                        'is the collision monitor passing commands?', throttle_duration_sec=5.0)
        else:
            self.no_cmd_since = None
        if not c['enabled'] or stale or not auto_armed:
            v, w = 0.0, 0.0           # stop; in AUTO this also re-arms the STM32 after a failsafe
        mode, effort, arg = stm_link.twist_to_cmd(v, w, c['pivot_us'], c['max_drive_us'], c['min_drive_us'],
                                                  c['pivot_min_w'], c['allow_reverse'])
        self._write(stm_link.cmd(self._next(), mode, power(effort), arg))
        now = time.monotonic()
        if c['enabled'] and st is not None and st['mode'] == 'A' and \
                (servo != self.servo_sent or now - self.servo_time > 1.0):
            self._write(stm_link.servos(self._next(), *servo))
            self.servo_sent, self.servo_time = servo, now

    def _read(self):
        line_in = state.guard(self, self._line, most=10 ** 9)         # it is the only one that listens to the STM32: never the end
        while rclpy.ok():
            try:
                line = self.ser.readline()
            except Exception as e:      # noqa: BLE001
                self.get_logger().error(f'serial read: {e}', throttle_duration_sec=2.0)
                time.sleep(0.1)
                continue
            stm_link.show(line)          # all of them: parse() leaves out the lift encoder's
            line_in(line)

    def _line(self, line):
        """One line from the STM32."""
        msg = stm_link.parse(line) if line else None
        if msg is None:
            return
        kind, d = msg
        if kind == 'D':
            with self.lock:
                if self.turn is not None and d['id'] == self.turn['id']:
                    self.get_logger().info(f"turn {d['id']} {d['result']}: turned {d['turned'] * 57.3:+.1f} deg")
                    self._turn_over(d['turned'], d['result'] == 'OK')
            return
        if kind == 'X':
            with self.lock:
                if self.bucket is not None and d['id'] == self.bucket['id']:
                    self.get_logger().info(f"bucket {d['id']} {self.bucket['routine']} {d['result']}: servos held "
                                           f"at tilt {d['tilt_us']} us / lift {d['lift']}")
                    self.servo = (d['tilt_us'], d['lift'])   # keep the bucket where the routine left it
                    self._bucket_over(d['result'])
            return
        if kind == 'E':
            name = {'O': 'OFF', 'M': 'MANUAL', 'A': 'AUTONOMY: Pi in command'}[d['mode']]
            if d['mode'] != self.last_event:
                self.get_logger().warn(f'STM32 switched to {name}')
                self.last_event = d['mode']
            self.mode_pub.publish(String(data=d['mode']))
            return
        if kind == 'T':
            self.tilt_pub.publish(Float32MultiArray(data=list(d)))
            return
        if kind == 'S':
            self.serial_pub.publish(String(data=d))
            return
        if kind == 'R':
            self.ch_pub.publish(Int32MultiArray(data=d['ch']))
            return
        if kind == 'A':
            with self.lock:
                self.last_ack = d['result']
            if d['result'] in ('OK', 'NOTAUTO'):
                return
            self.refused += 1
            self.get_logger().warn(f"STM32 refused command {d['seq']}: {d['result']} ({self.refused} so far)",
                                   throttle_duration_sec=1.0)
            return
        prev, was = self.status, self.was
        if d['ms'] < was['ms']:
            self.need_gains = True        # the STM32 restarted: send the gains again
            self.get_logger().warn('STM32 restarted')
            was['ahead'] += was['yaw'] - d['yaw']
            with self.lock:
                self._turn_over(0.0, False)
                self._bucket_over('ABORT')         # with the same id it would begin anew, from where the rover stands now
        with self.lock:
            self.status = d
        was.update(ms=d['ms'], yaw=d['yaw'])
        if self.cfg['keep_state'] and time.monotonic() - self.was_t > 0.5:
            self.was_t = time.monotonic()
            state.save('yaw', **was | {'servo': self.servo, 'bucket': self.bucket, 'born': self.born})
        if prev is None or (prev['mode'], prev['rx'], prev['failsafe'], prev['calibrated'], prev['i2c_error']) != \
                (d['mode'], d['rx'], d['failsafe'], d['calibrated'], d['i2c_error']):
            name = {'O': 'OFF', 'M': 'MANUAL', 'A': 'AUTO'}.get(d['mode'], d['mode'])
            self.get_logger().info(f"STM32: mode {name}, receiver {'ok' if d['rx'] else 'LOST'}, "
                                   f"pi_failsafe={d['failsafe']}, gyro_calibrated={d['calibrated']}, "
                                   f"i2c_error={d['i2c_error']}")
        self.mode_pub.publish(String(data=d['mode']))
        self.yaw_pub.publish(Float32(data=float(d['yaw'] + was['ahead'])))
        # the topic keeps forward = below 1500 (forward_avoid, gyro_odom, old bags); the ESCs are the other way since 2026-12-26
        k = self._factor()
        self.pulse_pub.publish(Int32MultiArray(data=[round(1500 - (d[q] - 1500) / k) for q in ('right_us', 'left_us')]))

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
