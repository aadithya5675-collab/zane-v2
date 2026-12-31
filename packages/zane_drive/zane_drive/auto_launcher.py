"""Boot-time launcher (operator 2026-12-18): the Pi idles until the STM32 reports AUTO, then starts the run.

Idle: listens on the UART (read only) for the STM32's status/event frames and shows every line to the dashboard (stm_link.show), the data logger's too
(battery.py). Light: no ROS, no lidar.
CH6 at AUTO for auto_confirm_s -> start `ros2 launch zane_bringup run.launch.py <run_args>` (the simple lidar run
through the STM32, motors enabled, bag recorded). The run's stm_bridge then owns the UART.
Running: watches /stm/mode from the bridge. Taken out of AUTO by hand for stop_after_s -> stop the whole run, back to idle.
The STM32 already refuses Pi commands outside AUTO, so stopping is for CPU and one bag per AUTO run.
Nothing else ends a run (operator 2026-12-30, "we have only one chance"): a lost radio only makes the rover stand, a run that dies is started again
and goes on where it was (state.py), a lidar or a brake that hangs is ended, and its launch file starts it again.
Run from systemd (zane-run.service).
Extra launch arguments (operator 2026-12-20, e.g. the route) come from RUN_ARGS_FILE, one per line or space-separated,
read at each AUTO start; no file = the plain simple run as before. Example file content:
    memory:=true
    route:=5.5,0;5.5,4.5,5;back
"""
import os
import shlex
import shutil
import signal
import subprocess
import sys
import time

from zane_drive import battery, state, stm_link

PORT = '/dev/ttyAMA0'
RUN = ['ros2', 'launch', 'zane_bringup', 'run.launch.py', 'motors:=true', 'nav:=false', 'explore:=false',
       'simple:=true', 'stm:=true', 'keep:=true']
AUTO_CONFIRM_S = 0.5      # CH6 must stay at AUTO this long (the 3-position switch passes through MANUAL)
STOP_AFTER_S = 3.0        # out of AUTO this long -> stop the run
STARTUP_GRACE_S = 20.0    # after starting, wait this long for the bridge's first /stm/mode before judging
RADIO_S = 60.0            # without the transmitter the STM32 stands still; back within this time, the run goes on
SILENT_S = 15.0           # nothing at all from the bridge for this long -> the run is started again
SCAN_S = 6.0              # no scan for this long -> the lidar's program hangs
BRAKE_S = 5.0             # speed is asked for all this time and nothing comes through -> the brake hangs (16:52 on 30 December)
FREE_B = 2e9              # less room than this on the card -> no recording
LOG = os.path.expanduser('~/zane_run.log')
RUN_ARGS_FILE = os.path.expanduser('~/.zane/run_args')
IN_A_RUN = os.path.expanduser('~/.zane/in_a_run')      # there from the start of a run to its end by hand


def run_cmd():
    """RUN + the extra arguments in RUN_ARGS_FILE (read each time, so editing it changes the next run)."""
    try:
        with open(RUN_ARGS_FILE) as f:
            extra = shlex.split(f.read(), comments=True)
    except FileNotFoundError:
        extra = []
    return RUN + extra


def card_ok():
    """Can the card be written, and is there room for a recording?"""
    home = os.path.expanduser('~')
    return os.access(home, os.W_OK) and shutil.disk_usage(home).free > FREE_B


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def wait_for_auto(moved=True):
    """Block until the STM32 has reported AUTO for AUTO_CONFIRM_S. Reopens the port if it fails. moved False: a run was cut off, so only while it is known where
    the rover stands (state.py), or once the switch was moved: elsewhere than at the start the route would end in the glass."""
    import serial
    since = told = None
    while True:
        try:
            with serial.Serial(PORT, 115200, timeout=0.2) as ser:
                while True:
                    line = ser.readline()
                    stm_link.show(line)          # all of them: parse() leaves out the lift encoder's
                    msg = stm_link.parse(line)
                    if msg is None or msg[0] not in ('M', 'E'):
                        continue
                    if msg[1]['mode'] == 'A':
                        since = since or time.monotonic()
                        if time.monotonic() - since >= AUTO_CONFIRM_S:
                            if moved or state.load('route'):
                                return
                            told = told or log('a run was cut off and it is not known where the rover stands: put it to the start and move CH6 out of AUTO and back') or True
                    else:
                        since = None
                        if msg[1]['mode'] == 'M':       # by hand: whatever ran before is over
                            moved = True
                            state.clear()
        except Exception as e:      # noqa: BLE001  (port busy or gone: retry)
            log(f'UART: {e}; retrying')
            time.sleep(2.0)


def stop_run(proc):
    pg = proc.pid                       # its own group (start_new_session)
    if proc.poll() is None:
        os.killpg(pg, signal.SIGINT)    # ros2 launch shuts its nodes down on SIGINT (the bridge sends stop frames)
        try:
            proc.wait(timeout=15)
        except subprocess.TimeoutExpired:
            os.killpg(pg, signal.SIGTERM)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(pg, signal.SIGKILL)
        time.sleep(1.0)
    try:
        os.killpg(pg, signal.SIGKILL)  # what the launch left behind, all of it if it died itself: a second bridge would fight the first for the UART
    except ProcessLookupError:
        pass


class Watch:
    """Is the run over, and does one of its programs hang? By what is heard of it, times in s."""
    def __init__(self, now):
        self.heard = self.auto = now + STARTUP_GRACE_S       # the bridge needs a few s to come up
        self.out = None                                      # since when it is out of AUTO by hand
        self.last_scan = self.held = None                    # since when speed is asked for and nothing comes through

    def mode(self, now, m):
        self.heard = now
        if m == 'A':
            self.auto, self.out = now, None
        elif m == 'M':                                       # the switch goes through the middle, however fast; a lost radio or a restart is OFF at once
            self.out = self.out or now

    def over(self, now):
        """'hand', 'dead' or None"""
        if self.out is not None and now - self.out > STOP_AFTER_S or now - self.auto > RADIO_S:
            return 'hand'
        return 'dead' if now - self.heard > SILENT_S else None

    def scan(self, now):
        self.last_scan = now

    def asked(self, now, speed):
        self.held = (self.held or now) if speed else None

    def passed(self, now):
        self.held = None

    def hangs(self, now):
        """The program to end (its place, only it has that in its command line), or None"""
        if self.last_scan is not None and now - self.last_scan > SCAN_S:
            self.last_scan = None
            return 'sllidar_ros2/sllidar_node'
        if self.held is not None and now - self.held > BRAKE_S:
            self.held = None
            return 'nav2_collision_monitor/collision_monitor'
        return None


def watch_run(proc):
    """Return when the run is over: 'hand', 'dead', or 'exit' if it ended by itself."""
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    rclpy.init()
    node, clock = rclpy.create_node('auto_launcher'), time.monotonic
    w = Watch(clock())
    node.create_subscription(String, 'stm/mode', lambda m: w.mode(clock(), m.data), 10)
    node.create_subscription(LaserScan, 'scan_raw', lambda m: w.scan(clock()), qos_profile_sensor_data, raw=True)
    node.create_subscription(Twist, 'cmd_vel_raw', lambda m: w.asked(clock(), bool(m.linear.x or m.angular.z)), 10)
    node.create_subscription(Twist, 'cmd_vel', lambda m: w.passed(clock()), 10)
    try:
        while proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            if name := w.hangs(clock()):
                log(f'{name} hangs: ended, it is started again')
                subprocess.run(['pkill', '-KILL', '-f', name])
            if how := w.over(clock()):
                log({'hand': 'STM32 out of AUTO: stopping the run', 'dead': 'nothing from the bridge any more: starting the run again'}[how])
                return how
        log(f'run exited by itself (code {proc.returncode})')
        return 'exit'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    log('auto_launcher: idle, waiting for AUTO from the STM32 (transmitter CH6 high)')
    moved = not os.path.exists(IN_A_RUN)              # there: the Pi lost its power in the middle of a run, or this program ended
    while True:
        logger = battery.Reader(lambda d: stm_link.show(battery.frame(d)), log)
        logger.start()
        wait_for_auto(moved)
        logger.end = True                             # the run's bridge reads it from here on
        logger.join(2.0)
        ok, env = card_ok(), dict(os.environ)
        cmd = run_cmd()
        if not ok:                                    # a full or broken card must not keep it from driving
            cmd.append('record:=false')
            env['ROS_LOG_DIR'] = '/dev/shm/zane_log'
            log('the card is full or cannot be written: no recording')
        log('AUTO reported: starting the run: ' + ' '.join(cmd[4:]))
        with open(LOG if ok else os.devnull, 'a') as f:
            f.write(f'\n===== run started {time.strftime("%Y-%m-%d %H:%M:%S")}: {" ".join(cmd[4:])} =====\n')
            f.flush()
            proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True, env=env)
        if ok:
            os.makedirs(os.path.dirname(IN_A_RUN), exist_ok=True)
            open(IN_A_RUN, 'w').close()
        how = 'exit'
        try:
            how = watch_run(proc)
        finally:
            stop_run(proc)
            if how == 'hand':                         # else it goes on where it was
                state.clear()
                if os.path.exists(IN_A_RUN):
                    os.remove(IN_A_RUN)
        moved = how == 'hand' or not state.there('route')              # it never set off: it still stands at the start
        log('run stopped: idle again')
        time.sleep(1.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:                         # the service was stopped by hand
        state.clear()
        sys.exit(0)
