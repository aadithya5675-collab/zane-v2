"""Boot-time launcher (operator 2026-12-18): the Pi idles until the STM32 reports AUTO, then starts the run.

Idle: listens on the UART (read only) for the STM32's status/event frames and shows every line to the dashboard (stm_link.show). Light: no ROS, no lidar.
CH6 at AUTO for auto_confirm_s -> start `ros2 launch zane_bringup run.launch.py <run_args>` (the simple lidar run
through the STM32, motors enabled, bag recorded). The run's stm_bridge then owns the UART.
Running: watches /stm/mode from the bridge. Out of AUTO for stop_after_s (or the run dies) -> stop the whole run,
back to idle. The STM32 already refuses Pi commands outside AUTO, so stopping is for CPU and one bag per AUTO run.
Run from systemd (zane-run.service).
Extra launch arguments (operator 2026-12-20, e.g. the route) come from RUN_ARGS_FILE, one per line or space-separated,
read at each AUTO start; no file = the plain simple run as before. Example file content:
    memory:=true
    route:=5.5,0;5.5,4.5,5;back
"""
import os
import shlex
import signal
import subprocess
import sys
import time

from zane_drive import stm_link

PORT = '/dev/ttyAMA0'
RUN = ['ros2', 'launch', 'zane_bringup', 'run.launch.py', 'motors:=true', 'nav:=false', 'explore:=false',
       'simple:=true', 'stm:=true']
AUTO_CONFIRM_S = 0.5      # CH6 must stay at AUTO this long (the 3-position switch passes through MANUAL)
STOP_AFTER_S = 3.0        # out of AUTO this long -> stop the run
STARTUP_GRACE_S = 20.0    # after starting, wait this long for the bridge's first /stm/mode before judging
LOG = os.path.expanduser('~/zane_run.log')
RUN_ARGS_FILE = os.path.expanduser('~/.zane/run_args')


def run_cmd():
    """RUN + the extra arguments in RUN_ARGS_FILE (read each time, so editing it changes the next run)."""
    try:
        with open(RUN_ARGS_FILE) as f:
            extra = shlex.split(f.read(), comments=True)
    except FileNotFoundError:
        extra = []
    return RUN + extra


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def wait_for_auto():
    """Block until the STM32 has reported AUTO for AUTO_CONFIRM_S. Reopens the port if it fails."""
    import serial
    since = None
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
                            return
                    else:
                        since = None
        except Exception as e:      # noqa: BLE001  (port busy or gone: retry)
            log(f'UART: {e}; retrying')
            time.sleep(2.0)


def stop_run(proc):
    if proc.poll() is not None:
        return
    pg = os.getpgid(proc.pid)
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
        os.killpg(pg, signal.SIGKILL)  # anything the launch left behind in its group
    except ProcessLookupError:
        pass


def watch_run(proc):
    """Return when the run should stop: out of AUTO for STOP_AFTER_S, or the run exited."""
    import rclpy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('auto_launcher')
    st = {'mode': 'A', 'last_auto': time.monotonic() + STARTUP_GRACE_S}   # the bridge needs a few s to come up

    def on_mode(m):
        st['mode'] = m.data
        if m.data == 'A':
            st['last_auto'] = time.monotonic()
    node.create_subscription(String, 'stm/mode', on_mode, 10)
    try:
        while proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() - st['last_auto'] > STOP_AFTER_S:
                log(f"STM32 out of AUTO (mode {st['mode']}) for {STOP_AFTER_S:.0f} s: stopping the run")
                return
        log(f'run exited by itself (code {proc.returncode})')
    finally:
        node.destroy_node()
        rclpy.shutdown()


def main():
    log('auto_launcher: idle, waiting for AUTO from the STM32 (transmitter CH6 high)')
    while True:
        wait_for_auto()
        cmd = run_cmd()
        log('AUTO reported: starting the run: ' + ' '.join(cmd[4:]))
        with open(LOG, 'a') as f:
            f.write(f'\n===== run started {time.strftime("%Y-%m-%d %H:%M:%S")}: {" ".join(cmd[4:])} =====\n')
            f.flush()
            proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
        try:
            watch_run(proc)
        finally:
            stop_run(proc)
        log('run stopped: idle again')
        time.sleep(1.0)


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        sys.exit(0)
