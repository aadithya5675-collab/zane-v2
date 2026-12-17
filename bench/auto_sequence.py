"""Hard-coded AUTO test (operator 2026-12-17): no lidar yet. Waits for the STM32 to report AUTO (transmitter CH6 high),
then runs: forward 3 s, backward 3 s, turn left 3 s, turn right 3 s, stop. Flip CH6 out of AUTO to stop at once;
back into AUTO runs it again. Speeds: drive 178 us, turn on the spot 236 us (the operator's settings).

  python3 auto_sequence.py [/dev/ttyAMA0]       (not together with stm_bridge or stm_monitor: one UART user)
The STM32 executes each command with its gyro PID (straight = heading hold) and acks it; this prints what happens.
"""
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'packages', 'zane_drive'))
from zane_drive import stm_link  # noqa: E402

DRIVE_US, PIVOT_US = 178, 236
STEPS = [('forward', 'D', DRIVE_US, 0), ('backward', 'B', DRIVE_US, 0),
         ('left', 'P', PIVOT_US, 1000), ('right', 'P', PIVOT_US, -1000)]
STEP_S = 3.0
HZ = 20

state = {'mode': None, 'failsafe': True, 'ack': None, 'out': None, 'yaw': 0.0}
stop = threading.Event()


def reader(ser):
    while not stop.is_set():
        line = ser.readline()
        msg = stm_link.parse(line) if line else None
        if msg is None:
            continue
        kind, d = msg
        if kind == 'M':
            state['mode'], state['failsafe'] = d['mode'], d['failsafe']
            state['out'], state['yaw'] = (d['right_us'], d['left_us']), d['yaw']
        elif kind == 'E':
            state['mode'] = d['mode']
        elif kind == 'A':
            state['ack'] = d['result']


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def main():
    import serial
    ser = serial.Serial(sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyAMA0', 115200, timeout=0.05)
    threading.Thread(target=reader, args=(ser,), daemon=True).start()
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    seq = 0
    run_start = None           # time the sequence started in this AUTO period
    done = False
    last_step = None
    log('waiting for AUTO on the transmitter (CH6 high)')
    try:
        while not stop.is_set():
            t = time.monotonic()
            mode = state['mode']
            cmd = ('S', 0, 0)
            if mode != 'A':
                if run_start is not None or done:
                    log(f'left AUTO (mode {mode}): stopped')
                run_start, done, last_step = None, False, None
            elif not done:
                if run_start is None:
                    if not state['failsafe'] and state['ack'] == 'OK':
                        run_start = t           # the stop we sent armed it: start
                        log('AUTO: armed, starting the sequence')
                else:
                    k = int((t - run_start) // STEP_S)
                    if k < len(STEPS):
                        name, m, eff, arg = STEPS[k]
                        cmd = (m, eff, arg)
                        if k != last_step:
                            log(f'step {k + 1}/4: {name} ({m} {eff} us) | STM32 outputs {state["out"]}, '
                                f'yaw {state["yaw"] * 57.3:.1f} deg')
                            last_step = k
                    else:
                        done = True
                        log(f'sequence done: stopped | yaw {state["yaw"] * 57.3:.1f} deg (flip CH6 out of AUTO and back to repeat)')
                if state['ack'] in ('FAILSAFE', 'NOTAUTO', 'BAD') and run_start is not None and not done:
                    log(f'STM32 refused a command ({state["ack"]}): stopping')
                    done = True
            seq += 1
            ser.write(stm_link.cmd(seq, *cmd))
            time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - t)))
    finally:
        stop.set()
        for _ in range(5):
            seq += 1
            ser.write(stm_link.cmd(seq, 'S', 0, 0))
            time.sleep(0.02)
        log('exit: stop sent')


if __name__ == '__main__':
    main()
