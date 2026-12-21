"""Run one bucket routine on the STM32 straight over the UART (zane-run must be stopped), no ROS.
    python3 bench/bucket_run.py E|D
Checks AUTO + gyro calibrated, arms with a stop, sends $X (keep-alive 20 Hz) until #X, prints the servo/drive
pulses every 0.5 s. Any error or Ctrl-C: stop frames. Operator 2026-12-22."""
import sys
import time

import serial

from zane_drive import stm_link

routine = sys.argv[1].upper()
assert routine in ('E', 'D')
s = serial.Serial('/dev/ttyAMA0', 115200, timeout=0.02)
seq, st, done = 0, None, None


def nxt():
    global seq
    seq += 1
    return seq


def pump():
    global st, done
    while True:
        line = s.readline()
        if not line:
            return
        m = stm_link.parse(line)
        if m and m[0] == 'M':
            st = m[1]
        elif m and m[0] == 'X':
            done = m[1]
        elif m and m[0] == 'A' and m[1]['result'] != 'OK':
            print('ack', m[1])


try:
    t0 = time.time()
    while st is None and time.time() - t0 < 3:
        pump()
    if st is None or st['mode'] != 'A' or not st['calibrated'] or not st['rx']:
        sys.exit(f'not ready: {st}')
    for _ in range(5):                                   # arm: a stop re-arms the Pi failsafe
        s.write(stm_link.cmd(nxt(), 'S', 0, 0)); time.sleep(0.05); pump()
    bid = int(time.time()) % 1_000_000 * 1000 + 777
    t0, last = time.time(), 0.0
    print(f'start {routine} id {bid}')
    while done is None or done['id'] != bid:
        s.write(stm_link.bucket(nxt(), bid, routine)); time.sleep(0.05); pump()
        if st['mode'] != 'A':
            sys.exit(f'left AUTO: {st["mode"]}')
        if time.time() - last >= 0.5:
            last = time.time()
            print(f"{last - t0:5.1f}s tilt {st['tilt_us']} lift {st['lift_us']} right {st['right_us']} left {st['left_us']}")
        if time.time() - t0 > 40:
            sys.exit('no report in 40 s')
    print(f'{time.time() - t0:5.1f}s done: {done}')
finally:
    for _ in range(5):
        s.write(stm_link.cmd(nxt(), 'S', 0, 0)); time.sleep(0.05)
