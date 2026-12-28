"""Flash the STM32 from the Pi (zane-run stopped):  python3 bench/stm_flash.py firmware.bin
Start it FIRST, then set BOOT0 high and press reset: it sends the boot loader's hello without a pause, because other traffic on its pins makes it listen
elsewhere (stm32flash alone, after a reset, failed every time). After FLASHED: BOOT0 low and reset."""
import os
import subprocess
import sys
import time

BAUD = '57600'


def answered(end):
    import serial
    with serial.Serial('/dev/ttyAMA0', int(BAUD), parity='E', timeout=0.02) as s:
        while time.time() < end:
            s.write(b'\x7f')
            if s.read(1) == b'\x79':
                time.sleep(0.05)
                s.reset_input_buffer()
                s.write(b'\x7f\x7f')
                if s.read(1) == b'\x1f':                  # refuses nonsense: it is the boot loader, not noise
                    return True
    return False


if __name__ == '__main__':
    path = sys.argv[1]
    size, end = os.path.getsize(path), time.time() + 900
    assert 20000 < size < 200000 and open(path, 'rb').read(8)[3] == 0x20, f'{path} is no STM32 firmware'           # starts with the stack's address in RAM
    print('ready: BOOT0 high, then reset', flush=True)
    while answered(end):
        print('boot loader answered', flush=True)
        for _ in range(3):
            r = subprocess.run(['timeout', '120', 'stm32flash', '-b', BAUD, '-w', path, '-v', '-n', '20', '-S', f'0x08000000:{size}', '-g', '0x08000000', '/dev/ttyAMA0'],
                               capture_output=True, text=True)
            last = [x for x in (r.stdout + r.stderr).replace('\r', '\n').split('\n') if x.strip()][-2:]
            print('flash', r.returncode, '|', ' | '.join(last), flush=True)
            if r.returncode == 0:
                sys.exit(print('FLASHED and verified. Now BOOT0 low and reset'))
            if 'init device' in ' '.join(last):
                break
    sys.exit('not flashed in 15 minutes')
