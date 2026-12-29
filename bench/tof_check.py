"""Live distances of the TF-Luna and the two VL53L0X, on the Pi:  python3 ~/zane-v2/bench/tof_check.py [seconds]    (Ctrl+C ends it)
Only reads, moves nothing; works with any of the three connected. Wiring (2026-12-29): TF-Luna 1 -> pin 2 (5 V), 2 -> pin 7, 3 -> pin 29, 4 -> pin 30 (/dev/ttyAMA2, dtoverlay=uart2-pi5).
VL53L0X: 3.3 V, SDA pin 3, SCL pin 5, XSHUT left pin 11, right pin 13."""
import sys
import time

XSHUT = {'left': (17, 0x30), 'right': (27, 0x31)}             # GPIO, address it gets here (both start with 0x29, also after every power-off)


def luna(buf):
    """(cm, strength) of the last whole frame in the bytes, or None: 59 59 distL distH strengthL strengthH tempL tempH sum"""
    for i in range(len(buf) - 9, -1, -1):
        f = buf[i:i + 9]
        if f[0] == f[1] == 0x59 and sum(f[:8]) & 255 == f[8]:
            return f[2] | f[3] << 8, f[4] | f[5] << 8


def luna_text(r):
    if r is None:
        return 'nothing'
    cm, strength = r
    return f'{cm:4d} cm, strength {strength}' + (' TOO WEAK' if strength < 100 else ' TOO BRIGHT' if strength == 65535 else ' too near' if cm < 20 else '')


_chip = []


def open_vl(say=print):
    import adafruit_vl53l0x
    import lgpio
    from adafruit_extended_bus import ExtendedI2C
    if _chip:
        lgpio.gpiochip_close(_chip.pop())                    # again after a fault: lets the pins go
    _chip.append(lgpio.gpiochip_open(4))
    chip, bus, out = _chip[0], ExtendedI2C(1), {}
    for gpio, _ in XSHUT.values():
        lgpio.gpio_claim_output(chip, gpio, 0)                # all asleep
    time.sleep(0.05)
    for name, (gpio, address) in XSHUT.items():
        lgpio.gpio_free(chip, gpio)
        lgpio.gpio_claim_input(chip, gpio)                    # let go, the board pulls it up itself: 3.3 V may be too much for this pin
        time.sleep(0.05)
        try:
            s = adafruit_vl53l0x.VL53L0X(bus, io_timeout_s=0.5)
            s.set_address(address)
            s.measurement_timing_budget = 33000
            s.start_continuous()
            out[name] = s
        except Exception as e:
            say(f'VL53L0X {name}: not found ({e})')
            lgpio.gpio_free(chip, gpio)
            lgpio.gpio_claim_output(chip, gpio, 0)            # asleep again, or it could answer in place of the next one
    return out


def main():
    import serial
    end = time.time() + (float(sys.argv[1]) if len(sys.argv) > 1 else 1e9)
    vl = open_vl()
    with serial.Serial('/dev/ttyAMA2', 115200, timeout=0) as port:
        while time.time() < end:
            port.reset_input_buffer()
            time.sleep(0.25)
            line = [f'TF-Luna {luna_text(luna(port.read(400)))}']
            for name in XSHUT:
                try:
                    mm = vl[name].range if name in vl else None
                    line.append(f'{name} ' + ('nothing' if mm is None else 'no echo' if mm >= 8000 else f'{mm / 10:.0f} cm'))
                except Exception as e:
                    line.append(f'{name} read error ({type(e).__name__})')
            print(' | '.join(line), flush=True)


if __name__ == '__main__':
    good = bytes([0x59, 0x59, 45, 1, 0x10, 2, 0, 8])
    good += bytes([sum(good) & 255])
    assert luna(b'\x01\x59' + good + good[:5]) == (301, 528) and luna(good[:-1] + b'\x00') is None
    try:
        main()
    except KeyboardInterrupt:
        pass
