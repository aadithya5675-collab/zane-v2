"""So that no failure ends the run (operator 2026-12-30). guard(): one bad message does not end a program. save(), load(): what a program needs to go on where it
was when it ended in the middle of a run and the launch file started it again (respawn). It is in the Pi's memory, not on the card, so gone with the power, and
auto_launcher deletes it once the operator has taken over: the next run then begins where the rover stands. Off unless the launch file sets keep_state."""
import json
import os
import shutil
import time
import traceback

DIR = '/dev/shm/zane'
KEEP_S = 120.0        # older than this it says nothing about where the rover is


def guard(node, callback, stop=lambda: None, most=13):
    """callback, but a fault in it is only logged, stop() called, and the next message is a new chance. After more than `most` in a row, a second of scans, it does end the program."""
    bad = 0

    def run(*m):
        nonlocal bad
        try:
            callback(*m)
            bad = 0
        except Exception:
            bad += 1
            stop()
            if bad > most:
                raise
            node.get_logger().error('fault, going on: ' + traceback.format_exc(), throttle_duration_sec=1.0)
    return run


def again(node, loop):
    """For a thread: loop(), and after a fault, which is logged, once more a second later."""
    while node.context.ok():
        try:
            return loop()
        except Exception:
            node.get_logger().error('fault, going on: ' + traceback.format_exc(), throttle_duration_sec=1.0)
            time.sleep(1.0)


class Steady:
    """Before Node in the bases of a program: all its callbacks are guard()ed."""
    def create_subscription(self, kind, topic, callback, *args, **more):
        return super().create_subscription(kind, topic, guard(self, callback), *args, **more)

    def create_timer(self, period, callback, *args, **more):
        return super().create_timer(period, guard(self, callback), *args, **more)


def save(name, **what):
    try:
        os.makedirs(DIR, exist_ok=True)
        with open(f'{DIR}/{name}.new', 'w') as f:
            json.dump(dict(what, t=time.monotonic()), f)          # the same clock for all programs until the Pi is switched off
        os.replace(f'{DIR}/{name}.new', f'{DIR}/{name}')          # never half a file
    except OSError:
        pass


def load(name):
    """What was saved last and how many seconds ago ('ago'), or {} when there is nothing fresh."""
    try:
        with open(f'{DIR}/{name}') as f:
            d = json.load(f)
        d['ago'] = time.monotonic() - d.pop('t')
        return d if 0.0 <= d['ago'] < KEEP_S else {}
    except (OSError, ValueError, KeyError):
        return {}


def there(name):
    return os.path.exists(f'{DIR}/{name}')


def clear():
    shutil.rmtree(DIR, ignore_errors=True)
