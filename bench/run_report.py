"""One recorded run -> its map and a short brief (operator 2026-12-29), on the laptop:  train/.venv/Scripts/python bench/run_report.py bags/run_...
Writes report.json into the run's folder, with the possible issues found (`issues`); bench/dashboard.py shows it (Runs). Everything comes from the bag: the way is the rover's own count (gyro and motor
power), so it drifts, by 60 to 80 cm at worst in 10 simulated minutes. Places are in the route's frame: x ahead, y left of where AUTO started."""
import bisect
import json
import math
import re
import sys
import warnings
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'packages' / 'zane_drive'))
from zane_drive import tof  # noqa: E402
from zane_drive.goal import to_odom  # noqa: E402

CELL = 0.05
WORK = {'EXCAVATE': 'dig', 'DUMP': 'dump'}

# ---- the possible issues (operator 2026-12-29: the dashboard analyses every run). Limits, round numbers:
LIDAR_BLIND, LIDAR_WEAK, LIDAR_WINDOW = 0.05, 0.20, 10.0    # share of beams with an echo: evenings give 0.36-0.42, midday sun 0.00
DEAD_S = 2.5            # no drive command this long before AUTO ends: the program is gone (a working one: 0.1 s, worst pause 2 s)
SILENT_S = 5.0          # a sensor topic this long without a message (worst normal gap 2.4 s, at start-up)
MOVED = 10              # moves of the dig point: a run that went well has 1 to 3
DIG_AT = r'route: (?:no room to dig there, )?digging at \((-?[\d.]+), ([+-]?[\d.]+)\)'
WIDE_M = 1.2            # a camera mark this wide: craters are at most 0.5 m
CAM_GAP_S, CAM_GAPS = 5.0, 5                                # one long blind spell, or this many short ones
STUCK_APART_S = 15.0    # stuck signs closer together than this are one time
SHORT_DEG = 10          # a turn this much short (it may coast 9 past)
SLOW, SLOW_S = 1.3, 20.0                                    # a round 30 % and 20 s longer than the others
HELD_S = 3.0            # driving asked and nothing sent on (the emergency brake)
END_M = 0.6             # a round ends this far from the start by its own count: within 0.5 counts as reached
MAGNET = (40, 90)       # AS5600 gain with the magnet at the right distance
LIFT_OFF, LIFT_S = 90, 3.0
TILT_DEG = 15
ASTRAY_DEG, ASTRAY_M = 5.0, 2.0       # right in 16 runs: 0.1 to 1.7 degrees; set wrong by 16: 10 to 15 in the evening, 1 to 6 by midday, when the camera counts most of the way
FEW = 3                 # samples (1 a second) before a state counts: one can be a glitch
ENC_ERRORS = 5          # failed readings during one run; a single one is noise
LOW_V = 10.5            # 3 cells at 3.5 V while driving


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read(folder):
    """{topic: [(s, message)]}, s from the first message"""
    warnings.simplefilter('ignore')
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    want = {'/rosout', '/odom_gyro', '/scan', '/tf_static', '/camera/map', '/camera/status', '/cmd_vel', '/cmd_vel_raw', '/stm/mode', '/scan_raw', '/stm/serial', '/tof', '/luna', '/battery', '/stm/tilt', '/camera/dips', '/esc/pulse_us'}
    out = {k: [] for k in want}
    with AnyReader([folder], default_typestore=get_typestore(Stores.ROS2_JAZZY)) as bag:
        for c, t, raw in bag.messages(connections=[c for c in bag.connections if c.topic in want]):
            out[c.topic].append(((t - bag.start_time) / 1e9, bag.deserialize(raw, c.msgtype)))
        out['secs'] = (bag.end_time - bag.start_time) / 1e9
    return out


def clock(s):
    return f'{int(s) // 60}:{int(s) % 60:02d}'


def many(n, one, more=None):
    return f'{n} {one if n == 1 else more or one + "s"}'


def check_program(b, x, add):
    if sum(1 for _ in x.find(r'route from ', 'forward_avoid')) > 1:
        add('bad', x.find(r'route from ', 'forward_avoid')[1][0], 'The driving program started more than once.', 'It likely crashed and was started again.', 'Read ~/zane_run.log on the Pi for the error.')
    for key, name, todo in (('/scan', 'lidar', 'Check the lidar cable and power.'), ('/camera/status', 'camera program', 'Read ~/zane_run.log on the Pi for the error.'),
                            ('/odom_gyro', 'position program', 'Read ~/zane_run.log on the Pi for the error.')):
        ts = [t for t, _ in b.get(key, []) if t <= x.off]
        for a, z in zip(ts, ts[1:] + [x.off]):
            if a >= x.t0 and z - a > SILENT_S:
                add('bad', a, f'The {name} went silent at {x.clock(a)} for {z - a:.0f} s while AUTO was on.', 'It likely crashed, or its device dropped out.', todo)
                break
    if b.get('/stm/mode') and b['/stm/mode'][-1][1].data == 'A' and b['secs'] - b['/stm/mode'][-1][0] > SILENT_S:
        add('bad', x.off, f'The STM32 program went silent {b["secs"] - x.off:.0f} s before the recording ended, in AUTO.', 'The program or the serial line to the board likely stopped.', 'Read ~/zane_run.log on the Pi for the error.')
    cmds = [t for t, _ in b.get('/cmd_vel_raw', [])]
    scans = [t for t, _ in b.get('/scan', []) if t <= x.off]
    if not scans or x.off - scans[-1] > DEAD_S:
        return                                                  # no lidar, no commands: said above
    last = max((t for t in cmds if t <= x.off), default=None)
    if last is None and (b.get('/cmd_vel') or not (x.find(r'', 'forward_avoid') and x.off - x.t0 > 15.0)):      # an old bag without the topic
        return
    silent = x.off - (x.t0 if last is None else last)
    if silent > DEAD_S:
        x.dead = True
        add('bad', last, f'The driving program stopped {silent:.0f} s before AUTO was switched off' + ('.' if last is None else f', at {x.clock(last)}.') + ' The rover stood.',
            'The driving program likely crashed.', 'Read ~/zane_run.log on the Pi for the error.')


def check_lidar(b, x, add):
    scans = b.get('/scan_raw') or b.get('/scan', [])

    def shares(msgs):
        return np.array([(t, np.mean(np.isfinite(r := np.asarray(m.ranges, float)) & (r > 0.3) & (r < 8.0))) for t, m in msgs if x.t0 <= t <= x.off]).reshape(-1, 2)
    s = shares(scans)
    if not len(s):
        return
    mid = min(np.median(s[:, 1]), np.median(shares(b.get('/scan') or scans)[:, 1]) if b.get('/scan') else 1.0)
    if mid < LIDAR_WEAK:
        blind = mid < LIDAR_BLIND
        add('bad' if blind and (x.dead or x.never) else 'look', s[0, 0], f'The lidar saw {"almost nothing" if blind else "little"}: echoes in {mid * 100:.0f} % of its directions (normal is about 40 %).',
            'Likely strong sunlight, or open ground with nothing within 8 m.', 'Run in the evening or in shade; in sun only the camera watches, so check "Top speed with the camera on".')
        return
    parts = [(w[0, 0], np.median(w[:, 1])) for k in range(int((x.off - x.t0) // LIDAR_WINDOW) + 1)
             if len(w := s[(s[:, 0] - x.t0) // LIDAR_WINDOW == k])]
    weak = [t for t, v in parts if v < LIDAR_WEAK]
    if weak:
        add('look', weak[0], f'The lidar saw little for about {len(weak) * LIDAR_WINDOW:.0f} s, first at {x.clock(weak[0])}.', 'Likely open ground, see-through walls, or sun from one side.', 'Look at that place on the map and shade the lidar from the sun.')


def check_direction(b, x, add):
    """Turned on its mount, or its direction set wrong: then driving straight ahead looks like going sideways (31 December: 16 degrees, a whole day of runs)."""
    t = np.arange(x.t0, x.off, 0.5)
    if len(x.od) < 2 or len(t) < 2:
        return
    px, py, h = (np.interp(t, x.od[:, 0], x.od[:, k]) for k in (1, 2, 3))
    dx, dy, m = np.diff(px), np.diff(py), (h[1:] + h[:-1]) / 2
    ahead, left = np.cos(m) * dx + np.sin(m) * dy, np.cos(m) * dy - np.sin(m) * dx
    straight = (np.abs(np.diff(h)) < 0.03) & (ahead > 0.05)
    if ahead[straight].sum() < ASTRAY_M:
        return
    off = math.atan2(left[straight].sum(), ahead[straight].sum())
    if abs(off) > math.radians(ASTRAY_DEG):
        add('bad', t[0], f'Driving straight, it counted {abs(math.degrees(off)):.0f} degrees too far to the {"left" if off > 0 else "right"}: the direction of the lidar is set wrong.',
            'The lidar was turned on its mount, or its wall test found the wrong wall.', 'Repeat the wall test of the lidar with the front of the rover flat on a wall, then press "Set values".')


def check_dig_point(b, x, add):
    moves = x.find(DIG_AT, 'forward_avoid')
    if len(moves) - x.digs < MOVED:                       # one a round is the step to the next pit
        return
    why = 'Things marked over the dig area, likely false ones.'
    dig = next((q for q in x.plan if q['do'] == 'dig'), None)
    if x.marks and dig:
        near = [m for m in x.marks if math.dist(m['at'], (dig['x'], dig['y'])) < 2.0] or x.marks
        w = max(near, key=lambda m: m['width'])
        why = f'Likely false camera marks: one {w["width"]:.1f} m wide, {math.dist(w["at"], (dig["x"], dig["y"])):.1f} m from the dig point. Very dark parts of the picture can do this.'
    add('bad' if not x.digs else 'look', moves[0][0], f'The dig point was moved {len(moves)} times, first at {x.clock(moves[0][0])}' + (', and it never dug.' if not x.digs else '.'),
        why, 'Light up the dig area or remove what throws dark shadows there; you can also switch off "Picks another dig point when there is no room".')


def check_camera(b, x, add):
    seen = [(t, m.data) for t, m in b.get('/camera/status', []) if x.t0 + 5 < t <= x.off]
    if seen:
        spans, a = [], None
        for t, s in seen + [(seen[-1][0], 'ok')]:
            if not s.startswith('ok'):
                a = t if a is None else a
            elif a is not None:
                spans.append((a, t - a))
                a = None
        warned = [t for t, _ in x.find(r'camera not ok', 'forward_avoid') if t > x.t0 + 5]
        share = np.mean([s.startswith('ok') for _, s in seen])
        longest = max((d for _, d in spans), default=0.0)
        if share < 0.9 or longest >= CAM_GAP_S or len(warned) >= CAM_GAPS:
            first = min([t for t, d in spans if d >= 1.0] + warned, default=seen[0][0])
            late = sum('late frame' in s for _, s in seen)
            bad = 'bad' if share < 0.5 and not x.ends else 'look'
            if share >= 0.9 and longest < CAM_GAP_S:                 # pictures were good, only too old when needed
                add(bad, first, f'It paused {many(len(warned), "time")} because the newest camera picture was too old, first at {x.clock(first)}.',
                    'The Pi was likely too busy for a moment.', 'Check the Pi\'s power and cooling; "Stands still without a good picture for" sets how long it waits.')
            else:
                add(bad, first, f'The camera gave no good picture for {100 - share * 100:.0f} % of the time, longest {longest:.0f} s, first at {x.clock(first)}.',
                    'Pictures came too late: the Pi was likely too busy.' if late else 'The camera or its program likely paused.',
                    'Check the camera cable and the Pi\'s power and cooling; "Drops pictures older than" sets how late a picture may be.')
    wide = [m for m in x.marks if m['width'] > WIDE_M]
    if wide:
        w = max(wide, key=lambda m: m['width'])
        add('look', min(m['t'] for m in wide), f'The camera marked {many(len(wide), "thing")} too wide to be real, the widest {w["width"]:.1f} m, first at {x.clock(min(m["t"] for m in wide))}.',
            'Likely people\'s feet, very dark patches or a wall taken for a thing on the ground.', 'Keep people out of view and light the arena evenly.')
    shut = x.find(r'route: the craters leave no way', 'forward_avoid')
    if shut:
        add('look', shut[0][0], f'Craters left no way {many(len(shut), "time")}, first at {x.clock(shut[0][0])}; it drove across them.', 'Likely false or too wide crater marks.',
            'Lower "Extra room round what the camera saw", or raise "A crater is at least this big".')


def check_stuck(b, x, add):
    signs = [t for t, _ in x.find(r'not moving while driving|escape: (not moving|stuck there)|route: turn blocked')]
    times = [t for i, t in enumerate(signs) if not i or t - signs[i - 1] > STUCK_APART_S]
    if times:
        add('look', times[0], f'It got stuck {many(len(times), "time")}, first at {x.clock(times[0])}.', 'Likely soft ground, a low thing under the rover or too little power.',
            'Look at that place; if it is plain sand, raise "Least drive power".')
    short = []
    for t, m in x.find(r'turn done: asked ([+-]\d+) deg, turned ([+-]\d+) deg( \(not completed\))?', 'forward_avoid'):
        asked, got = int(m[1]), int(m[2]) * (1 if int(m[1]) >= 0 else -1)
        if m[3] or abs(asked) - got > SHORT_DEG:
            short.append((t, abs(asked), got))
    if short:
        t, asked, got = short[0]
        add('look', t, f'{many(len(short), "turn")} did not reach the angle, first at {x.clock(t)}: asked {asked} degrees, turned {got}.', 'Likely something in the way, or too little power to turn.',
            'Raise "Power for turning on the spot" if nothing was in the way.')
    tight = x.find(r'wedged \(|tight spot')
    if len(tight) >= FEW:
        add('look', tight[0][0], f'No room to turn {len(tight)} times, first at {x.clock(tight[0][0])}.', 'Things, or marks of things, stood close on both sides.',
            'Check the map there for marks that are not real; "Room all round while turning" sets the room.')


def check_rounds(b, x, add):
    far = [(t, math.hypot(a, s)) for t, a, s, through in x.ends if math.hypot(a, s) > END_M and not through]
    if far:
        gave = x.find(r'route: no way to waypoint')
        add('look', far[0][0], f'{many(len(far), "round")} ended more than {END_M * 100:.0f} cm from the start by its own count, the worst {max(d for _, d in far) * 100:.0f} cm.',
            'It gave the point up because something was in the way.' if gave else 'Likely it passed the goal line to one side of the start.',
            'Check the map near the start; "Gives a blocked point up when this near" sets this.' if gave else 'Look at the end of the way on the map; "A point counts as reached when it passes within" sets how near it must be.')
    if x.plan and not x.ends and x.by_hand:
        add('info', x.off, f'No round was finished: AUTO was switched off after {x.clock(x.off)}.', 'You stopped it with the transmitter.', 'Nothing to do if you meant to.')
    edges = [x.t0, *x.rounds]
    spans = list(zip(edges, edges[1:]))
    marks = [t for t, _ in x.find(r'bucket \d+:? (EXCAVATE|DUMP)', 'stm_bridge')]           # start and end of each dig and dump
    for i, (a, z) in enumerate(spans):
        others = [q - p for j, (p, q) in enumerate(spans) if j != i]
        if not others or z - a <= max(SLOW * np.median(others), np.median(others) + SLOW_S):
            continue

        def legs(p, q):
            cut = [p, *(t for t in marks if p < t < q), q]
            return np.diff(cut) if len(cut) == 6 else None
        mine, rest = legs(a, z), [v for j, (p, q) in enumerate(spans) if j != i and (v := legs(p, q)) is not None]
        where, why = '', 'The time of each part cannot be told apart.'
        if mine is not None and rest:
            extra = mine - np.median(rest, axis=0)
            k = int(np.argmax(extra))
            cut = [a, *(t for t in marks if a < t < z), z]
            where = f' The most extra time, {extra[k]:.0f} s, was in {("driving to the dig", "digging", "driving to the dump", "dumping", "driving back")[k]} ({mine[k]:.0f} s).'
            n = lambda pattern: sum(cut[k] <= t < cut[k + 1] for t, _ in x.find(pattern))
            why = f'In that part it turned away {many(n(r"blocked: turn"), "time")}, ran its freeing moves {many(n(r"escape: exit"), "time")} and lacked a good picture {many(n(r"camera not ok"), "time")}.'
        add('look', a, f'Round {i + 1} took {z - a:.0f} s, the others about {np.median(others):.0f} s.{where}', why, 'Watch that part of the map for marks of things that were not there.')


def check_bucket(b, x, add):
    for kind, result in sorted({(k, r) for _, k, r in x.fails}):
        times = [t for t, k, r in x.fails if (k, r) == (kind, result)]
        why, do = {'JUMP': ("The lift's encoder jumped and the STM32 switched the lift off; everything else went on.", 'Check that the magnet is glued tight and the encoder wires, then set the lift poses again.'),
                   'ABORT': ('The STM32 gave the routine up.', 'Check that the bucket and lift move freely.'),
                   'NOREPORT': ('No answer came from the STM32: likely the serial line or a restart of the board.', 'Check the wires between the Pi and the STM32.')}[result]
        add('bad', times[0], f'{"Digging" if kind == "dig" else "Dumping"} {"ran without the lift" if result == "JUMP" else "did not finish"} {many(len(times), "time")} ({result}), first at {x.clock(times[0])}.', why, do)


def check_brake(b, x, add):
    if x.never or not b.get('/cmd_vel_raw'):
        return
    sent = np.array([(t, m.linear.x, m.angular.z) for t, m in b.get('/cmd_vel', [])]).reshape(-1, 3)
    held, a, z = [], None, None
    for t, m in b['/cmd_vel_raw']:
        if not x.t0 <= t <= x.off - 1.0:
            continue
        i, j = np.searchsorted(sent[:, 0], (t - 0.5, t + 0.3))
        if (abs(m.linear.x) > 0.05 or abs(m.angular.z) > 0.1) and not np.any(np.abs(sent[i:j, 1:]) > 0.01):
            if a is None or t - z > 0.5:
                a = t
                held.append([a, 0.0])
            z, held[-1][1] = t, t - a
        else:
            a = None
    held = [(t, d) for t, d in held if d >= HELD_S]
    if held:
        add('look', held[0][0], f'Drive commands were held back {many(len(held), "time")}, longest {max(d for _, d in held):.0f} s, first at {x.clock(held[0][0])}.',
            'The emergency brake saw something close in front, or it stopped working.', 'Check for something just ahead; "Emergency brake: time before contact" sets how early it holds.')


def check_stm_log(b, x, add):
    for pattern, level, what, why, do in (
            (r'STM32: .*receiver LOST', 'bad', 'The transmitter link was lost', 'The transmitter was off, too far or its battery weak.', 'Check the transmitter battery and the receiver aerial.'),
            (r'STM32 restarted', 'bad', 'The STM32 restarted', 'Likely a dip in its power when the motors pulled hard.', 'Check the battery charge and the power wires of the board.'),
            (r'STM32: .*i2c_error=True', 'look', 'A sensor on the STM32 did not answer (two-wire bus error)', 'Likely a loose wire to the gyro or the lift encoder.', 'Check the plugs on the STM32.'),
            (r'STM32 refused command', 'look', 'The STM32 refused a command', 'The Pi and the board likely have program versions that do not match.', 'Flash the STM32 with the current program.'),
            (r'(turn|bucket) \d+: no report from the STM32', 'bad', 'The STM32 did not report back on a turn or bucket move', 'Likely the serial line.', 'Check the wires between the Pi and the STM32.')):
        hit = x.find(pattern, 'stm_bridge')
        if hit:
            add(level, hit[0][0], f'{what} {many(len(hit), "time")}, first at {x.clock(hit[0][0])}.', why, do)


def check_serial(b, x, add):
    if not b.get('/stm/serial'):
        if b.get('/stm/mode'):
            add('info', None, "The STM32's values were not recorded in this run.", 'An older program recorded it.', 'Install the current program to get the board checks.')
        return
    rows = [(t, dict(p.split('=', 1) for p in m.data.split(',') if '=' in p)) for t, m in b['/stm/serial']]

    def num(d, key):
        try:
            return float(d[key])
        except (KeyError, ValueError):
            return None

    def when(test, run=True):
        return [t for t, d in rows if (not run or x.t0 <= t <= x.off - 1.0) and test(d)]

    def say(times, least, level, what, why, do):
        if len(times) >= least:
            add(level, times[0], f'{what}, first at {x.clock(times[0])}.', why, do)

    def grew(key):                                              # counted since power-on: only what was added in this recording
        v = [(t, num(d, key)) for t, d in rows if num(d, key) is not None and x.t0 <= t <= x.off]
        up = [(t, q - p) for (_, p), (t, q) in zip(v, v[1:]) if q > p]
        return [t for t, _ in up], int(sum(n for _, n in up))
    for key, least, level, what, why, do in (
            ('jumps', 1, 'bad', "The lift's encoder jumped", 'Likely a loose magnet or encoder wire.', 'Glue the magnet tight, check the wires, then set the lift poses again.'),
            ('enc_err', ENC_ERRORS, 'look', 'Readings of the lift encoder failed', 'Likely a loose encoder wire.', 'Check the encoder plug.'),
            ('mpu_err', ENC_ERRORS, 'look', 'Readings of the gyro failed', 'Likely a loose gyro wire.', 'Check the gyro plug.'),
            ('resets', 1, 'look', 'The gyro was reset', 'It likely stopped answering for a moment.', 'Check the gyro wires.')):
        times, n = grew(key)
        if n >= least:
            add(level, times[0], f'{what} {many(n, "time")}, first at {x.clock(times[0])}.', why, do)
    say(when(lambda d: num(d, 'stuck') == 2), 1, 'bad', 'The STM32 switched the lift off after an encoder jump', 'Likely a loose magnet or encoder wire.', 'Check the magnet and wires, then switch the board off and on.')
    say(when(lambda d: num(d, 'stuck') == 1), 1, 'look', 'The lift did not move when told to', 'Likely jammed, a slipping string or no motor power.', 'Move the lift by hand switch (MANUAL, channel 3) and look.')
    bad_magnet = [num(d, 'magnet') for _, d in rows if (g := num(d, 'magnet')) is not None and not MAGNET[0] <= g <= MAGNET[1]]
    say(when(lambda d: (g := num(d, 'magnet')) is not None and not MAGNET[0] <= g <= MAGNET[1], False), FEW, 'look',
        f'The encoder magnet reads {bad_magnet[0] if bad_magnet else 0:.0f} (good is {MAGNET[0]} to {MAGNET[1]})', 'The magnet is too far (high number) or too near (low number).', 'Change the gap between magnet and encoder, then set the lift poses again.')
    off_goal, since, goal, best = [], None, None, 0.0
    for t, d in rows:
        a, g = num(d, 'lift'), num(d, 'goal')
        err = None if a is None or g is None else abs(a - g)
        if err is None or err <= LIFT_OFF:
            since = None
        elif since is None or g != goal or err < best - LIFT_OFF:  # a new goal, or still on its way there
            since, goal, best = t, g, err
        elif t - since > LIFT_S:
            off_goal.append((since, err))
    if off_goal:
        add('look', off_goal[0][0], f'The lift stayed {off_goal[0][1]:.0f} encoder counts from where it should be for over {LIFT_S:.0f} s, first at {x.clock(off_goal[0][0])}.',
            'Likely too heavy a load, a slipping string or a slipped magnet.', 'Check the string and magnet, then set the lift poses again.')
    say(when(lambda d: num(d, 'rx') == 0), FEW, 'bad', 'The receiver had no signal from the transmitter', 'The transmitter was off, too far or its battery weak.', 'Check the transmitter battery and the receiver aerial.')
    say([t for t in when(lambda d: num(d, 'pi') == 0 and d.get('mode') == 'A') if t > x.t0 + 5], FEW, 'bad', 'The STM32 got no commands from the Pi while in AUTO',
        'The Pi program or the serial line likely stopped.', 'Check the wires between the Pi and the STM32 and read ~/zane_run.log.')
    say(when(lambda d: max(abs(num(d, 'nose') or 0), abs(num(d, 'side') or 0)) > TILT_DEG), 2, 'look', f'The rover leaned more than {TILT_DEG} degrees',
        'It likely drove into a crater or up on something.', 'Look at that place on the map.')


def check_tof(b, x, add):
    v = [(t, list(m.data)) for t, m in b.get('/tof', []) if x.t0 <= t <= x.off and len(m.data) == 3]
    for i, name in enumerate(('left distance sensor', 'right distance sensor', 'TF-Luna distance sensor')):
        got = [(t, d[i]) for t, d in v if d[i] != 0]                  # 0 = switched off
        if not got:
            continue
        dead, deaf = [t for t, d in got if d == -2], [t for t, d in got if d == -1]
        if len(dead) > 0.95 * len(got):
            add('bad' if not x.ends else 'look', dead[0], f'The {name} never answered.', 'Likely a loose wire or no power.', 'Check its plug.')
        elif len(deaf) > 0.5 * (len(got) - len(dead)):
            add('look', deaf[0], f'The {name} had no echo {100 * len(deaf) / len(got):.0f} % of the time.', 'Likely strong sunlight, or ground further away than it reaches.', 'Test it in shade.')
    lines = x.find(r'tof:(.*)', 'camera_hazards')
    for text in dict.fromkeys(re.sub(r'-?\d+(\.\d+)?', '#', m[1]) for _, m in lines):
        same = [(t, m) for t, m in lines if re.sub(r'-?\d+(\.\d+)?', '#', m[1]) == text]
        add('look', same[0][0], f'Distance sensor message {many(len(same), "time")}: {same[0][1][1].strip()[:120]}', 'The camera program reported it.', 'Check the distance sensors.')


def check_luna(b, x, add):
    """The TF-Luna (luna:=true): did it answer, and what did it say of the craters the camera found"""
    v, said = [m.data for t, m in b.get('/luna', []) if x.t0 <= t <= x.off], x.find(r'luna: (.*)', 'camera_hazards')
    if not v:
        if said:
            add('look', said[-1][0], 'The TF-Luna sent nothing.', said[-1][1][1].strip()[:120], 'Check the USB cable of the Nano and that it is a data cable, then page Sensors and values, Test the TF-Luna.')
        return
    r = np.concatenate([np.array(d) for d in v]).reshape(-1, 4)
    weak = 100 * np.mean((r[:, 2] < 20) | (r[:, 3] < 100))
    if weak > 50:
        add('look', x.t0, f'The TF-Luna had no echo {weak:.0f} % of the time.', 'Likely strong sunlight.', 'Test it in shade.')
    yes, no = (sum(m[1].startswith(k) for _, m in said) for k in ('the crater at', 'no crater at'))
    add('info', x.t0, f'TF-Luna: it saw {many(yes, "crater")} of the camera as deep and {no} as flat.', 'Only recorded.' if any('only recorded' in m[1] for _, m in said) or not said else 'The rover went by it.', '')


BUMPER, RIM = 0.32, 0.20      # m ahead of base_link; from a crater's middle to its rim


def who_saw(b, od, place, dip=4.0, hole=8.0, deep=0.025, dips=0.012):
    """What the camera and the distance sensors found of each crater, and how far before the bumper (operator 2026-12-31). The rule of the rover (tof.Beam) is worked
    out again from the raw readings: call it with other limits to see what they would have given. od: rows of t, x, y, heading; place: odometry -> route frame.
    -> [{at, by: {who: (cm before the bumper, cm deep)}, crater: by the rule}]"""
    rows, tilt, push = ([(t, m.data) for t, m in b.get(k, [])] for k in ('/tof', '/stm/tilt', '/esc/pulse_us'))
    if len(od) < 2 or not any(v > 0 for _, r in rows for v in r):
        return []
    pose = lambda t: [float(np.interp(t, od[:, 0], od[:, k])) for k in (1, 2, 3)]
    before = lambda q, t: q[bisect.bisect(q, t, key=lambda r: r[0]) - 1]
    marks, beams = [], {n: tof.Beam(n, dip, hole) for n in tof.BEAMS}
    for t, r in rows:
        if not tilt or not push or t < max(tilt[0][0], push[0][0]):
            continue
        (at, nose), (_, us) = before(tilt, t), before(push, t)
        for name, cm in zip(tof.BEAMS, r):
            if cm in (tof.OFF, tof.SILENT):
                continue
            said = beams[name].add(cm if cm > 0 else None, nose[0] if t - at < 0.1 else None, max(us) < 1480)
            if said:
                marks.append((t, name, *to_odom(pose(t), tof.BEAMS[name][:2]), beams[name].deep, said == 2))
    for t, m in b.get('/camera/dips', []):
        marks += [(t, 'camera', x, y, -100 * h, -h >= deep) for x, y, h in np.reshape(m.data, (-1, 3)) if -h >= dips]
    out, past = [], []
    for t, who, x, y, d, sure in sorted(marks):
        if who == 'camera':
            past.append((t, x, y))
        else:                                    # as on the rover: a dip counts where the camera saw one in the last 10 s
            sure |= any(t - a < 10.0 and math.dist((x, y), q) < 0.35 for a, *q in past)
        q = next((q for q in out if math.dist(q['mid'], (x, y)) < 0.4), None)
        if q is None:
            out.append(q := dict(mid=(x, y), first={}, sure=False))
        q['first'].setdefault(who, (t, d))
        q['sure'] |= sure
        if who == 'camera':
            q['mid'] = x, y                      # it sees all of it, a beam one spot
    for q in out:
        x, y = q['mid']
        q['by'] = {}
        for who, (t, d) in q['first'].items():
            a, b_, h = pose(t)
            q['by'][who] = round(100 * ((x - a) * math.cos(h) + (y - b_) * math.sin(h) - RIM - BUMPER)), round(d, 1)
    return [dict(at=[round(float(v), 2) for v in place(q['mid'])], by=q['by'], crater=bool(q['sure'])) for q in out]


NAMES = {'camera': 'camera', 'luna': 'TF-Luna', 'left': 'left ToF', 'right': 'right ToF'}


def saw_lines(seen):
    """The same as text for the brief"""
    out = []
    for q in sorted((q for q in seen if q['crater']), key=lambda q: q['at'][0]):
        (x, y), by = q['at'], q['by']
        out.append(f"Crater {x:.1f} m ahead, {abs(y):.1f} m {'left' if y > 0 else 'right'}: " + ', '.join(f'{n} {by[k][0]} cm before the bumper ({by[k][1]:.0f} cm deep)' if k in by else f'{n} nothing' for k, n in NAMES.items()) + '.')
    alone = Counter(k for q in seen if not q['crater'] for k in q['by'])
    return out + (['Small dips that count as nothing: ' + ', '.join(f'{NAMES[k]} {n}' for k, n in alone.items()) + '.'] if alone else [])


def battery(b, a, z):
    """[(s, V, A, Wh)] from the data logger between a and z s, while there is a battery behind it"""
    rows = [(t, dict(p.split('=', 1) for p in m.data.split(','))) for t, m in b.get('/battery', []) if a <= t <= z]
    return [(t, *(float(d[k]) for k in ('volts', 'amps', 'wh'))) for t, d in rows if float(d['volts']) > 6.0]


def check_battery(b, x, add):
    v = battery(b, x.t0, x.off)
    held = [(v[i][0], np.median([q[1] for q in v[i:i + 5]])) for i in range(len(v) - 4)]          # for a second: a motor that starts pulls it down for a moment
    if held and min(held, key=lambda q: q[1])[1] < LOW_V:
        t, low = min(held, key=lambda q: q[1])
        add('look', next(s for s, u in held if u < LOW_V), f'The battery went down to {low:.1f} V at {x.clock(t)}.', 'It is nearly empty, or a plug or wire is too thin for the current.', 'Charge it before the next run.')


CHECKS = (check_program, check_lidar, check_direction, check_dig_point, check_camera, check_stuck, check_rounds, check_bucket, check_brake, check_stm_log, check_serial, check_tof, check_luna, check_battery)
# the old `bad` and `odd` lines that no check above words itself: what they start with -> why, what to do
OLD = (('The recording has no position', 'The STM32 or the position program did not start, or the run was very short.', 'Switch AUTO off and on again; check the STM32 wires.'),
       ('It never drove', 'The emergency brake program did not start.', 'Switch AUTO off, wait 5 s, switch it on again.'),
       ('The STM32 never reported AUTO', 'The switch was not in AUTO, or the STM32 did not talk to the Pi.', 'Check transmitter channel 6 and the STM32 wires.'),
       ('The gyro was not calibrated', 'The rover moved while the board was switched on.', 'Switch the STM32 off and on with the rover still.'),
       ('The recording ends in AUTO', 'Likely the power or the recording was cut.', 'Check the battery and the Pi power; switch AUTO off before power off.'),
       ('Stood still', 'It was likely waiting for something: a blocked way or a missing sensor.', 'Look at that place on the map.'))
BY_CHECK = r'The lidar got|The camera gave|(Digging|Dumping) failed|route: bucket'


def issues(b, x, bad, odd):
    out, failed = [], False

    def add(level, t, what, why, do):
        out.append(dict(level=level, t=None if t is None else round(float(t), 1), what=what, why=why, do=do))
    for check in CHECKS:
        try:
            check(b, x, add)
        except Exception as e:                                  # one broken check must not lose the report
            failed = True
            add('info', None, f'The check "{check.__name__[6:]}" could not run: {type(e).__name__}: {e}'[:200], 'The recording has something the check does not expect.', 'Show this to whoever keeps the program.')
    old = [(level, s) for level, lines in (('bad', bad), ('look', odd)) for s in lines if failed or not re.match(BY_CHECK, s)]
    still = [(level, s) for level, s in old if s.startswith('Stood still')]
    for level, s in [q for q in old if q not in still] + still[:1]:
        why, do = next(((why, do) for start, why, do in OLD if s.startswith(start)), ('The program reported this error itself.', 'Read the log around that time (~/zane_run.log on the Pi).'))
        t = next((t for t, _, _, text in x.log if text.startswith(s[:60])), None)
        if s in (q for _, q in still):
            m = re.search(r'from (\d+):(\d+)', s)
            t = x.t0 + 60 * int(m[1]) + int(m[2])
            s += f' ({len(still)} such stops)' if len(still) > 1 else ''
        add(level, t, s, why, do)
    return sorted(out, key=lambda i: (('bad', 'look', 'info').index(i['level']), i['t'] is None, i['t'] or 0))


def report(name, b):
    log = [(t, m.name, m.level, re.sub(r'\x1b\[\d*m', '', m.msg).strip()) for t, m in b['/rosout']]
    od = np.array([(t, m.pose.pose.position.x, m.pose.pose.position.y, 2 * math.atan2(m.pose.pose.orientation.z, m.pose.pose.orientation.w)) for t, m in b['/odom_gyro']]).reshape(-1, 4)
    bad, odd, brief = [], [], []

    def find(pattern, who=None):
        return [(t, m) for t, n, _, text in log if (who is None or n == who) and (m := re.match(pattern, text))]
    begin = find(r'route from ')
    t0 = begin[0][0] if begin else od[0, 0] if len(od) else 0.0
    # when it was switched out of AUTO for good: the last AUTO in the recording
    auto = [t for t, m in b['/stm/mode'] if m.data == 'A']
    off = auto[-1] if auto else b['secs']
    by_hand = any(m.data != 'A' and t > off for t, m in b['/stm/mode'])

    if len(od):
        od[:, 3] = np.unwrap(od[:, 3])
        start = np.array([np.interp(t0, od[:, 0], od[:, k]) for k in (1, 2, 3)])
        c, s = math.cos(start[2]), math.sin(start[2])
        turn = np.array([[c, s], [-s, c]])
        way = np.column_stack(((od[:, 1:3] - start[:2]) @ turn.T, od[:, 3] - start[2]))
        at = lambda t: [round(float(np.interp(t, od[:, 0], way[:, k])), 2) for k in (0, 1)]
    else:
        bad.append('The recording has no position: the STM32 or the position program did not run. No map.')
        way, at = np.zeros((0, 3)), lambda t: [0.0, 0.0]

    # ---- what was planned, what was done
    plan = []
    if begin:
        text = next(text for t, n, _, text in log if text.startswith('route from '))
        for x, y, rest in re.findall(r'\((-?[\d.]+), (-?[\d.]+)\)([^>(]*)', text.split(': ', 1)[1]):
            plan.append(dict(x=float(x), y=float(y), do=next((v for k, v in WORK.items() if k in rest), 'turn' if 'turn' in rest else '')))
    rounds = [t for t, m in find(r'route: round \d+ begins')]
    ends = [(t, float(m[2]), float(m[3]), bool(m[1])) for t, m in find(r'(?:route: round \d+ begins.*?|goal reached:) ?(through the start zone )?at \((-?[\d.]+), ([+-]?[\d.]+)\)')]
    events, work, fails = [dict(t=round(t0, 1), at=at(t0), kind='start', text='Starts')], [], []
    for t, m in find(r'bucket \d+: (EXCAVATE|DUMP)$', 'stm_bridge'):
        done = next((q for q in find(r'bucket \d+ (EXCAVATE|DUMP) (OK|ABORT|NOREPORT|JUMP)', 'stm_bridge') if q[0] >= t and q[1][1] == m[1]), None)
        cut = done is None or done[1][2] == 'ABORT' and done[0] > off - 1.0          # switched off in the middle: not a fault
        ok, kind = bool(done) and done[1][2] == 'OK', WORK[m[1]]
        work.append((t, kind, ok, cut))
        p, planned = at(t), next(((q['x'], q['y']) for q in plan if q['do'] == kind), None)
        if kind == 'dig':                                                             # where it chose to dig in this round
            before = max((q[0] for q in work[:-1] if q[1] == 'dig'), default=t0)
            planned = next(((float(m[1]), float(m[2])) for s, m in reversed(find(DIG_AT)) if before < s <= t), planned)
        aside = planned and math.dist(p, planned)
        events.append(dict(t=round(t, 1), at=p, kind=kind, text=('Digs' if kind == 'dig' else 'Dumps') + (f', {aside * 100:.0f} cm from the point' if planned else '') + ('' if ok else ', cut off when AUTO ended' if cut else ', WITHOUT THE LIFT' if done[1][2] == 'JUMP' else ', FAILED')))
        if not ok and not cut:
            fails.append((t, kind, done[1][2]))
            bad.append(f"{'Digging' if kind == 'dig' else 'Dumping'} {'ran without the lift' if done[1][2] == 'JUMP' else 'failed'} at {clock(t - t0)}: the STM32 said {done[1][2]}")
    events += [dict(t=round(t, 1), at=at(t), kind='round', text=f'Round {i + 2} begins') for i, t in enumerate(rounds)]
    backs = find(r'escape: reverse|route: backing out')
    backs = [t for i, (t, _) in enumerate(backs) if not i or t - backs[i - 1][0] > 1.0]
    events += [dict(t=round(t, 1), at=at(t), kind='back', text='Backs out to turn or get free') for t in backs]
    if auto:
        events.append(dict(t=round(off, 1), at=at(off), kind='end', text='AUTO switched off' if by_hand else 'Recording ends'))
    events.sort(key=lambda e: e['t'])

    # ---- what it saw
    cells = []
    mount = {m.child_frame_id: m for _, q in b['/tf_static'] for m in q.transforms}
    if len(od) and b['/scan']:
        R, p, f = np.eye(3), np.zeros(3), b['/scan'][0][1].header.frame_id.lstrip('/')
        while f in mount and f != 'base_link':
            q = mount[f].transform
            A, d = rot(q.rotation), np.array([q.translation.x, q.translation.y, q.translation.z])
            R, p, f = A @ R, A @ p + d, mount[f].header.frame_id
        hits, rate, share = Counter(), np.gradient(od[:, 3], od[:, 0]) if len(od) > 2 else np.zeros(len(od)), []
        for t, m in b['/scan']:
            if not t0 <= t <= off:
                continue
            r = np.asarray(m.ranges, float)
            good = np.isfinite(r) & (r > 0.3) & (r < 8.0)
            share.append(good.mean())
            if abs(np.interp(t, od[:, 0], rate)) > 0.4:                     # turning: smeared
                continue
            a = m.angle_min + np.flatnonzero(good) * m.angle_increment
            xy = (np.column_stack((r[good] * np.cos(a), r[good] * np.sin(a), 0 * a)) @ R.T + p)[:, :2]
            x, y, h = (np.interp(t, od[:, 0], way[:, k]) for k in range(3))
            g = xy @ np.array([[math.cos(h), math.sin(h)], [-math.sin(h), math.cos(h)]]) + (x, y)
            hits.update(set(map(tuple, np.round(g / CELL).astype(int).tolist())))
        cells = [k for k, n in hits.items() if n >= 20]              # less often: mostly the ground, when the rover tilts
        if share and np.median(share) < 0.05:
            odd.append(f'The lidar got almost no echoes ({np.median(share) * 100:.0f} % of its directions): open ground, or too much sun')
    things, marks = [], []                                     # marks: where each was at its widest, for the issues
    for t, m in b['/camera/map'] if len(od) else ():
        for q in json.loads(m.data):
            x, y = turn @ (np.array((q['x'], q['y'])) - start[:2])
            if t0 <= t <= off:
                wide = max(q['width'], q['across'])
                mark = next((o for o in marks if math.dist((x, y), o['at']) < 1.0), None)
                if mark is None:
                    marks.append(mark := dict(at=(float(x), float(y)), width=0.0, t=t))
                if wide > mark['width']:
                    mark.update(width=wide, at=(float(x), float(y)), t=t if mark['width'] <= WIDE_M else mark['t'])
            old = next((o for o in things if o['kind'] == q['kind'] and math.dist((x, y), o['at']) < 0.35), None)
            if old is None:
                things.append(old := dict(kind=q['kind'], n=0))
            old.update(at=[round(float(x), 2), round(float(y), 2)], width=max(q['width'], q['across']), height=q['height'], n=old['n'] + 1)
    things = [q for q in things if q['n'] >= 2]                              # in one map only: gone again

    # ---- the way, one line per round
    k = (od[:, 0] >= t0) & (od[:, 0] <= off) if len(od) else np.zeros(0, bool)
    path, t = [], od[k, 0]
    q = way[k, :2]
    drive = 0.0
    if len(q):
        keep = [0]
        for i in range(1, len(q)):
            if math.dist(q[i], q[keep[-1]]) >= 0.04:
                keep.append(i)
        drive = float(np.hypot(*np.diff(q[keep], axis=0).T).sum())
        edges = [t0, *rounds, math.inf]
        path = [[[round(float(v), 2) for v in q[i]] for i in keep if a <= t[i] <= z] for a, z in zip(edges, edges[1:])]
        # standing for long without digging
        busy = [(a, a + 20.0) for a, *_ in work]
        arrived = find(r'goal reached:|sequence: finished')
        moved = t[keep].tolist() + [t[-1]]
        for a, z in zip(moved, moved[1:]):
            if z - a > 20.0 and not (arrived and z >= arrived[0][0]) and not any(a < e and z > s for s, e in busy):
                odd.append(f'Stood still for {z - a:.0f} s from {clock(a - t0)} on, at {q[keep[moved.index(a)]][0]:.1f} m ahead')

    # ---- what went wrong
    asked, sent = (sum(m.linear.x > 0 and t0 <= t <= off for t, m in b[k]) for k in ('/cmd_vel_raw', '/cmd_vel'))
    never = asked > 30 and sent == 0
    if never:
        bad.append('It never drove: the collision guard did not start, so no drive command got through. AUTO off, wait 5 s, AUTO on again')
    if not auto:
        bad.append('The STM32 never reported AUTO')
    seen = [(t, m.data) for t, m in b['/camera/status'] if t0 + 5 < t <= off]
    if seen and (share := np.mean([s.startswith('ok') for _, s in seen])) < 0.9:
        odd.append(f'The camera gave no usable picture for {100 - share * 100:.0f} % of the time')
    if any('gyro_calibrated=False' in text for t, _, _, text in log if t > t0):
        bad.append('The gyro was not calibrated')
    known = ('no /cmd_vel for', 'camera not ok', 'the lidar sees nothing', 'MOTORS ENABLED', 'did not finish')
    for text, n in Counter(re.sub(r'-?\d+(\.\d+)?', '#', text) for t, _, level, text in log if level >= 40 and t0 <= t <= off - 1.0 and not any(w in text for w in known)).most_common(4):
        bad.append(f"{next(x for *_, x in log if re.sub(r'-?[0-9]+([.][0-9]+)?', '#', x) == text)[:160]}" + (f' ({n} times)' if n > 1 else ''))
    if not by_hand and auto and b['secs'] - off < 1.0:
        odd.append('The recording ends in AUTO: power or program gone?')

    # ---- the brief
    digs, dumps = ([w for w in work if w[1] == k] for k in ('dig', 'dump'))
    good = lambda w: sum(x[2] for x in w)
    end = 'you switched AUTO off' if by_hand else 'the recording ended'
    brief.append(f'Ran {clock(off - t0)} min and ' + ('only turned' if never else f'drove {drive:.0f} m') + f', then {end}.')
    if plan:
        brief.append('No full round.' if not ends else f"Finished {many(len(ends), 'round')}, " + ('the last one through the start zone without a stop.' if ends[-1][3] else
                                                                                                    f'the last one ended {math.hypot(*ends[-1][1:3]) * 100:.0f} cm from the start by its own count.'))
    if work:
        brief.append(', '.join(f"{word} {many(good(w), 'time')}" + (f' ({len(w) - good(w)} not finished)' if good(w) < len(w) else '') for word, w in (('Dug', digs), ('dumped', dumps))) + '.')
    elif plan:
        brief.append('Never got to digging.')
    if v := battery(b, t0, off):
        most = max(q[2] for q in v)                              # 0: only the voltage is connected
        brief.append(f'Battery {v[0][1]:.1f} V at the start, {v[-1][1]:.1f} V at the end, {min(q[1] for q in v):.1f} V at the lowest.' + (f' Used {np.clip(np.diff([q[3] for q in v]), 0, None).sum():.2f} Wh, at most {most:.1f} A.' if most else ''))
    pits, rocks = (sum(q['kind'] == 'crater' for q in things), sum(q['kind'] != 'crater' for q in things))
    if b['/camera/map'] or seen:
        brief.append(f"The camera marked {many(pits, 'crater')} and {many(rocks, 'low obstacle')}" + (', its own pits may be among them.' if digs and pits else '.'))
    saw = who_saw(b, od[(od[:, 0] >= t0) & (od[:, 0] <= off)] if len(od) else od, lambda p: turn @ (np.array(p) - start[:2]))
    brief += saw_lines(saw)
    turns = find(r'blocked: turn')
    brief.append(f"Turned away from something {many(len(turns), 'time')}, backed out {many(len(backs), 'time')}.")
    x = SimpleNamespace(t0=t0, off=off, od=od, log=log, plan=plan, rounds=rounds, ends=ends, by_hand=by_hand, never=never, dead=False, marks=marks, fails=fails, digs=good(digs),
                        find=lambda pattern, who=None: [q for q in find(pattern, who) if t0 <= q[0] <= off - 1.0],        # not what starting and switching off bring
                        clock=lambda t: clock(t - t0))
    found = issues(b, x, bad, odd)
    return dict(run=name, started=re.sub(r'run_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)(\d\d).*', r'\1-\2-\3 \4:\5', name), secs=round(off - t0, 1), t0=round(t0, 1), rounds=len(ends) if plan else None, metres=round(drive, 1), digs=good(digs), dumps=good(dumps),
                plan=plan, path=path, cells=cells, cell=CELL, things=things, saw=saw, events=[dict(e, t=round(e['t'] - t0, 1)) for e in events], brief=brief, bad=bad, odd=odd, issues=found)


def main(folder):
    folder = Path(folder)
    try:
        out = report(folder.name, read(folder))
    except Exception as e:                                   # shown on the page
        out = dict(run=folder.name, started=folder.name[4:], broken=f'This recording cannot be read: {type(e).__name__}: {e}'[:300])
        out['issues'] = [dict(level='bad', t=None, what=out['broken'], why='The recording is likely cut off or damaged.', do='Fetch the run again from the Pi.')]
    (folder / 'report.json').write_text(json.dumps(out), encoding='utf-8')
    return out


if __name__ == '__main__':
    for f in sys.argv[1:]:
        r = main(f)
        print(r['run'], *([r['broken']] if 'broken' in r else [*r['brief'], *(f"{i['level']:4} {i['what']} | {i['why']} | {i['do']}" for i in r['issues'])]), sep='\n   ')
