"""The run dashboard (operator 2026-12-29), on the laptop, not on the Pi:  python bench/dashboard.py     then http://127.0.0.1:8790
Everything that can be set without new code: the run (points, what it does there), the steps of dig and dump, every driving value. "Set values" saves, checks,
builds the STM32 program if it changed, copies the values and the rover's program to the Pi, waits for BOOT0 and reset to flash, and starts the rover program again.
"Fetch bag" copies the new recordings to bags/ and bench/run_report.py makes the map and the brief of each. What fails is in bench/dashboard.log (FAILED, PROBLEM).
Where it is kept: bench/dashboard.json (run, steps, poses, camera limits), the config files (driving values), firmware/stm32_esc/src/sequences.h (made from
the first). bench/dashboard_state.json: what was flashed last. Needs pio, WSL with g++ for the firmware checks, ssh, and train/.venv for the recordings."""
import ast
import hashlib
import http.server
import io
import json
import re
import shlex
import shutil
import subprocess
import sys
import tarfile
import threading
import time
import webbrowser
from pathlib import Path

ROOT, PORT = Path(__file__).resolve().parents[1], 8790
DATA, STATE, LOG, PAGE = (ROOT / 'bench' / n for n in ('dashboard.json', 'dashboard_state.json', 'dashboard.log', 'dashboard.html'))
HEADER, BIN = ROOT / 'firmware/stm32_esc/src/sequences.h', ROOT / 'firmware/stm32_esc/.pio/build/blackpill_f401cc/firmware.bin'
CONF = 'packages/zane_drive/config/'
BASE, ARENA, STM, BRAKE = CONF + 'forward_avoid.yaml', CONF + 'forward_avoid_arena.yaml', CONF + 'stm.yaml', 'packages/zane_bringup/config/collision_monitor_simple.yaml'
LAUNCH = 'packages/zane_bringup/launch/run.launch.py'
FIRMWARE = 'firmware/stm32_esc/src/main.cpp', 'firmware/stm32_esc/src/lift.h'
BAGS, READER = ROOT / 'bags', ROOT / 'train/.venv/Scripts/python.exe'
RUN = re.compile(r'run_\d{8}_\d{6}')
TESTED = '765af37'                                             # the values of the sand runs of 28 December: a later commit may hold untried ones
MEASURED = {'stm.tilt_x_axis_deg': 145.8}                      # measured after it; there it was 0, which meant: not measured
SSH = ['ssh', '-o', 'ConnectTimeout=5', '-o', 'BatchMode=yes', '-o', 'HostKeyAlias=192.168.137.111']

# where key | name | unit | least most | note.  fa: forward_avoid (its arena file), stm: stm_bridge, cm: collision monitor, cam: camera_hazards,
# det: the camera's limits (~/.zane/cam_tune.json), fw: STM32 program (needs flashing), arg: run.launch.py
VALUES = """
# Speed
fa camera_max_speed | Top speed with the camera on | m/s | 0.25 0.6 | Counted as on a floor: 0.355 is 180 us of power, about 0.28 m/s on sand. At 0.42 craters are seen in time less often.
fa min_us | Least drive power | us | 90 290 | On sand it needs 180. Below that it often stood still.
fa cap_us | Most drive power, lidar only | us | 90 300 | With the camera on, the top speed above counts.
fa ramp_up_us_per_s | Gets faster by | us per s | 1 100 | While the way ahead is free.
fa slow_distance | Slows down from | m | 0.3 3 | Distance from the front of the rover to the thing ahead.
fa free_distance | The way is free when nothing is nearer than | m | 0.5 3 |
stm pivot_us | Power for turning on the spot | us | 150 300 |
fa escape_speed | Speed when it frees itself | m/s | 0.1 0.25 | 0.18 is 214 us.
stm max_drive_us | Never more drive power than | us | 150 300 |
fa brake_decel | Brakes before a point with | m/s2 | 0.1 2 | Smaller: it slows down earlier.

# Room round obstacles
fa stop_distance | Stops and turns at | m | 0.2 1.5 | From the front of the rover.
fa steer_distance | Steers away this much earlier | m | 0 1.5 |
fa side_margin | Room on each side while driving | m | 0 0.3 |
fa body_margin | Room all round while turning | m | 0 0.3 |
fa route_narrow_m | Least room in a narrow gap | m | 0 0.2 | Only where there is no wider way, and slowly.
fa camera_grow_m | Extra room round what the camera saw | m | 0 0.15 | 0.15 boxed the rover in.
fa clear_margin | A turn ends when it is clear this much further | m | 0 0.5 |
cm time_before_collision | Emergency brake: time before contact | s | 0.3 3 |

# Turning and steering
fa goal_turn_deg | Turns on the spot when the point is off by more than | deg | 5 90 |
fa goal_comp_deg | Takes this off every turn | deg | 0 10 | A floor needed 3.4, sand 0.
fa goal_align_deg | Back at the start: straightens up if off by more than | deg | 2 45 |
fa max_turn_deg | Looks for a gap to each side up to | deg | 45 180 |
fa turn_still_s | Stands still before a turn | s | 0 2 |
fa turn_wait_s | Waits for the end of a turn | s | 3 30 |
fa corner_pass_deg | Does not stop at corners up to | deg | 0 45 |
fa corner_blend_deg | Takes a curve at corners up to | deg | 0 90 |
fa blend_v | Speed in that curve | m/s | 0.2 0.5 |
fa blend_w | Turn rate in that curve | rad/s | 0.1 1 |
fa goal_corr_on_deg | Corrects its heading when off by more than | deg | 1 20 |
fa goal_corr_w | Turn rate of that correction | rad/s | 0.1 1 |
fw TURN_LEAD_S | Ends a turn early by | s | 0 0.3 | Times the turn rate, because the rover coasts. Needs flashing.

# Reaching a point
fa goal_pass_m | A point counts as reached when it passes within | m | 0.05 1.5 |
fa goal_tol | Stops at a point within | m | 0.02 0.5 |
fa goal_near_m | No corrections any more within | m | 0.2 2 |
fa goal_give_m | Gives a blocked point up when this near | m | 0 2 | Never a dig or dump point.

# When it gets stuck
fa stuck_window_s | Stuck after standing for | s | 0.1 5 |
fa stuck_travel_m | Less way than this is standing | m | 0.01 0.2 |
fa stuck_steps | Pushes | times | 0 6 |
fa stuck_step_us | Each push stronger by | us | 10 120 |
fa stuck_max_us | Strongest push | us | 150 300 |
fa push_keep_m | Keeps a push that works for | m | 0 2 |
fa push_lockout | No push with something nearer than | m | 0.2 1.5 |
fa give_up_s | Waits after giving up | s | 0 10 |
fa bump_keep_s | Remembers the place where it got stuck for | s | 0 600 |

# What it remembers
fa wm_keep_s | Keeps what the lidar saw for | s | 5 600 |
cam map_ttl | Keeps what the camera saw for | s | 5 600 | Craters and low rocks.
fa wm_range | Remembers lidar things up to | m | 1 3 |
fa wm_confirm_s | A thing counts after | s | 0.2 3 |
fa wm_close_m | Counts at once when nearer than | m | 0 1 |
fa wm_moved_m | Far things count when seen from two places this far apart | m | 0 1 |
fa wm_warmup_s | Looks round before it drives off | s | 0 5 |

# Camera
det pitch_deg | The camera looks down by | deg | 0 30 | Measured against a wall on 28 December: 9.6.
det h | Height of the lens | m | 0.15 0.35 | 1 cm wrong makes distances about 4 % wrong.
det rock_h | Lowest rock that counts | m | 0.02 0.2 |
det pit_deep | A crater is at least this deep in the picture | m | 0.01 0.1 | The network shows about a third of the true depth.
det pit_width | A crater is at least this wide | m | 0.05 0.5 |
det pit_area | A crater is at least this big | m2 | 0.002 0.1 |
cam pit_sure | Deeper than this counts from the first picture | m | 0.01 0.2 | Else a second picture must show it too.
cam act_near_m | Nearer than this everything counts at once | m | 0.3 1.5 |
cam max_latency_s | Drops pictures older than | s | 0.8 4 |
fa camera_stale_s | Stands still without a good picture for | s | 1 10 |

# Steering control on the STM32
stm kp_head | Heading error to turn rate | 1/s | 0 10 |
stm kff_rate | Power per turn rate | us per rad/s | 0 200 |
stm kp_rate | Power per turn rate error | us per rad/s | 0 200 |
stm ki_rate | Power per lasting error | us per rad | 0 200 |
stm i_max | Most power for the lasting error | us | 0 200 |
stm w_max | Fastest turn rate while driving | rad/s | 0.2 3 |

# Driving by hand
fw MANUAL_SCALE | Full stick gives this share of 500 us | | 0.1 0.6 | Needs flashing.
fw MANUAL_W_MAX | Full steering turns with | rad/s | 0.5 4 | Needs flashing.

# Size of the rover and sensors
fa front_x | Front of the tyres ahead of the middle | m | 0.2 0.5 |
fa back_x | Back of the bucket behind the middle | m | -0.9 -0.3 |
fa half_width | Half width over the tyres | m | 0.15 0.4 |
fa pivot_x | Turns round a point ahead of the middle by | m | -0.4 0.4 |
arg lidar_yaw | Direction of the lidar | rad | -3.2 3.2 | From the wall test of 28 December: -1.971.

# Arena
fa fence | Fence inside the glass walls | | | Only with a route, and best with the white boards: alone, 5 of 16 simulated runs still hit a wall 3 times. Moves points that are too near a wall.
fa fence_m | The fence is inside the walls by | m | 0.1 0.6 | Not at the far wall behind the excavation zone: there it stops 60 cm short.
fa board_fix | Corrects its position by the four white boards | | | Flat, 25 x 25 cm, their middle 27 cm above the sand. Measure them in below. Without the fence it still hits walls.
fa dig_pick | Picks another dig point when there is no room | | | Your dig point is used as long as it is free. Needs the length, width and start distances below.
fa arena_back | Start: rover's middle to the wall behind it | m | 0.3 8 |
fa arena_left | Start: rover's middle to the wall at its left | m | 0.3 4.7 |
fa arena_long | Length of the arena | m | 4 15 |
fa arena_wide | Width of the arena | m | 2 10 |
fa board_back_1 | Wall behind: corner to the middle of board 1 | m | 0.1 2 | The corner behind the rover on the left.
fa board_back_2 | Wall behind: corner to the middle of board 2 | m | 0.1 2 |
fa board_left_1 | Left wall: corner to the middle of board 1 | m | 0.1 2 |
fa board_left_2 | Left wall: corner to the middle of board 2 | m | 0.1 2 |

# Roll filter
arg level | Roll filter for the lidar | | | Takes out echoes that hit the sand because the rover rocks. Read the level first.
tilt nose | Level floor: the board says, nose | deg | -20 20 | Comes from the button above.
tilt left | Level floor: the board says, left side | deg | -20 20 | Comes from the button above.
stm tilt_x_axis_deg | Direction of the board | deg | -180 180 | 145.8 from the pictures of 28 December. Only changes when the board is moved.
"""
# not offered: set by the run part, for modes the arena does not use, never read by the program, or not allowed (snap uses the walls)
SKIP = {'speed_file', 'use_camera', 'turn_mode', 'variable_speed', 'pivot_margin', 'arc_check', 'gap_aim_max_deg', 'age_correct', 'memory', 'memory_age_s', 'memory_range', 'commit_s', 'measured_pose',
        'wedge_deg', 'reverse_enabled', 'reverse_speed', 'reverse_s', 'reverse_turn_rate', 'reverse_block_s', 'back_tol', 'enabled', 'port', 'baud', 'tilt_zero_deg'}
STEP_NAMES = {'s': 'time', 'x': 'ahead', 'y': 'left', 'do': 'there', 'hz': 'shakes per s', 'see': 'sees with', 'mode': 'AUTO does', 'move_deg_s': 'move speed', 'zero_raw': 'lift zero (encoder)', 'steps': '', 'poses': 'pose', 'points': 'point',
              'sequences': '', 'run': '', 'set': '', 'dig': 'digging uses', 'dump': 'dumping uses'}


# ---------------------------------------------------------------- the config files
def typed(text):
    text = text.strip()
    if text in ('true', 'false'):
        return text == 'true'
    try:
        return int(text)
    except ValueError:
        try:
            return float(text)
        except ValueError:
            return text


def written(v, like):
    """v as the file must have it: ROS refuses 1 where the program declared 1.0."""
    if isinstance(like, bool):
        return 'true' if v else 'false'
    return str(int(v)) if isinstance(like, int) else repr(float(v))


def read_yaml(text, node):
    """{key: (value, note)} of one node's plain settings."""
    out, on, key = {}, False, None
    for line in text.splitlines():
        if re.match(r'\w+:', line):
            on = line.startswith(node + ':')
        m = re.match(r'    (\w+):\s+([^\s#\[{][^#]*?)\s*(?:#\s*(.*))?$', line)
        if on and m:
            key = m[1]
            out[key] = typed(m[2]), m[3] or ''
        elif on and key and re.match(r'\s{12,}#', line):                # its note goes on in the next line
            out[key] = out[key][0], f"{out[key][1]} {line.strip(' #')}"
    return out


def write_yaml(text, node, key, value):
    """The text with that one value changed (or added at the end of the node's part); notes and all other lines stay as they are."""
    lines, on, last = text.split('\n'), False, 0
    for i, line in enumerate(lines):
        if re.match(r'\w+:', line):
            on = line.startswith(node + ':')
        if on and line.strip():
            last = i
        m = re.match(rf'(    {key}:\s+)([^#]*?)(\s*)(#.*)?$', line)
        if on and m:
            lines[i] = (m[1] + value).ljust(len(m[1] + m[2] + m[3]) - 1) + ' ' + m[4] if m[4] else m[1] + value
            return '\n'.join(lines)
    assert last, f'no part for {node}'
    return '\n'.join(lines[:last + 1] + [f'    {key}: {value}'] + lines[last + 1:])


def described():
    """[(group, store.key, name, unit, least, most, note)] from VALUES."""
    group, out = '', []
    for line in VALUES.strip().splitlines():
        if line.startswith('#'):
            group = line[2:]
        elif line.strip():
            where, name, unit, limits, note = (c.strip() for c in line.split('|'))
            lo, hi = (float(v) for v in limits.split()) if limits else (None, None)
            out.append((group, where.replace(' ', '.'), name, unit, lo, hi, note))
    return out


def values(data, read):
    """{id: (value, note in the file)} as the next run would get them. read(path) -> text of a file."""
    base, arena = read(BASE), read(ARENA)
    out = {f'fa.{k}': v for k, v in {**read_yaml(base, 'forward_avoid'), **read_yaml(arena, 'forward_avoid')}.items()}
    out |= {f'stm.{k}': v for k, v in read_yaml(read(STM), 'stm_bridge').items()} | {f'cam.{k}': v for k, v in read_yaml(arena, 'camera_hazards').items()}
    out['cm.time_before_collision'] = typed(re.search(r'time_before_collision: ([\d.]+)', read(BRAKE))[1]), ''
    zero = ZERO.search(read(STM))
    out |= {'tilt.nose': (float(zero[2]), ''), 'tilt.left': (float(zero[3]), '')}
    limits = ast.literal_eval(re.search(r'^CFG = (\{.*?^\})', (ROOT / 'packages/zane_drive/zane_drive/cam_detect.py').read_text(encoding='utf-8'), re.M | re.S)[1])
    out |= {f'det.{k}': (v, '') for k, v in limits.items()} | {'arg.level': (False, ''), 'arg.lidar_yaw': (yaw0(), '')}
    return out | {k: (v, '') for k, v in data['set'].items()}


ZERO = re.compile(r'(tilt_zero_deg: )\[([-\d.]+), ([-\d.]+)\]')


def yaw0():
    return float(re.search(r"'lidar_yaw', default_value='(-?[\d.]+)'", (ROOT / LAUNCH).read_text(encoding='utf-8'))[1])


def on_disk(path):
    return (ROOT / path).read_text(encoding='utf-8')


def in_git(path):
    return subprocess.run(['git', 'show', f'{TESTED}:{path}'], cwd=ROOT, capture_output=True, text=True, encoding='utf-8', check=True).stdout


def listed(data):
    """What the page shows: every value with its name, limits, note and what the last commit had."""
    now, known = values(data, on_disk), described()
    try:
        old = values(data, in_git)
    except (subprocess.CalledProcessError, OSError, TypeError):
        old = {}
    names = {k for _, k, *_ in known}
    rest = [('Rarely needed', k, k.split('.')[1].replace('_', ' '), '', None, None, '') for k in now if k not in names and k[:3] in ('fa.', 'stm') and k.split('.')[1] not in SKIP]
    return [dict(id=k, group=g, name=n, unit=u, lo=lo, hi=hi, note=note, more=now[k][1], value=now[k][0], tested=MEASURED.get(k, old.get(k, now[k])[0]), whole=isinstance(now[k][0], int) and not isinstance(now[k][0], bool))
            for g, k, n, u, lo, hi, note in known + rest if k in now]


def store(data, changed):
    """Writes changed values {id: v} into their files or into data['set']."""
    now, texts = values(data, on_disk), {}
    for k, v in changed.items():
        where, key = k.split('.')
        if where in ('det', 'fw', 'arg'):
            data['set'][k] = v
            continue
        path = {'stm': STM, 'tilt': STM, 'cm': BRAKE}.get(where, ARENA)
        text = texts.get(path) or on_disk(path)
        if where == 'cm':
            texts[path] = re.sub(r'(time_before_collision: )[\d.]+', lambda m: m[1] + written(v, 1.0), text)
        elif where == 'tilt':
            texts[path] = ZERO.sub(lambda m: f'{m[1]}[{float(v) if key == "nose" else m[2]}, {float(v) if key == "left" else m[3]}]', text)
        else:
            texts[path] = write_yaml(text, {'fa': 'forward_avoid', 'stm': 'stm_bridge', 'cam': 'camera_hazards'}[where], key, written(v, now[k][0]))
    for path, text in texts.items():
        (ROOT / path).write_text(text, encoding='utf-8', newline='\n')


# ---------------------------------------------------------------- dig and dump
def aim(data, step, k):
    """Tilt (us) or lift (deg) a step goes to, None = stays."""
    v = step[k]
    return None if v == '' else next((p[k] for p in data['poses'] if p['name'] == v), v)


def segments(data, steps):
    """What the STM32 makes of the steps (start_bucket in main.cpp), from the idle pose: [[start s, length s, tilt from, to, lift from, to, drive, shake deg]]"""
    idle = data['poses'][0]
    t, l, at, out = idle['tilt'], idle['lift'], 0.0, []
    for s in steps:
        t1, l1 = (old if (new := aim(data, s, k)) is None else new for k, old in (('tilt', t), ('lift', l)))
        ms = round(s['s'] * 1000) if s['s'] else max(50, int(max(abs(t1 - t), 2 * abs(l1 - l)) * 1000 / (data['move_deg_s'] * 2000 / 270)))
        out.append([at, ms / 1000, t, t1, l, l1, s['drive'], s['shake']])
        t, l, at = t1, l1, at + ms / 1000
    return out


def used(data, what):
    return next(q for q in data['sequences'] if q['name'] == data[what])['steps']


def header(data):
    """firmware/stm32_esc/src/sequences.h"""
    f, idle, now = lambda v: f'{float(v)!r}f', data['poses'][0], values(data, on_disk)
    top = max(aim(data, s, 'lift') or 0 for w in ('dig', 'dump') for s in used(data, w))

    def table(what):
        rows = [[*('STAY' if (v := aim(data, s, k)) is None else str(v) for k in ('tilt', 'lift')), str(s['drive']), str(round((s['s'] or 0) * 1000)), f(s['shake']), f(s['hz'])] for s in used(data, what)]
        return '\n'.join(f"  {{{', '.join(r)}}},".ljust(44) + '// ' + re.sub(r'[^\w .,:+-]', ' ', s['what']).strip() for r, s in zip(rows, used(data, what)))
    return f"""// Made by bench/dashboard.py out of bench/dashboard.json: change it in the dashboard, not here.
#pragma once
#define LIFT_TOP {max(top, idle['lift'])}          // deg from the dig start up to the highest place it goes to, never driven further
#define LIFT_ZERO_RAW {data['zero_raw']}    // what the encoder reads at lift 0 = dig start
static const int IDLE_TILT = {idle['tilt']}, IDLE_LIFT = {idle['lift']};   // us, deg
static const float MOVE_DEG_S = {f(data['move_deg_s'])};             // steps without a time: degrees of the tilt servo per second
static const float TURN_LEAD_S = {f(now['fw.TURN_LEAD_S'][0])}, MANUAL_SCALE = {f(now['fw.MANUAL_SCALE'][0])}, MANUAL_W_MAX = {f(now['fw.MANUAL_W_MAX'][0])};
struct Step {{ int tilt, lift, drive, ms; float shake_deg, shake_hz; }};   // us, deg, us (+ forward), ms (0 = as long as the move needs)
static const int STAY = -1, MAX_STEPS = 24;
static const Step DIG[] = {{
{table('dig')}
}};
static const Step DUMP[] = {{
{table('dump')}
}};
"""


def digest(head):
    """Which STM32 program these steps make: they and its code, without the notes."""
    return hashlib.sha1(re.sub(r'//.*', '', head + ''.join(map(on_disk, FIRMWARE))).encode()).hexdigest()


# ---------------------------------------------------------------- the run
def way(run):
    return ';'.join(f"{p['x']:g},{p['y']:g}" + (f",{'E' if p['do'] == 'dig' else p['do'][0].upper()}{p['turn']:g}" if p['do'] else '') for p in run['points'])


def test_args(data):
    """Arguments of bench/arena_test.sh"""
    run, now = data['run'], values(data, on_disk)
    more = [f"lidar_yaw:={now['arg.lidar_yaw'][0]:g}"] * (now['arg.lidar_yaw'][0] != yaw0()) + ['level:=true'] * bool(now['arg.level'][0])
    if run['mode'] in ('spot', 'once'):
        return ['0', '', *['loop:=true'] * (run['mode'] == 'spot'), *more]
    if run['mode'] == 'free':
        return ['3' if run['see'] == 'camera' else '1', '', *more]
    return [{'lidar': '2', 'low': '4'}.get(run['see'], '5'), way(run), 'loop:=true', *more]


# ---------------------------------------------------------------- checks
def check(data, changed):
    """(what stops it, what only looks odd)"""
    bad, odd = [], []

    def num(v, lo, hi, what, whole=False):
        ok = isinstance(v, (int, float)) and not isinstance(v, bool) and lo <= v <= hi and (not whole or v == int(v))
        if not ok:
            bad.append(f"{what}: {'a whole number ' if whole else ''}from {lo:g} to {hi:g}, not {'empty' if v is None else v}")
        return ok
    known = {k: (n, lo, hi) for _, k, n, _, lo, hi, _ in described()}
    now = values(data, on_disk)
    for k, v in changed.items():
        n, lo, hi = known.get(k, (k, None, None))
        if k not in now:
            bad.append(f'{k}: unknown')
        elif isinstance(now[k][0], bool):
            if not isinstance(v, bool):
                bad.append(f'{n}: on or off')
        else:
            old = abs(now[k][0]) or 1.0
            num(v, *((lo, hi) if lo is not None else (-10 * old, 10 * old)), n, isinstance(now[k][0], int))
    if bad:
        return bad, odd
    get = lambda k: changed.get(k, now[k][0])
    if get('fa.camera_max_speed') / get('fa.mps_per_us') < get('fa.min_us') - 1:
        odd.append(f"Top speed {get('fa.camera_max_speed'):g} is {get('fa.camera_max_speed') / get('fa.mps_per_us'):.0f} us, less than the least drive power ({get('fa.min_us'):g} us)")

    if get('arg.level') and not (get('tilt.nose') or get('tilt.left')):
        bad.append('Roll filter: put the rover on a level floor and press Read the level first')

    names = [p['name'] for p in data['poses']]
    if names[:2] != ['idle', 'dig start'] or len(set(names)) < len(names) or '' in names:
        bad.append('Every pose needs its own name; the first two stay idle and dig start')
    for p in data['poses']:
        num(p['tilt'], 902, 2500, f"Pose {p['name']}, tilt", True)
        num(p['lift'], 0, 450, f"Pose {p['name']}, lift", True)
    num(data['zero_raw'], 0, 4095, 'Lift zero', True)
    num(data['move_deg_s'], 10, 200, 'Move speed')
    names = [q['name'] for q in data['sequences']]
    if len(set(names)) < len(names) or '' in names:
        bad.append('Every sequence needs its own name')
    for what in ('dig', 'dump'):
        if data[what] not in names:
            bad.append(f'Choose which sequence is used for {what}')
    for q in data['sequences']:
        if not 1 <= len(q['steps']) <= 24:
            bad.append(f"{q['name']}: 1 to 24 steps")
        for i, s in enumerate(q['steps']):
            at = f"{q['name']}, step {i + 1}"
            for k, lo, hi in (('tilt', 902, 2500), ('lift', 0, 450)):
                if aim(data, s, k) is not None:
                    num(aim(data, s, k), lo, hi, f'{at}, {k}', True)
            num(s['drive'], -300, 300, f'{at}, drive', True)
            if s['s'] is not None:
                num(s['s'], 0.05, 30, f'{at}, time')
            num(s['shake'], 0, 45, f'{at}, shake')
            num(s['hz'], 0, 5, f'{at}, shakes per second')
            if s['shake'] and not s['hz']:
                odd.append(f'{at}: it does not shake, the shakes per second are 0')
            if isinstance(s['drive'], int) and 0 < abs(s['drive']) < 95:
                odd.append(f'{at}: drive {s["drive"]} is less than the 95 us that move the rover')
    if bad:
        return bad, odd
    for q in data['sequences']:
        seg, idle = segments(data, q['steps']), data['poses'][0]
        if seg[-1][0] + seg[-1][1] > 55:
            bad.append(f"{q['name']}: {seg[-1][0] + seg[-1][1]:.0f} s. The Pi gives up after 60 s, so 55 at most")
        if q['name'] not in (data['dig'], data['dump']):
            continue
        if (seg[-1][3], seg[-1][5]) != (idle['tilt'], idle['lift']):
            odd.append(f"{q['name']} does not end in the idle pose: it drives on with the bucket like that")
        for i, (_, secs, t0, t1, l0, l1, _, shake) in enumerate(seg):
            if abs(l1 - l0) / secs > 500:
                odd.append(f"{q['name']}, step {i + 1}: the lift cannot do {abs(l1 - l0):.0f} deg in {secs:g} s, it comes later")
            if max(t0, t1) > 2100:
                odd.append(f"{q['name']}, step {i + 1}: tilt {max(t0, t1)} is further than it has ever been driven (2100)")
            if shake and min(t0, t1) - shake * 2000 / 270 < 902:
                odd.append(f"{q['name']}, step {i + 1}: the shaking is cut off at tilt 902, the lowest it has ever been driven")
    if max(aim(data, s, 'lift') or 0 for w in ('dig', 'dump') for s in used(data, w)) > 345:
        bad.append('Lift over 345: the travel must fit into one turn, else it can be a whole turn wrong after switching on')
    run = data['run']
    if run['mode'] not in ('spot', 'once', 'route', 'free') or run['see'] not in ('all', 'low', 'lidar', 'camera'):
        bad.append('What AUTO does: not known')
    if run['mode'] == 'route':
        if run['see'] == 'camera':
            bad.append('The whole run needs the lidar: choose lidar, or lidar and camera')
        if not run['points']:
            bad.append('The run has no points')
        for i, p in enumerate(run['points']):
            for k, v in (('ahead', p['x']), ('left', p['y'])):
                num(v, -20, 20, f'Point {i + 1}, {k}')
            num(p['turn'], -180, 180, f'Point {i + 1}, turn')
            if p['do'] not in ('', 'turn', 'dig', 'dump'):
                bad.append(f'Point {i + 1}: what it does there is not known')
            if p['do'] == 'turn' and not p['turn']:
                bad.append(f'Point {i + 1}: a turn of 0 degrees')
        if not bad and run['points'][-1]['do']:
            odd.append('The last point is not a plain one: the next round starts from there')
    if run['mode'] == 'free' and run['see'] not in ('lidar', 'camera'):
        odd.append('Forward without a goal has only lidar alone or camera alone: it takes the lidar')
    return bad, odd


def diff(a, b, at=''):
    """What changed, in words."""
    if isinstance(a, dict) and isinstance(b, dict):
        for k in {**a, **b}:
            yield from diff(a.get(k), b.get(k), f'{at} {STEP_NAMES.get(k, k)}'.rstrip())
    elif isinstance(a, list) and isinstance(b, list):
        for i in range(max(len(a), len(b))):
            p, q = (v[i] if i < len(v) else None for v in (a, b))
            yield from diff(p, q, f"{at} {(q or p).get('name', i + 1) if isinstance(q or p, dict) else i + 1}{' step' if 'steps' in (q or p) else ''}")
    elif a != b:
        word = lambda v: 'nothing' if v in (None, '') else 'new' if isinstance(v, (dict, list)) else f'{v:g}' if isinstance(v, float) else str(v)
        yield f'{at.strip()}: ' + ('added' if a is None and isinstance(b, dict) else 'removed' if b is None and isinstance(a, dict) else f'{word(a)} → {word(b)}')


# ---------------------------------------------------------------- the rover
LISTEN = r'''
import json, subprocess, sys, time
import serial
what, s, start = sys.argv[1], serial.Serial('/dev/ttyAMA0', 115200, timeout=0.2), time.time()
def look(kinds, secs, until=lambda f: True):
    end = time.time() + secs
    while time.time() < end:
        t, x = s.readline().decode('ascii', 'replace').strip(), 0
        for c in t[1:-3]: x ^= ord(c)
        f = t[1:-3].split(',')
        if len(t) > 5 and t[0] == '#' and t[-3:] == '*%02X' % x and f[0] in kinds and until(f): return f
if what == 'flashed':
    print('ask BOOT0 low, then press reset', flush=True)
    look('ML', 300, lambda f: time.time() - int(f[1]) / 1000 > start - 0.3)      # its clock began after this question: it was reset
m, seen = look('M', 20), [look('L', 3) for _ in range(8)]
if not m or not all(seen): sys.exit(print('bad The STM32 does not answer. Is it on, and BOOT0 low?'))
raw, l = [int(f[2]) for f in seen], seen[-1]
if min(raw) < 0: sys.exit(print('bad The lift encoder does not answer.'))
if max(raw) - min(raw) > 12: sys.exit(print('bad The lift is still moving: hold it still and read again.'))
print('pose ' + json.dumps(dict(tilt=int(m[7]), raw=int(l[2]), count=int(l[9]), gain=int(l[4]), mode=m[2])), flush=True)
if what != 'read':
    if m[2] == 'A': print('ask Switch AUTO off on the transmitter', flush=True)
    end = time.time() + 900
    while (not m or m[2] == 'A') and time.time() < end: m = look('M', 5)
    s.close()
    if not m or m[2] == 'A' or subprocess.run(['sudo', '-n', 'systemctl', 'start', 'zane-run']).returncode: sys.exit(print('bad The rover program was not started.'))
'''
JOB, LOCK = {'n': 0, 'running': False, 'waiting': False, 'steps': [], 'ask': '', 'what': '', 'run': '', 'proc': None}, threading.Lock()


class Stop(Exception):
    pass


def run(cmd, send=None, secs=60, each=None):
    """(exit code, output). each(line) sees every line as it comes."""
    p = subprocess.Popen(cmd, cwd=ROOT, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    JOB['proc'], clock, out = p, threading.Timer(secs, p.kill), []
    clock.start()
    try:
        threading.Thread(target=lambda: (p.stdin.write(send or b''), p.stdin.close()), daemon=True).start()
        for line in p.stdout:
            out.append(line.decode('utf-8', 'replace').rstrip())
            if each:
                each(out[-1])
        return p.wait(), '\n'.join(out)
    finally:
        clock.cancel()


def pi(ip, cmd, **k):
    return run([*SSH, f'zane@{ip}', cmd], **k)


def log(text):
    with open(LOG, 'a', encoding='utf-8') as f:
        f.write(time.strftime('%F %T ') + text + '\n')


def step(text):
    JOB['steps'].append({'t': text, 'ok': None})


def end(ok, text=None):
    s = JOB['steps'][-1]
    s['ok'], s['t'], JOB['ask'], JOB['waiting'] = ok, text or s['t'], '', False
    log(('ok ' if ok else 'FAILED ') + s['t'])


def must(ok, text):
    if not ok:
        raise Stop(text)


def tail(text, n=3):
    return ' | '.join([x for x in text.splitlines() if x.strip()][-n:])[-400:]


def build():
    """The firmware's own checks (WSL) and the build, at once."""
    here = '/mnt/' + ROOT.as_posix().replace(':', '', 1).replace(ROOT.drive[0], ROOT.drive[0].lower(), 1)
    tests = f'set -o pipefail; cd {shlex.quote(here)} && g++ -o /tmp/dash_lift firmware/stm32_esc/test/test_lift.cpp && /tmp/dash_lift | tail -n 1 && python3 firmware/stm32_esc/test/bucket_timeline.py | tail -n 3'
    res = {}
    jobs = [threading.Thread(target=lambda: res.update(test=run(['wsl', '-d', 'Ubuntu-24.04', '-e', 'bash', '-c', tests], secs=120))),
            threading.Thread(target=lambda: res.update(build=run([shutil.which('pio') or 'pio', 'run', '-s', '-d', 'firmware/stm32_esc'], secs=240)))]
    [j.start() for j in jobs], [j.join() for j in jobs]
    must(res.get('test', (1, 'did not run'))[0] == 0, 'The firmware checks failed, nothing was sent: ' + tail(res.get('test', (1, ''))[1]))
    must(res.get('build', (1, 'did not run'))[0] == 0, 'The program does not build, nothing was sent: ' + tail(res.get('build', (1, ''))[1]))


def program():
    """Everything the rover runs: git's list, new files included."""
    out = subprocess.run(['git', 'ls-files', '-co', '--exclude-standard', 'packages', 'bench', 'firmware/stm32_esc/src'], cwd=ROOT, capture_output=True, text=True, check=True).stdout.split('\n')
    return [p for p in out if p and (ROOT / p).is_file()]


def package(data, flash):
    """The files for the Pi as one tar, text with Unix line ends."""
    limits = {k[4:]: v for k, v in data['set'].items() if k.startswith('det.')}
    files = {'zane-v2/' + p: (ROOT / p).read_bytes().replace(b'\r\n', b'\n') for p in program()} | {'.zane/cam_tune.json': json.dumps(limits).encode()}
    files |= {'fw/dashboard.bin': BIN.read_bytes()} if flash else {}
    out = io.BytesIO()
    with tarfile.open(fileobj=out, mode='w') as t:
        for name, text in files.items():
            info = tarfile.TarInfo(name)
            info.size, info.mode, info.mtime = len(text), 0o755 if text.startswith(b'#!') else 0o644, int(time.time())
            t.addfile(info, io.BytesIO(text))
    return out.getvalue()


# the installed packages are links to ~/zane-v2/packages; if not, they are built once. Then every program of a run is loaded, nothing is started
INSTALLED = r'''
source /opt/ros/jazzy/setup.bash; cd ~/zane-v2
check() { ( source install/setup.bash && python3 - <<'E'
import os, zane_drive
from ament_index_python.packages import get_package_share_directory as share
from zane_drive import arena, auto_launcher, camera_hazards, forward_avoid, gyro_odom, level_scan, stm_bridge
for a, b in ((zane_drive.__file__, 'zane_drive/zane_drive/__init__.py'), (forward_avoid.__file__, 'zane_drive/zane_drive/forward_avoid.py'), (share('zane_drive') + '/config/forward_avoid_arena.yaml', 'zane_drive/config/forward_avoid_arena.yaml'),
             (share('zane_bringup') + '/launch/run.launch.py', 'zane_bringup/launch/run.launch.py')):
    assert open(a).read() == open('packages/' + b).read(), a + ' is an old copy'
E
) 2>&1; }
check > /dev/null || { colcon build --symlink-install --packages-select zane_drive zane_bringup zane_description zane_viz > /tmp/build.txt 2>&1; check; }
'''


def said(line):
    """What a program on the Pi reports: shown to the operator."""
    if line.startswith('ask '):
        JOB.update(ask=line[4:])
    elif line.startswith('ready: BOOT0'):
        JOB.update(ask='BOOT0 high, then press reset', waiting=True)
    elif line.startswith('boot loader answered'):
        JOB.update(ask='', waiting=False)
        JOB['steps'][-1]['t'] = 'Flashing the STM32, do not touch it'
    elif line.startswith('pose '):
        JOB.update(ask='', pose=json.loads(line[5:]))


def push(data, ip, flash):
    try:
        if flash:
            step('Check dig and dump, build the STM32 program')
            build()
            end(True)
        step(f'Reach the Pi at {ip}')
        code, out = pi(ip, 'pgrep -f "[r]un.launch.py" > /dev/null && echo driving; true', secs=15)
        must(code != 255, f'Saved on the laptop, but the Pi does not answer at {ip}. Is it on, is the address right? Then press Set values again.')
        if 'driving' in out:
            JOB['ask'] = 'Switch AUTO off on the transmitter'
            code, _ = pi(ip, 'for i in $(seq 600); do pgrep -f "[r]un.launch.py" > /dev/null || exit 0; sleep 1; done; exit 1', secs=620)
            must(code == 0, 'AUTO is still on: switch it off and press Set values again.')
        end(True)
        step('Copy the program and the values, set what AUTO does')
        code, out = pi(ip, 'mkdir -p ~/fw ~/.zane && tar x -C ~ && bash ~/zane-v2/bench/arena_test.sh ' + ' '.join(map(shlex.quote, test_args(data))), send=package(data, flash), secs=60)
        must(code == 0, 'The values did not arrive: ' + tail(out))
        end(True)
        step('Check that the rover will start what was copied')
        code, out = pi(ip, INSTALLED, secs=180)
        must(code == 0, 'The program was copied but does not start on the Pi: ' + tail(out))
        end(True)
        if flash:
            step('Flash the STM32')
            pi(ip, 'pkill -f "[s]tm_flash.py"', secs=15)               # one still waiting for older values; on its own, or it ends the shell that starts the new one
            code, out = pi(ip, 'sudo -n systemctl stop zane-run; python3 -u ~/zane-v2/bench/stm_flash.py ~/fw/dashboard.bin', secs=1000, each=said)
            must(code == 0 and 'FLASHED and verified' in out, 'Not flashed: ' + tail(out))
            STATE.write_text(json.dumps({'stm32': digest(HEADER.read_text(encoding='utf-8'))}))
            end(True, 'STM32 flashed and verified')
        code, out = pi(ip, 'systemctl is-active zane-run', secs=15)
        if flash or out.strip() != 'active':
            step('Start the rover program')
            code, out = pi(ip, 'sudo -n systemctl stop zane-run; python3 -u - ' + ('flashed' if flash else 'start'), send=LISTEN.encode(), secs=1200, each=said)
            must(code == 0 and 'pose ' in out, tail(out).replace('bad ', '') or 'The rover program was not started.')
            end(True)
        step('Ready. It drives when you switch to AUTO')
        end(True)
    except Stop as e:
        end(False, str(e))
    except Exception as e:                                        # the page must say so, whatever it was
        end(False, f'{type(e).__name__}: {e}')
        raise
    finally:
        JOB['running'] = False


def get(ip, cmd, to, gz):
    """A tar the Pi writes to its output, unpacked into the folder `to`."""
    p = subprocess.Popen([*SSH, '-o', 'ServerAliveInterval=5', '-o', 'ServerAliveCountMax=4', f'zane@{ip}', cmd], stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
    clock = threading.Timer(1200, p.kill)
    clock.start()
    try:
        with tarfile.open(fileobj=p.stdout, mode='r|gz' if gz else 'r|') as t:
            t.extractall(to, filter='data')
        p.stdout.read()
        must(p.wait() == 0, 'The copy broke off. Press Fetch bag again.')
    except (tarfile.TarError, EOFError, OSError) as e:
        raise Stop(f'The copy broke off ({type(e).__name__}): is the rover still in reach? Press Fetch bag again.')
    finally:
        clock.cancel()
        p.kill()


def runs():
    """The runs that have been read, the newest first."""
    out = []
    for f in sorted(BAGS.glob('run_*/report.json'), reverse=True)[:40]:
        r = json.loads(f.read_text(encoding='utf-8'))
        out.append({k: r.get(k) for k in ('run', 'started', 'secs', 'metres', 'rounds', 'digs', 'dumps', 'broken')} | {'bad': len(r.get('bad', []))})
    return out


def fetch(ip):
    new = BAGS / '.new'
    try:
        step(f'Reach the Pi at {ip}')
        code, out = pi(ip, 'pgrep -f "[r]un.launch.py" > /dev/null && echo driving; cd ~/bags 2> /dev/null && for r in $(ls -d run_* | tail -n 60); do echo "$r $(du -sm $r | cut -f1) $([ -d $r/camera ] && echo pictures)"; done; true', secs=30)
        must(code != 255, f'The Pi does not answer at {ip}. Is it on, is the address right?')
        must('driving' not in out.split(), 'The run is still being recorded: switch AUTO off, wait 5 s, then press Fetch bag again.')
        there = {q[0]: q for x in out.splitlines() if (q := x.split()) and RUN.fullmatch(q[0])}
        here = [p.name for p in BAGS.glob('run_*') if RUN.fullmatch(p.name)] if BAGS.exists() else []
        todo = [n for n in sorted(there) if n > max(here, default='')]
        late = [n for n in sorted(there)[-10:] if n in here and 'pictures' in there[n] and not (BAGS / n / 'camera').exists()]       # broke off last time
        end(True, f"{len(todo)} new run{'s' * (len(todo) != 1)} on the rover" if todo else 'No new run on the rover')
        BAGS.mkdir(exist_ok=True)
        free, need = shutil.disk_usage(BAGS).free / 1e6, sum(int(there[n][1]) for n in todo)
        must(free > need + 1000, f'The laptop has only {free:.0f} MB free, the new runs need {need} MB.')
        for i, n in enumerate(todo):
            shutil.rmtree(new, ignore_errors=True)
            step(f'Copy run {i + 1} of {len(todo)}, from {n[13:15]}:{n[15:17]}')
            get(ip, f'tar cz -C ~/bags --exclude=camera {n}', new, True)
            (new / n).rename(BAGS / n)
            end(True)
            read_run(n)
        for n in [*late, *(n for n in todo if 'pictures' in there[n])]:
            shutil.rmtree(new, ignore_errors=True)
            step(f'Copy the camera pictures of {n[13:15]}:{n[15:17]}')
            get(ip, f'tar c -C ~/bags {n}/camera', new, False)
            (new / n / 'camera').rename(BAGS / n / 'camera')
            end(True)
        if todo:
            step('Ready: map and brief are under Runs')
            end(True)
    except Stop as e:
        end(False, str(e))
    except Exception as e:                                        # the page must say so, whatever it was
        end(False, f'{type(e).__name__}: {e}')
        raise
    finally:
        shutil.rmtree(new, ignore_errors=True)
        JOB['running'] = False


def read_run(n):
    """Map and brief of one recording; what went wrong in it goes to the log too."""
    step(f'Make the map and the brief of {n[13:15]}:{n[15:17]}')
    code, out = run([str(READER), 'bench/run_report.py', f'bags/{n}'], secs=300)
    must(code == 0, 'The recording was copied but not read: ' + tail(out))
    r = json.loads((BAGS / n / 'report.json').read_text(encoding='utf-8'))
    end(True)
    for t in [r['broken']] if 'broken' in r else r['bad']:
        log(f'PROBLEM {n}: {t}')
    JOB['run'] = n


def start_fetch(a):
    ip = address(a)
    with LOCK:
        must(not JOB['running'], 'Still at work.')
        JOB.update(n=JOB['n'] + 1, running=True, waiting=False, steps=[], ask='', what='Fetch bag')
    old = json.loads(DATA.read_text(encoding='utf-8'))
    if old['pi'] != ip:                                           # the address is kept without Set values
        DATA.write_text(json.dumps(old | {'pi': ip}, indent=1, ensure_ascii=False) + '\n', encoding='utf-8', newline='\n')
    log('FETCH')
    threading.Thread(target=fetch, args=(ip,), daemon=True).start()
    return {'ok': True}


def read_pose(data, ip):
    """Where the mechanism stands now: tilt us, lift deg from the lift zero of these data."""
    must(not JOB['running'], 'Still at work on the last values.')
    code, out = pi(ip, 'pgrep -f "[r]un.launch.py" > /dev/null && { echo "bad AUTO is on: switch it off first."; exit 1; }; sudo -n systemctl stop zane-run; python3 -u - read', send=LISTEN.encode(), secs=40)
    must(code != 255, f'The Pi does not answer at {ip}.')
    line = next((x for x in out.splitlines() if x.startswith('pose ')), None)
    must(line, tail(out, 1).replace('bad ', '') or 'No answer.')
    p = json.loads(line[5:])
    flashed_zero = p['raw'] * 360 / 4096 - p['count']               # the zero of the program that runs now, any whole turns
    p['lift'] = round(p['count'] + (flashed_zero - data['zero_raw'] * 360 / 4096 + 180) % 360 - 180)
    must(p['tilt'], 'The transmitter must be in MANUAL: without it the tilt servo has no position.')
    return p


def read_level(ip):
    """What the MPU board says now, deg (nose, left side): the rover stands on a level floor. bench/tilt_check.py only listens."""
    must(not JOB['running'], 'Still at work on the last values.')
    code, out = pi(ip, 'pgrep -f "[r]un.launch.py" > /dev/null && { echo "AUTO is on: switch it off first."; exit 1; }; sudo -n systemctl stop zane-run; python3 -u -', send=(ROOT / 'bench/tilt_check.py').read_bytes(), secs=40)
    must(code != 255, f'The Pi does not answer at {ip}.')
    m = re.search(r'^(-?[\d.]+) (-?[\d.]+)$', out.replace('\r', ''), re.M)
    must(code == 0 and m, tail(out, 1) or 'No answer.')
    nose, left = float(m[1]), float(m[2])
    must(max(abs(nose), abs(left)) <= 20, f'The board says {nose} and {left} degrees: is the floor level?')
    return {'nose': nose, 'left': left}


# ---------------------------------------------------------------- the page
class Page(http.server.BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def answer(self, body, kind='application/json', code=200):
        body = body if isinstance(body, bytes) else json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', kind + '; charset=utf-8')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def ours(self):                                               # no other web page may set anything here
        return self.headers.get('Host') in (f'127.0.0.1:{PORT}', f'localhost:{PORT}')

    def do_GET(self):
        if not self.ours():
            return self.answer({'error': 'no'}, code=403)
        if self.path == '/':
            return self.answer(PAGE.read_bytes(), 'text/html')
        if self.path == '/api/job':
            return self.answer({k: v for k, v in JOB.items() if k != 'proc'})
        if self.path == '/api/state':
            data = json.loads(DATA.read_text(encoding='utf-8'))
            return self.answer({'data': data, 'values': listed(data)})
        if self.path == '/api/runs':
            return self.answer(runs())
        name = self.path.removeprefix('/api/run/')
        if RUN.fullmatch(name) and (BAGS / name / 'report.json').is_file():
            return self.answer((BAGS / name / 'report.json').read_bytes())
        self.answer({'error': 'not found'}, code=404)

    def do_POST(self):
        if not self.ours() or self.headers.get('Content-Type') != 'application/json':
            return self.answer({'error': 'no'}, code=403)
        try:
            ask = json.loads(self.rfile.read(int(self.headers['Content-Length'])))
            self.answer({'/api/check': checked, '/api/set': set_values, '/api/fetch': start_fetch, '/api/read': lambda a: read_pose(a['data'], address(a)), '/api/level': lambda a: read_level(address(a))}[self.path](ask))
        except Stop as e:
            log(f'FAILED {self.path[5:]}: {e}')
            self.answer({'error': str(e)})
        except (KeyError, TypeError, ValueError, StopIteration, AttributeError) as e:
            self.answer({'error': f'Not understood: {type(e).__name__} {e}'}, code=400)


def address(a):
    must(re.fullmatch(r'\d{1,3}(\.\d{1,3}){3}', a['data'].get('pi', '')), 'The address of the Pi looks like 192.168.137.220')
    return a['data']['pi']


def checked(a):
    data, changed = a['data'], a['changed']
    bad, odd = check(data, changed)
    old = json.loads(DATA.read_text(encoding='utf-8'))
    names, now = {k: n for _, k, n, *_ in described()}, values(old, on_disk)
    words = list(diff({k: v for k, v in old.items() if k != 'pi'}, {k: v for k, v in data.items() if k != 'pi'})) + [f'{names.get(k, k)}: {now[k][0]} → {v}' for k, v in changed.items() if k in now and now[k][0] != v]
    new = json.loads(json.dumps(data))
    new['set'].update({k: v for k, v in changed.items() if k[:3] in ('det', 'fw.', 'arg')})
    last = json.loads(STATE.read_text()).get('stm32') if STATE.exists() else None
    return {'bad': bad, 'odd': odd, 'words': words, 'way': '' if bad else way(data['run']), 'flash': not bad and digest(header(new)) != last,
            'times': {} if bad else {q['name']: segments(data, q['steps']) for q in data['sequences']}}


def set_values(a):
    data, changed, ip = a['data'], a['changed'], address(a)
    bad, _ = check(data, changed)
    must(not bad, 'Not set. ' + '. '.join(bad))
    with LOCK:
        if JOB['running']:
            must(JOB['waiting'], 'Still at work on the last values.')
            waits, limit = JOB['proc'], time.time() + 20          # it only waits for BOOT0: these values replace the last ones
            pi(ip, 'pkill -f "[s]tm_flash.py"', secs=15)          # ends it on the Pi; a cut connection alone leaves it waiting there
            waits.kill()
            while JOB['running']:
                must(time.time() < limit, 'The last flashing could not be stopped. Restart the dashboard.')
                time.sleep(0.05)
        what = checked(a)
        store(data, changed)
        DATA.write_text(json.dumps(data, indent=1, ensure_ascii=False) + '\n', encoding='utf-8', newline='\n')
        HEADER.write_text(header(data), encoding='utf-8', newline='\n')
        JOB.update(n=JOB['n'] + 1, running=True, waiting=False, steps=[], ask='', what='Set values')
        log('SET ' + ('; '.join(what['words']) or 'nothing new'))
        step('Saved: ' + (f"{len(what['words'])} change{'s' * (len(what['words']) > 1)}" if what['words'] else 'nothing new'))
        end(True)
        threading.Thread(target=push, args=(data, ip, what['flash']), daemon=True).start()
    return {'ok': True}


if __name__ == '__main__':
    http.server.ThreadingHTTPServer.allow_reuse_address = False       # Windows would else share the port with another program without a word
    server = http.server.ThreadingHTTPServer(('127.0.0.1', PORT), Page)
    print(f'http://127.0.0.1:{PORT}', flush=True)
    if '--quiet' not in sys.argv:
        webbrowser.open(f'http://127.0.0.1:{PORT}')
    server.serve_forever()
