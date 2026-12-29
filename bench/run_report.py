"""One recorded run -> its map and a short brief (operator 2026-12-29), on the laptop:  train/.venv/Scripts/python bench/run_report.py bags/run_...
Writes report.json into the run's folder; bench/dashboard.py shows it (Runs). Everything comes from the bag: the way is the rover's own count (gyro and motor
power), so it drifts, by 60 to 80 cm at worst in 10 simulated minutes. Places are in the route's frame: x ahead, y left of where AUTO started."""
import json
import math
import re
import sys
import warnings
from collections import Counter
from pathlib import Path

import numpy as np

CELL = 0.05
WORK = {'EXCAVATE': 'dig', 'DUMP': 'dump'}


def rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read(folder):
    """{topic: [(s, message)]}, s from the first message"""
    warnings.simplefilter('ignore')
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    want = {'/rosout', '/odom_gyro', '/scan', '/tf_static', '/camera/map', '/camera/status', '/cmd_vel', '/cmd_vel_raw', '/stm/mode'}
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
    ends = [(t, float(m[1]), float(m[2])) for t, m in find(r'(?:route: round \d+ begins.*|goal reached:) ?at \((-?[\d.]+), ([+-]?[\d.]+)\)')]
    events, work = [dict(t=round(t0, 1), at=at(t0), kind='start', text='Starts')], []
    for t, m in find(r'bucket \d+: (EXCAVATE|DUMP)$', 'stm_bridge'):
        done = next((q for q in find(r'bucket \d+ (EXCAVATE|DUMP) (OK|ABORT|NOREPORT)', 'stm_bridge') if q[0] >= t and q[1][1] == m[1]), None)
        cut = done is None or done[1][2] == 'ABORT' and done[0] > off - 1.0          # switched off in the middle: not a fault
        ok, kind = bool(done) and done[1][2] == 'OK', WORK[m[1]]
        work.append((t, kind, ok, cut))
        p, planned = at(t), next((q for q in plan if q['do'] == kind), None)
        aside = planned and math.dist(p, (planned['x'], planned['y']))
        events.append(dict(t=round(t, 1), at=p, kind=kind, text=('Digs' if kind == 'dig' else 'Dumps') + (f', {aside * 100:.0f} cm from the point' if planned else '') + ('' if ok else ', cut off when AUTO ended' if cut else ', FAILED')))
        if not ok and not cut:
            bad.append(f"{'Digging' if kind == 'dig' else 'Dumping'} failed at {clock(t - t0)}: the STM32 said {done[1][2]}")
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
    things = []
    for _, m in b['/camera/map'] if len(od) else ():
        for q in json.loads(m.data):
            x, y = turn @ (np.array((q['x'], q['y'])) - start[:2])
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
        brief.append(f"Finished {many(len(ends), 'round')}, the last one ended {math.hypot(*ends[-1][1:]) * 100:.0f} cm from the start by its own count." if ends else 'No full round.')
    if work:
        brief.append(', '.join(f"{word} {many(good(w), 'time')}" + (f' ({len(w) - good(w)} not finished)' if good(w) < len(w) else '') for word, w in (('Dug', digs), ('dumped', dumps))) + '.')
    elif plan:
        brief.append('Never got to digging.')
    pits, rocks = (sum(q['kind'] == 'crater' for q in things), sum(q['kind'] != 'crater' for q in things))
    if b['/camera/map'] or seen:
        brief.append(f"The camera marked {many(pits, 'crater')} and {many(rocks, 'low obstacle')}" + (', its own pits may be among them.' if digs and pits else '.'))
    turns = find(r'blocked: turn')
    brief.append(f"Turned away from something {many(len(turns), 'time')}, backed out {many(len(backs), 'time')}.")
    return dict(run=name, started=re.sub(r'run_(\d{4})(\d\d)(\d\d)_(\d\d)(\d\d)(\d\d).*', r'\1-\2-\3 \4:\5', name), secs=round(off - t0, 1), t0=round(t0, 1), rounds=len(ends) if plan else None, metres=round(drive, 1), digs=good(digs), dumps=good(dumps),
                plan=plan, path=path, cells=cells, cell=CELL, things=things, events=[dict(e, t=round(e['t'] - t0, 1)) for e in events], brief=brief, bad=bad, odd=odd)


def main(folder):
    folder = Path(folder)
    try:
        out = report(folder.name, read(folder))
    except Exception as e:                                   # shown on the page
        out = dict(run=folder.name, started=folder.name[4:], broken=f'This recording cannot be read: {type(e).__name__}: {e}'[:300])
    (folder / 'report.json').write_text(json.dumps(out), encoding='utf-8')
    return out


if __name__ == '__main__':
    for f in sys.argv[1:]:
        r = main(f)
        print(r['run'], *([r['broken']] if 'broken' in r else [*r['brief'], *('BAD ' + x for x in r['bad']), *('odd ' + x for x in r['odd'])]), sep='\n   ')
