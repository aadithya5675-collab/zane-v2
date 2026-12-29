"""bench/run_report.py on made-up recordings: train/.venv/Scripts/python bench/test_run_report.py"""
import math
from types import SimpleNamespace as NS

from run_report import report


def bag(log, way, off, secs):
    """log: (s, node, text); way: (s, x, y); AUTO from 0 to off"""
    odom = [(t, NS(pose=NS(pose=NS(position=NS(x=x, y=y), orientation=NS(z=math.sin(.5), w=math.cos(.5)))))) for t, x, y in way]          # starts 1 rad turned
    return {'/rosout': [(t, NS(name=n, level=20, msg=m)) for t, n, m in log], '/odom_gyro': odom, '/scan': [], '/tf_static': [], '/camera/map': [], '/camera/status': [],
            '/cmd_vel': [], '/cmd_vel_raw': [], '/stm/mode': [(t / 5, NS(data='A' if t / 5 <= off else 'M')) for t in range(int(secs * 5))], 'secs': secs}


# dig and dump on the spot, switched off in the second dig: no fault
say = [(1, 'forward_avoid', 'sequence: 0.0 m driven, stopping')]
for t, n, what, end in ((2, 1, 'EXCAVATE', 'OK'), (18, 2, 'DUMP', 'OK'), (27, 3, 'EXCAVATE', 'ABORT')):
    say += [(t, 'stm_bridge', f'bucket {n}: {what}'), (t + (14 if what == 'EXCAVATE' else 8), 'stm_bridge', f'bucket {n} {what} {end}')]
r = report('run_20260101_100000', bag(say, [(t, 0.0, 0.0) for t in range(50)], 40, 50))
assert (r['digs'], r['dumps'], r['rounds'], r['plan'], r['bad'], r['odd']) == (1, 1, None, [], [], []) and 'Dug 1 time (1 not finished), dumped 1 time.' in r['brief'], r

# the same, but the board gave up while in AUTO: a fault
r = report('run_20260101_100000', bag(say, [(t, 0.0, 0.0) for t in range(80)], 70, 80))
assert len(r['bad']) == 1 and 'Digging failed' in r['bad'][0]

# two rounds of 4 m out and back along the direction it faced, a third begun
c, s = math.cos(1), math.sin(1)
way = [(t, c * d, s * d) for t in range(100) for d in [4 - abs(4 - t % 40 / 5)]]
say = [(0, 'forward_avoid', 'route from (0.00, 0.00) heading +57 deg: (4, 0) turn +90 deg, EXCAVATE -> (0, 0)')]
for k in (0, 40):
    say += [(k + 20, 'stm_bridge', f'bucket {k}: EXCAVATE'), (k + 21, 'stm_bridge', f'bucket {k} EXCAVATE OK'), (k + 40, 'forward_avoid', f'route: round {k // 40 + 2} begins after {k + 40} s at (0.03, -0.04) m from the start, heading +0 deg')]
r = report('run_20260101_100000', bag(say, way, 95, 100))
assert (r['rounds'], len(r['path']), r['digs'], r['bad'], r['odd']) == (2, 3, 2, [], []) and 'ended 5 cm from the start' in r['brief'][1], r
assert 18 < r['metres'] < 20 and [e['at'] for e in r['events'] if e['kind'] == 'dig'] == [[4.0, 0.0]] * 2 and r['plan'][0] == dict(x=4.0, y=0.0, do='dig')
print('run report ok')
