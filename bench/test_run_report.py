"""bench/run_report.py on made-up recordings: train/.venv/Scripts/python bench/test_run_report.py"""
import math
from types import SimpleNamespace as NS

import json

import numpy as np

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

# the second round digs half a metre further: measured from there
r = report('run_20260101_100000', bag(say + [(50, 'forward_avoid', 'route: digging at (3.60, +0.30) this time')], way, 95, 100))
assert [e['text'] for e in r['events'] if e['kind'] == 'dig'] == ['Digs, 0 cm from the point', 'Digs, 50 cm from the point'], r['events']


# ---- the possible issues: one made-up recording with each problem, and a clean one with none
S = lambda data: NS(data=data)
BOARD = dict(mode='A', nose=1.0, side=0.5, lift=10, goal=10, magnet=64, jumps=0, stuck=0, rx=1, pi=1, enc_err=0, mpu_err=0, resets=1)


def scan(t, share):
    r = np.full(100, np.inf)
    r[:int(share * 100)] = 2.0
    return NS(ranges=r, angle_min=0.0, angle_increment=.06, header=NS(frame_id='laser'))


def cmd(v):
    return NS(linear=NS(x=v), angular=NS(z=0.0))


def run(log=(), secs=200, off=190, x=lambda t: t / 100, lidar=lambda t: .4, raw=lambda t: True, sent=lambda t: True, cam=lambda t: 'ok 0.1', marks=(), board=lambda t: {}, tof=lambda t: [50.0, 50.0, 80.0], **change):
    ts = [i / 2 for i in range(secs * 2)]
    b = bag([(0, 'forward_avoid', 'route from (0.00, 0.00) heading +57 deg: (4, 0) turn +90 deg, EXCAVATE -> (0, 0)'), (180, 'forward_avoid', 'goal reached: at (0.01, +0.00) m from the start'), *log], [(t, x(t) * math.cos(1), x(t) * math.sin(1)) for t in ts], off, secs)
    b |= {'/scan': [(t, scan(t, lidar(t))) for t in ts], '/cmd_vel_raw': [(t, cmd(.2)) for t in ts if raw(t)], '/cmd_vel': [(t, cmd(.2 if sent(t) else 0.0)) for t in ts],
          '/camera/status': [(t, S(cam(t))) for t in ts], '/camera/map': [(t, S(json.dumps(list(marks)))) for t in (20, 21)],
          '/stm/serial': [(t, S(','.join(f'{k}={v}' for k, v in (BOARD | board(t)).items()))) for t in range(secs)], '/tof': [(t, S(tof(t))) for t in ts]}
    b.update(change)
    for k in [k for k, v in b.items() if v is None]:
        del b[k]
    return report('run_20260101_100000', b)['issues']


def has(found, level, words):
    assert any(i['level'] == level and words in i['what'] for i in found), (level, words, found)


assert run() == [], run()
say = lambda text, t=50, who='forward_avoid', n=1: [(t + 20 * k, who, text) for k in range(n)]
for level, words, kw in (
        ('look', 'almost nothing', dict(lidar=lambda t: 0.0)),
        ('look', 'saw little for about', dict(lidar=lambda t: .02 if 50 < t < 80 else .4)),
        ('bad', 'driving program stopped', dict(raw=lambda t: t < 50)),
        ('bad', 'almost nothing', dict(raw=lambda t: t < 50, lidar=lambda t: 0.0)),
        ('bad', 'camera program went silent', dict(cam=lambda t: 'ok 0.1', **{'/camera/status': [(t, S('ok 0.1')) for t in range(50)]})),
        ('bad', 'started more than once', dict(log=say('route from (0.00, 0.00) heading +0 deg: (4, 0) -> (0, 0)'))),
        ('bad', 'moved 12 times', dict(log=[(30 + k, 'forward_avoid', 'route: no room to dig there, digging at (7.00, +0.25) instead') for k in range(12)],
                                       marks=[dict(kind='crater', x=4 * math.cos(1), y=4 * math.sin(1), width=2.8, across=1.0, height=0.0)])),
        ('look', 'too wide to be real', dict(marks=[dict(kind='rock', x=1.0, y=1.0, width=1.5, across=0.2, height=0.2)])),
        ('look', 'no good picture', dict(cam=lambda t: 'invalid -1 late frame 3 s' if 50 < t < 60 else 'ok 0.1')),
        ('look', 'too old', dict(log=say('camera not ok (ok, last good frame 2.0 s ago): no forward driving', n=5))),
        ('look', 'Craters left no way', dict(log=say('route: the craters leave no way, driving across for 12 s'))),
        ('look', 'got stuck 1 time', dict(log=say('escape: not moving, pushing once'))),
        ('look', 'did not reach the angle', dict(log=say('turn done: asked +45 deg, turned +5 deg (not completed)'))),
        ('look', 'No room to turn', dict(log=say('wedged (cannot turn either way): escape mode', n=3))),
        ('look', 'Round 2 took', dict(log=say('route: round 2 begins after 30 s at (0.01, +0.00) m from the start, heading +0 deg', 30) + say('route: round 3 begins after 130 s at (0.01, +0.00) m from the start, heading +0 deg', 130))),
        ('look', 'from the start by its own count', dict(log=say('route: round 2 begins after 30 s at (0.90, +0.00) m from the start, heading +0 deg'))),
        ('bad', 'Digging ran without the lift 1 time (JUMP)', dict(log=say('bucket 1: EXCAVATE', who='stm_bridge') + say('bucket 1 EXCAVATE JUMP: servos held', 60, 'stm_bridge'))),
        ('look', 'held back', dict(sent=lambda t: not 50 < t < 60)),
        ('bad', 'link was lost', dict(log=say('STM32: mode AUTO, receiver LOST, pi_failsafe=False, gyro_calibrated=True, i2c_error=False', who='stm_bridge'))),
        ('bad', 'STM32 restarted', dict(log=say('STM32 restarted', who='stm_bridge'))),
        ('bad', "after an encoder jump", dict(board=lambda t: dict(stuck=2) if t > 50 else {})),
        ('bad', "encoder jumped 1 time", dict(board=lambda t: dict(jumps=int(t > 50)))),
        ('look', 'lift did not move', dict(board=lambda t: dict(stuck=int(t > 50)))),
        ('look', 'magnet reads 128', dict(board=lambda t: dict(magnet=128))),
        ('look', 'lift stayed', dict(board=lambda t: dict(goal=1000) if 50 < t < 60 else dict(goal='-') if t > 100 else {})),
        ('look', 'gyro failed 9', dict(board=lambda t: dict(mpu_err=min(max(t - 50, 0), 9)))),
        ('bad', 'no signal from the transmitter', dict(board=lambda t: dict(rx=int(not 50 < t < 60)))),
        ('bad', 'no commands from the Pi', dict(board=lambda t: dict(pi=int(not 50 < t < 60)))),
        ('look', 'leaned more than', dict(board=lambda t: dict(side=-22 if 50 < t < 60 else 0))),
        ('look', 'left distance sensor never answered', dict(tof=lambda t: [-2.0, 50.0, 0.0])),
        ('look', 'right distance sensor had no echo', dict(tof=lambda t: [50.0, -1.0, 0.0])),
        ('look', 'Distance sensor message 1 time', dict(log=say('tof: left and camera disagree by 40 cm', who='camera_hazards'))),
        ('look', 'battery went down to 10.1 V', {'/battery': [(t / 5, S(f'volts={12 - t / 500:.2f},amps=2.00,watts=24.0,wh={t / 1000:.3f},mah=1.0,run_s=1,shunt=R010')) for t in range(950)]}),
        ('info', 'it saw 1 crater of the camera as deep and 2 as flat', {'/luna': [(t, S([t, 0.0, 55.0, 900.0] * 10)) for t in range(10, 100)], 'log': say('luna: the crater at (1.0, 2.0) is one, 9 cm deep (only recorded)', 20, 'camera_hazards')
                                                                         + say('luna: no crater at (3.0, 2.0), it is flat there (only recorded)', 30, 'camera_hazards') + say('luna: no crater at (4.0, 2.0), it is flat there (only recorded)', 40, 'camera_hazards')}),
        ('look', 'TF-Luna had no echo', {'/luna': [(t, S([t, 0.0, 0.0, 20.0] * 10)) for t in range(10, 100)]}),
        ('look', 'TF-Luna sent nothing', dict(log=say('luna: no XIAO on USB', 5, 'camera_hazards'))),
        ('info', 'were not recorded', {'/stm/serial': None}),
        ('info', 'check "serial" could not run', {'/stm/serial': [(1, NS())]}),
        ('bad', 'gyro was not calibrated', dict(log=say('STM32: mode AUTO, receiver ok, pi_failsafe=False, gyro_calibrated=False, i2c_error=False', who='stm_bridge'))),
        ('bad', 'It never drove', dict(sent=lambda t: False)),
        ('look', 'Stood still', dict(x=lambda t: min(t, 50) / 25 + max(t - 90, 0) / 25)),
        ('look', 'ends in AUTO', dict(off=200)),
        ('look', 'two-wire bus error', dict(log=say('STM32: mode AUTO, receiver ok, pi_failsafe=False, gyro_calibrated=True, i2c_error=True', who='stm_bridge'))),
        ('bad', 'something broke', {})):
    if words == 'something broke':                                    # an error line nothing knows about
        b = bag([(50, 'forward_avoid', 'something broke')], [(t, 0.0, 0.0) for t in range(100)], 90, 100)
        b['/rosout'][0][1].level = 40
        found = report('run_20260101_100000', b)['issues']
    else:
        found = run(**kw)
    has(found, level, words)
    assert found == sorted(found, key=lambda i: (['bad', 'look', 'info'].index(i['level']), i['t'] is None, i['t'] or 0)), found
# an old recording without the new topics: nothing about them; switched off in the middle of a turn: no fault
assert [i['level'] for i in run(**{'/stm/serial': None, '/tof': None, '/camera/status': [], '/camera/map': []})] == ['info']      # only: the board's values were not recorded
assert run(log=say('turn done: asked +45 deg, turned +5 deg (not completed)', 189.5)) == []
# the lidar was turned and its direction set 16.5 degrees wrong (31 December): driving straight looks like going sideways
went = lambda way: run(**{'/odom_gyro': [(t / 2, NS(pose=NS(pose=NS(position=NS(x=t / 8 * math.cos(way), y=t / 8 * math.sin(way)), orientation=NS(z=math.sin(.5), w=math.cos(.5)))))) for t in range(400)]})
has(went(1 + math.radians(16.5)), 'bad', 'too far to the left')
assert not any('direction' in i['what'] for i in went(1 + math.radians(1.7)))
# a round through the start zone is a finished one, however far from the start it crossed
assert run(log=say('route: round 2 begins after 30 s through the start zone at (0.10, -0.85) m from the start, heading +88 deg')) == []
b = bag([(0, 'forward_avoid', 'route from (0.00, 0.00) heading +57 deg: (4, 0) turn +90 deg, EXCAVATE -> (0, 0)'), (30, 'forward_avoid', 'route: round 2 begins after 30 s through the start zone at (0.10, -0.85) m from the start, heading +88 deg')],
        [(t, 0.1 * t, 0.0) for t in range(100)], 90, 100)
b['/battery'] = [(t, S(f'volts={12.4 - t / 100:.2f},amps={2 + (t == 50):.2f},watts=24.0,wh={1 + t / 100:.3f},mah=1.0,run_s=1,shunt=R010')) for t in range(100)]
words = ' '.join(report('run_20260101_100000', b)['brief'])
assert 'Finished 1 round, the last one through the start zone' in words and 'Battery 12.4 V at the start, 11.5 V at the end, 11.5 V at the lowest. Used 0.90 Wh, at most 3.0 A.' in words, words
b['/battery'] = [(t, S('volts=12.00,amps=0.00,watts=0.0,wh=0.000,mah=0.0,run_s=1,shunt=R100')) for t in range(100)]          # the operator's board: voltage only
words = ' '.join(report('run_20260101_100000', b)['brief'])
assert '12.0 V at the lowest.' in words and 'Used' not in words, words
print('run report ok')

# ---- who saw which crater: one 40 cm wide and 10 cm deep at 3 m, a second only 5 cm deep that the camera takes for a small dip, on flat sand with the nose going up and down
from run_report import saw_lines, tof, who_saw  # noqa: E402
ts, nose = np.arange(0, 20, .05), lambda t: .07 * math.sin(3 * t)
ground = lambda x: -sum(d * max(0, 1 - ((x - m) / .2) ** 2) for m, d in ((3.0, .10), (4.5, .06)))


def beam(name, x, p):
    a, up = math.radians(tof.DOWN[name]) - p, max(p, 0)
    sx, _, flat = tof.BEAMS[name]
    high, ahead = flat / 100 * math.sin(a + p), sx - flat / 100 * math.cos(a + p) - tof.REAR
    # the body turns about the rear wheels when the nose goes up, about its middle otherwise: here only up
    h, at = high * math.cos(up) + ahead * math.sin(up), x + tof.REAR + ahead * math.cos(up) - high * math.sin(up)
    r = next(r for r in np.arange(.05, 2, .002) if h - r * math.sin(a if p > 0 else a + p) <= ground(at + r * math.cos(a if p > 0 else a + p)))
    return 100 * r


b = {'/tof': [(t, S([beam(n, .3 * t, max(nose(t), 0)) for n in ('left', 'right', 'luna')])) for t in ts], '/stm/tilt': [(t - .01, S([max(nose(t), 0), 0.0])) for t in ts],
     '/esc/pulse_us': [(0.0, S([1300, 1300]))], '/camera/dips': [(6.0, S([3.05, 0.0, -.03])), (11.5, S([4.45, .1, -.015])), (14.0, S([7.0, 1.0, -.014]))]}
od = np.column_stack((ts, .3 * ts, 0 * ts, 0 * ts))
seen = who_saw(b, od, lambda p: p)
assert [q['crater'] for q in seen] == [True, True, False] and set(seen[0]['by']) == set(seen[1]['by']) == {'camera', 'luna', 'left', 'right'}, seen
assert seen[0]['by']['camera'][0] > seen[0]['by']['luna'][0] > seen[0]['by']['left'][0] > -20, seen
assert 'TF-Luna' in saw_lines(seen)[0] and saw_lines(seen)[-1] == 'Small dips that count as nothing: camera 1.', saw_lines(seen)
assert not who_saw({'/tof': [(t, S([0.0, 0.0, 0.0])) for t in ts]}, od, lambda p: p)
print('who saw what: ok')
