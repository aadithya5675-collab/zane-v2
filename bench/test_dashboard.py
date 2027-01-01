"""python bench/test_dashboard.py     the dashboard's own checks: no rover, no files changed"""
import json

import numpy as np

import dashboard as D
from raw_wall_fit import fit

data = json.loads(D.DATA.read_text(encoding='utf-8'))
data['run']['mode'] = 'route'                                  # whatever AUTO is set to today
copy = lambda **k: json.loads(json.dumps(data)) | k

# what is saved is allowed, the header belongs to it, and the usual way is the one of arena_test.sh
BOARDS = {'fa.board_fix': True}               # without the boards the fence is named too
assert D.check(data, BOARDS)[0] == []
assert D.header(data) == D.HEADER.read_text(encoding='utf-8'), 'sequences.h is not made from dashboard.json: press Set values'
usual = {'mode': 'route', 'see': 'all', 'points': [dict(x=7.2, y=0, do='dig', turn=90), dict(x=0, y=-2.85, do='dump', turn=-112), dict(x=0, y=0, do='', turn=0)]}
assert D.way(usual) in D.on_disk('bench/arena_test.sh') and D.test_args(copy(run=usual))[:3] == ['5', D.way(usual), 'loop:=true']

# a value goes into its line and nowhere else, with the type ROS wants, notes stay; a new one is added to the right part
text = 'forward_avoid:\n  ros__parameters:\n    min_us: 180.0             # sand\n    n: 6\ncamera_hazards:\n  ros__parameters:\n    map_ttl: 60.0\n'
assert D.write_yaml(text, 'forward_avoid', 'min_us', D.written(190, 180.0)) == text.replace('180.0', '190.0')
assert D.write_yaml(text, 'camera_hazards', 'n', '7') == text + '    n: 7\n' and D.write_yaml(text, 'forward_avoid', 'k', 'true') == text.replace('n: 6\n', 'n: 6\n    k: true\n')
assert D.read_yaml(text, 'camera_hazards') == {'map_ttl': (60.0, '')} and D.read_yaml(text, 'forward_avoid')['min_us'] == (180.0, 'sand')

# only what cannot be understood is refused; any number goes, what looks odd is named (operator 2026-12-29: full freedom)
for changed in ({'fa.min_us': '180'}, {'fa.min_us': None}, {'fa.min_us': 1e9}, {'fa.nonsense': 1}, {'fa.escape': 1}):
    assert D.check(data, changed)[0], changed
for changed in ({'fa.min_us': 20}, {'fa.dump_behind_m': -5}, {'fa.fence_m': 9}, {'stm.pivot_us': 170.5}):
    assert not D.check(data, changed)[0] and D.check(data, changed)[1], changed
for spoil, odd in ((dict(tilt=300), 1), (dict(tilt=-800), 1), (dict(lift=-40000), 1), (dict(lift=8200.5), 1), (dict(drive=400), 1), (dict(drive=-900), 1), (dict(s=300), 0), (dict(s=0), 0), (dict(s=-2), 0), (dict(drive=-120.5), 0), (dict(shake=-4, hz=2), 0)):
    d = copy()
    d['sequences'][0]['steps'][3].update(spoil)
    told = D.check(d, BOARDS)
    assert not told[0] and bool(told[1]) == bool(odd), (spoil, told)
    assert D.segments(d, d['sequences'][0]['steps']) and D.header(d)
for spoil in (dict(tilt='no such pose'), dict(lift='7'), dict(drive='')):
    d = copy()
    d['sequences'][0]['steps'][3].update(spoil)
    assert D.check(d, BOARDS)[0], spoil
# the Pi waits longer for a longer routine, and as always for today's
assert D.waits(data) == {'stm.bucket_wait_s': 60.0, 'fa.bucket_wait_s': 75.0}
d = copy()
d['sequences'][0]['steps'][3]['s'] = 100
assert 110 < D.waits(d)['stm.bucket_wait_s'] < 135 and D.waits(d)['fa.bucket_wait_s'] == D.waits(d)['stm.bucket_wait_s'] + 15
# the transmitter: another channel, reversed, a key; two things on one channel is only named
d = copy()
d['tx']['lift'], d['tx']['tilt'], d['tx']['dig'] = {'ch': 7, 'rev': True}, {'ch': 5, 'rev': True}, {'ch': 8}
h = D.header(d)
assert 'CH_LIFT = 6,' in h and 'CH_DIG = 7,' in h and 'LIFT_SIGN = -1' in h and 'TILT_FROM = 2000, TILT_TO = 1000' in h and D.check(d, BOARDS) == ([], [])
d['tx']['lift']['ch'], d['tx']['low'] = 2, 'M'
assert not D.check(d, BOARDS)[0] and len(D.check(d, BOARDS)[1]) == 2
d['tx']['lift']['ch'] = 15
assert D.check(d, BOARDS)[0]
# more power asked for in a value: the STM32 lets it through, never more than an ESC takes
assert 'ESC_MAX 300 ' in D.header(data) and 'ESC_MAX 420 ' in D.header(data, {'stm.pivot_us': 420}) and 'ESC_MAX 500 ' in D.header(data, {'stm.pivot_us': 4200})
# a way arena_test.sh takes, whatever the numbers
assert D.way({'points': [dict(x=0.00001, y=-20.5, do='turn', turn=0), dict(x=-1234567.25, y=-0.00001, do='dig', turn=-450)]}) == '0,-20.5;-1234567.25,0,E-450'
# what the run gets: the lidar's place and the distance sensors only when they are set
d = copy()
d['set'] |= {'arg.lidar_yaw': -1.5, 'arg.lidar_x': 0.02, 'arg.luna': True}
assert {'lidar_yaw:=-1.5', 'lidar_x:=0.02', 'luna:=true'} <= set(D.test_args(d)) and not any(a.startswith(('lidar_', 'luna')) for a in D.test_args(copy(set={})))
assert any('camera on' in t for t in D.check(d | {'run': d['run'] | {'see': 'lidar'}}, {})[1]) and not D.check(d, BOARDS)[1]

# the steps as the STM32 makes them: an automatic one lasts as long as the slower of the two moves
assert [round(s[1], 2) for s in D.segments(copy(poses=[dict(name='idle', tilt=1271, lift=3618)], move_deg_s=60), [dict(tilt=1419, lift='', drive=0, s=None, shake=0), dict(tilt='', lift=0, drive=0, s=None, shake=0)])] == [0.33, 1.43]
# values go into the files as the programs want them, and the two waiting times come along
import tempfile
from pathlib import Path
root, text = D.ROOT, {p: D.on_disk(p) for p in (D.STM, D.ARENA, D.BRAKE)}
with tempfile.TemporaryDirectory() as tmp:
    for p in (D.BASE, D.ARENA, D.STM, D.BRAKE, D.LAUNCH, 'packages/zane_drive/zane_drive/cam_detect.py'):
        (Path(tmp) / p).parent.mkdir(parents=True, exist_ok=True)
        (Path(tmp) / p).write_text(D.on_disk(p), encoding='utf-8')
    D.ROOT = Path(tmp)
    d = copy()
    D.store(d, {'stm.max_drive_us': -20, 'fa.goal_tol': -5, 'cm.time_before_collision': -1, 'cam.luna_deep_cm': 9, 'cam.luna_act': True, 'fa.bucket_wait_s': 130.0, 'arg.luna': True, 'fw.JUMP': 350})
    v = D.values(d, D.on_disk)
    changed = {p: [y for x, y in zip(t.splitlines(), D.on_disk(p).splitlines()) if x != y] for p, t in text.items()}
    D.ROOT = root
assert [v[k][0] for k in ('stm.max_drive_us', 'fa.goal_tol', 'cm.time_before_collision', 'cam.luna_deep_cm', 'fa.bucket_wait_s', 'arg.luna', 'fw.JUMP')] == [-20, -5.0, -1.0, 9.0, 130.0, True, 350]
assert [len(changed[p]) for p in (D.STM, D.BRAKE)] == [1, 1], changed
# the white boards: three are fine, one is not enough, two at one wall stand well apart
three = {'fa.board_back_1': 0.35, 'fa.board_back_2': 1.55, 'fa.board_left_1': 0.7, 'fa.board_left_2': 0.0}
board = lambda more: [t for t in D.check(data, BOARDS | three | more)[1] if 'board' in t]
assert not board({}) and 'needs two' in board({'fa.board_back_2': 0.0, 'fa.board_left_1': 0.0})[0] and '20 cm apart' in board({'fa.board_back_2': 0.55})[0]
# every value and switch of the page belongs to something the program reads, has a name, and stands on the page once
now, shown = D.values(data, D.on_disk), D.listed(data)
ids = [q['id'] for q in shown]
assert len(ids) == len(set(ids)) == len(D.described()) + len(D.logic()) and set(ids) <= set(now) and all(q['name'] and q['group'] for q in shown)
assert all(q['off'] and (q['on'] is None) == isinstance(now[q['id']][0], bool) for q in D.logic())
assert D.test_args(data)[1:3] == [D.way(data['run']), 'loop:=true'] and 'luna:=true' in D.test_args(copy(set=data['set'] | {'arg.luna': True}))
assert D.checked({'data': data, 'changed': {'arg.luna': True}})['words'][-1] == 'TF-Luna: read and recorded: False → True'

# live: damaged lines are dropped, the lift is the encoder's value, whole turns added; degrees of the program before are not taken for it
sent = lambda body: f"#{body}*{__import__('functools').reduce(lambda x, c: x ^ c, body.encode(), 0):02X}"
for body in ('M,77,M,1,1,1500,1500,1560,0,-1500,1', 'L,77,1001,32,64,0,0,0,0,-3095', 'R,77' + ',1500' * 13 + ',2000', 'S,ms=77,mode=M,yaw=-1.5,lift=-40.0,goal=-'):
    D.heard(sent(body))
D.heard('#M,78,A,1,1,1500,1500,900,0,0,1*00')
D.heard('#L,78,2')
at = D.stands({'lift_zero': 0, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000})
assert at == dict(tilt=1560, lift=-3095, raw=1001, gain=64, mode='M'), at
assert D.stands({'lift_zero': 1391, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000})['lift'] == -390 and D.stands({'lift_zero': 1391, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000})['raw'] == 3706           # another 0, before it is flashed
D.heard(sent('S,ms=78,zero=1391'))
assert D.stands({'lift_zero': 1391, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000})['lift'] == -3095                                                         # and after
D.heard(sent('S,ms=78,zero=1391,dir=-1'))
assert D.stands({'lift_zero': 1391, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000})['lift'] == 3095 and D.stands({'lift_zero': 1391, 'lift_dir': -1, 'lift_min': 50, 'lift_max': 3000})['lift'] == -3095      # the other way round
assert D.stands({'lift_zero': 1000, 'lift_dir': -1, 'lift_min': 50, 'lift_max': 3000})['lift'] == 610
D.heard(sent('S,ms=78,zero=0'))
D.heard(sent('L,78,1017,32,64,0,0,0,0,1'))
assert D.stands({'lift_zero': 0, 'lift_dir': 1, 'lift_min': 50, 'lift_max': 3000}) is None
assert D.check(data | {'zero_raw': 1001}, {})[0]                                                               # a page still open from before
assert D.check({k: v for k, v in data.items() if k != 'lift_max'}, {})[0]
assert 'LIFT_FREE = false' in D.header(copy(lift_free=False)) and 'LIFT_FREE = true' in D.header(copy(lift_free=True))
d = D.header(copy(lift_min=50, lift_max=3000, poses=[p | {'lift': 5000} for p in data['poses']]))              # the ends are fixed, a pose beyond them goes to the end
assert '#define LIFT_TOP (3000)' in d and '#define LIFT_LOW (50)' in d and 'IDLE_LIFT = 3000;' in d and '5000' not in d and 'LIFT_DEADBAND = 20.0f' in D.header(data)
D.follow = lambda ip: None
r = D.live({'data': data, 'n': 2})
assert r['ch'] == [] and r['lines'] == []                                                                    # another address: nothing of the old one
# the data logger's lines: on the page without the STM32 too, gone 3 s after the last one, and they do not count as the STM32's
D.NOW['thread'] = D.threading.current_thread()                                                                  # one that goes on
D.heard(sent('V,volts=12.31,amps=0.85,watts=10.5,wh=3.210,mah=260.0,run_s=75,shunt=R010'))
r = D.live({'data': data})
assert r['battery']['volts'] == '12.31' and r['battery']['wh'] == '3.210' and r['age'] is None and r['s'] == {}, r
D.NOW['volts_at'] -= 4
assert D.live({'data': data})['battery'] is None
D.pi = lambda *a, **k: (0, 'side: nearest flat wall: normal at 113.4 deg in lidar frame, 0.312 m from lidar, rms 0.0031 m, 81 points\r\n')
assert D.wall({'data': data, 'changed': {}, 'face': 'front'}) == {'face': 'front', 'yaw': -113.4, 'far': 0.312, 'off': round(D.values(data, D.on_disk)['fa.front_x'][0] - 0.312, 3), 'points': 81}
assert D.wall({'data': data, 'changed': {}, 'face': 'back'})['yaw'] == 66.6
# the wall test itself: a wall 24 cm away at 1 rad, and the rover's own rear part at 12 cm, which was taken for the wall on 31 December
a = np.radians(np.arange(0, 360, 1 / 3))
own = np.where(np.abs(a - np.pi) < .6, -.12 / np.cos(a), np.inf)
far, at, _, _ = fit(np.minimum(own, np.where(np.cos(a - 1) > .2, .24 / np.cos(a - 1), np.inf)), a)
assert abs(far - .24) < .001 and abs(np.radians(at) - 1) < .002 and fit(own, a) is None, (far, at)
D.pi = lambda *a, **k: (D.heard(sent('A,901,OK')), (0, ''))[1]
assert 'confirmed' in D.reset_gyro({'data': data})['ok']
D.pi = lambda *a, **k: (D.heard(sent('A,901,BAD')), (0, ''))[1]
for out, code in ((None, 0), ('bad AUTO is on: switch it off first.', 1), ('Traceback\nOSError: x', 1), ('', 255)):
    if out is not None:
        D.pi = lambda *a, **k: (code, out)
    try:
        D.reset_gyro({'data': data})
        raise AssertionError('must stop')
    except D.Stop as e:
        assert ('older program' if out is None else 'does not answer' if code == 255 else out.removeprefix('bad ').splitlines()[-1]) in str(e), e
D.log = lambda *a: None
# power off: said only when the Pi took it
for out, code, says in (('sent 0', 0, 'switches off'), ('sent 0', 255, 'switches off'), ('', 255, 'does not answer'), ('sudo: a password is required\nsent 1', 0, 'password')):
    D.pi = lambda *a, **k: (code, out)
    try:
        got = D.power_off({'data': data})['ok']
    except D.Stop as e:
        got = str(e)
    assert says in got, got
# the dump moves the tilt alone: the lift stays where it stands while driving (operator 2026-12-30)
assert {D.aim(data, s, 'lift') for s in D.used(data, 'dump')} == {data['poses'][0]['lift']}
D.JOB.update(running=True, what='Set values')
assert D.live({'data': data})['note'] and D.NOW['ip'] == ''                                                  # it lets go of the STM32's port
D.JOB.update(running=False, what='')
for script in (D.LIVE, D.GYRO, D.SENSORS, D.LISTEN):
    compile(script, 'on the Pi', 'exec')
# reports: from before the issues were looked for, too
assert D.found({'bad': ['x'], 'odd': ['y']}) == [dict(level='bad', t=None, what='x', why='', do=''), dict(level='look', t=None, what='y', why='', do='')] and D.found({'broken': 'z'})[0]['what'] == 'z' and D.found({'issues': [1]}) == [1]
# what goes to the rover: its whole program, new files included
assert {'packages/zane_drive/zane_drive/arena.py', D.LAUNCH, D.ARENA, 'bench/arena_test.sh', 'bench/stm_flash.py'} <= set(D.program()) and not [p for p in D.program() if p.startswith(('bags', 'train'))]
# a changed STM32 program needs flashing, a changed note does not
disk, now = D.on_disk, D.digest(D.header(data))
D.on_disk = lambda p: disk(p).replace('NEUTRAL + lift_by_stick', 'NEUTRAL - lift_by_stick')
assert D.digest(D.header(data)) != now
D.on_disk = lambda p: disk(p) + '\n// a note'
assert D.digest(D.header(data)).strip() and D.re.sub(r'//.*', '', 'a // b') == 'a '
D.on_disk = disk
# fetching: a run that is still recorded is not touched, a new one is copied and read, an old one stays
with tempfile.TemporaryDirectory() as tmp:
    D.BAGS, got = Path(tmp), []
    (D.BAGS / 'run_20260101_100000').mkdir()
    answers = ['driving\nrun_20260101_120000 5 \n', 'run_20260101_090000 5 pictures\nrun_20260101_100000 5 \nrun_20260101_120000 5 pictures\n']
    D.pi = lambda *a, **k: (0, answers.pop(0))
    D.get = lambda ip, cmd, to, gz: (got.append(cmd), (to / cmd.split()[-1]).mkdir(parents=True))
    D.read_run = lambda n: got.append('read ' + n)
    D.JOB['steps'] = []
    D.fetch('1.2.3.4')
    assert 'switch AUTO off' in D.JOB['steps'][-1]['t'] and not got
    D.fetch('1.2.3.4')
    assert got == ['tar cz -C ~/bags --exclude=camera run_20260101_120000', 'read run_20260101_120000', 'tar c -C ~/bags run_20260101_120000/camera'], got
    assert (D.BAGS / 'run_20260101_120000/camera').is_dir() and not (D.BAGS / '.new').exists() and D.JOB['steps'][-1]['ok']
# Set values itself, up to the rover: it saves and hands over (2026-12-30: it crashed on every press)
import tempfile
from pathlib import Path
sent, kept = [], (D.DATA, D.HEADER, D.LOG, D.push, D.store)
with tempfile.TemporaryDirectory() as t:
    D.DATA, D.HEADER, D.LOG, D.push, D.store = Path(t, 'd.json'), Path(t, 'h.h'), Path(t, 'l.log'), lambda *a: sent.append(a), lambda *a: None
    D.DATA.write_text(json.dumps(data), encoding='utf-8')
    d = copy(pi='192.168.137.2')
    d['poses'][0]['lift'] -= 1
    assert D.set_values({'data': d, 'changed': {}}) == {'ok': True}
    D.time.sleep(0.2)
    assert sent and sent[0][1:] == ('192.168.137.2', True) and json.loads(D.DATA.read_text(encoding='utf-8')) == d and D.HEADER.read_text(encoding='utf-8') == D.header(d)
D.DATA, D.HEADER, D.LOG, D.push, D.store = kept
D.JOB['running'] = False

print('dashboard ok')
