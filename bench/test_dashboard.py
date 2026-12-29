"""python bench/test_dashboard.py     the dashboard's own checks: no rover, no files changed"""
import json

import dashboard as D

data = json.loads(D.DATA.read_text(encoding='utf-8'))
copy = lambda **k: json.loads(json.dumps(data)) | k

# what is saved is allowed, the header belongs to it, and the usual way is the one of arena_test.sh
assert D.check(data, {})[0] == []
assert D.header(data) == D.HEADER.read_text(encoding='utf-8'), 'sequences.h is not made from dashboard.json: press Set values'
usual = {'mode': 'route', 'see': 'all', 'points': [dict(x=7.2, y=0, do='dig', turn=90), dict(x=0, y=-2.85, do='dump', turn=-112), dict(x=0, y=0, do='', turn=0)]}
assert D.way(usual) in D.on_disk('bench/arena_test.sh') and D.test_args(copy(run=usual))[:3] == ['5', D.way(usual), 'loop:=true']

# a value goes into its line and nowhere else, with the type ROS wants, notes stay; a new one is added to the right part
text = 'forward_avoid:\n  ros__parameters:\n    min_us: 180.0             # sand\n    n: 6\ncamera_hazards:\n  ros__parameters:\n    map_ttl: 60.0\n'
assert D.write_yaml(text, 'forward_avoid', 'min_us', D.written(190, 180.0)) == text.replace('180.0', '190.0')
assert D.write_yaml(text, 'camera_hazards', 'n', '7') == text + '    n: 7\n' and D.write_yaml(text, 'forward_avoid', 'k', 'true') == text.replace('n: 6\n', 'n: 6\n    k: true\n')
assert D.read_yaml(text, 'camera_hazards') == {'map_ttl': (60.0, '')} and D.read_yaml(text, 'forward_avoid')['min_us'] == (180.0, 'sand')

# what must be refused
for changed in ({'fa.min_us': 20}, {'fa.min_us': '180'}, {'fa.min_us': None}, {'fa.nonsense': 1}, {'fa.escape': 1}):
    assert D.check(data, changed)[0], changed
for spoil in (dict(tilt=800), dict(lift=360), dict(drive=400), dict(s=31), dict(s=0), dict(drive=1.5), dict(tilt='no such pose')):
    d = copy()
    d['sequences'][0]['steps'][3].update(spoil)
    assert D.check(d, {})[0], spoil
d = copy()
d['sequences'][0]['steps'] = [dict(d['sequences'][0]['steps'][3], s=20)] * 3                        # 60 s: the Pi would have given up
assert D.check(d, {})[0]

# the steps as the STM32 makes them: an automatic one lasts as long as the slower of the two moves
assert [round(s[1], 2) for s in D.segments(copy(poses=[dict(name='idle', tilt=1271, lift=318)], move_deg_s=60), [dict(tilt=1419, lift='', drive=0, s=None, shake=0), dict(tilt='', lift=0, drive=0, s=None, shake=0)])] == [0.33, 1.43]
# the roll filter: not without a measured level; the level goes into its list in stm.yaml and nowhere else
assert D.check(data, {'arg.level': True, 'tilt.nose': 0, 'tilt.left': 0})[0] and not D.check(data, {'arg.level': True, 'tilt.nose': 0.9, 'tilt.left': 0.2})[0]
import tempfile
from pathlib import Path
root, text = D.ROOT, D.on_disk(D.STM)
with tempfile.TemporaryDirectory() as tmp:
    for p in (D.BASE, D.ARENA, D.STM, D.BRAKE, D.LAUNCH, 'packages/zane_drive/zane_drive/cam_detect.py'):
        (Path(tmp) / p).parent.mkdir(parents=True, exist_ok=True)
        (Path(tmp) / p).write_text(D.on_disk(p), encoding='utf-8')
    D.ROOT = Path(tmp)
    d = copy()
    D.store(d, {'tilt.nose': -1.5, 'tilt.left': 0.2, 'stm.tilt_x_axis_deg': 140.0, 'arg.level': True})
    new = D.on_disk(D.STM)
    v = D.values(d, D.on_disk)
    D.ROOT = root
assert 'tilt_zero_deg: [-1.5, 0.2]' in new and (v['tilt.nose'][0], v['tilt.left'][0], v['stm.tilt_x_axis_deg'][0], v['arg.level'][0]) == (-1.5, 0.2, 140.0, True)
assert sum(a != b for a, b in zip(text.splitlines(), new.splitlines())) == 2
assert 'level:=true' in D.test_args(d)
D.pi = lambda *a, **k: (0, '0.9 -0.2\r\n    tilt_zero_deg: [0.9, -0.2]\r\n')                               # what bench/tilt_check.py prints
assert D.read_level('1.2.3.4') == {'nose': 0.9, 'left': -0.2}
D.pi = lambda *a, **k: (1, 'AUTO is on: switch it off first.\n')
try:
    D.read_level('1.2.3.4')
    raise AssertionError('a refusal must stop it')
except D.Stop as e:
    assert 'AUTO is on' in str(e)
D.log = lambda *a: None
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
print('dashboard ok')
