"""python bench/test_scan_check.py: the program for the sweeping TF-Luna, without one"""
import math
import random

import scan_check as c

random.seed(1)
assert c.parse('L,12345,-12.4,55,1830\r\n') == (12345, -12.4, 55) and c.parse('S,c=1500,k=111,a=30,t=800,d=60') is None and c.parse('L,1,2.0,55,40') is None and c.parse('L,1,2') is None


def sweep(cm_at, secs, really, said, a=30, t=800):
    """What the XIAO sends when the servo is `really` ms behind and it takes `said` for it"""
    w = lambda ms, d: a * math.sin(2 * math.pi * ((ms - d) % t) / t)
    return [(ms, round(w(ms, said), 1), round(cm_at(w(ms, really)) + random.gauss(0, 1))) for ms in range(5000, 5000 + int(1000 * secs), 10)]


box = lambda deg: 40 if 4 < deg < 14 else 56
for really in (30, 64, 110):
    assert abs(c.behind(sweep(box, 8, really, 60), 30, 800) - really) <= 6, really
assert c.behind(sweep(lambda deg: 56, 8, 64, 60), 30, 800) is None                 # flat ground cannot tell
cols, hole = c.ground(sweep(lambda deg: 80 if -14 < deg < -4 else 56, 1, 60, 60))  # 24 cm further on = 8 cm deeper
assert hole.startswith('HOLE 8 cm deep') and hole.endswith('right') and abs(cols[20]) < 1.5, (hole, cols)
assert c.ground(sweep(lambda deg: 56, 1, 60, 60))[1] == ''
print('scan ok')
