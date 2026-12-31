"""seq_m: drive the metres, then EXCAVATE, then DUMP, then stay stopped; a failed routine ends it."""
from types import SimpleNamespace as NS

from zane_drive.forward_avoid import ForwardAvoid as F


def rover(speed=0.45):
    log = NS(info=lambda *_: None, error=lambda *_: None)
    n = NS(cfg={'seq_m': 6.0, 'loop': False, 'bucket_wait_s': 75.0}, seq_d=0.0, seq_t=None, seq_i=None, stm_mode='A', real_speed=speed, real_speed_t=0.0,
           bucket_state=None, bucket_t=0.0, last_v=1.0, sent=[], still=True, leg=0, actions={}, get_logger=lambda: log)
    n.pub = NS(publish=lambda t: None)
    n.bucket_pub = NS(publish=lambda m: n.sent.append(m.data))
    n._still = lambda now: n.still
    return n


def drive(n, t):
    while True:
        n.real_speed_t = t
        if F._sequence(n, t):
            return t
        t += 0.075
        assert t < 60.0


def test_six_metres_then_excavate_then_dump():
    n = rover()
    n.still = False
    t = drive(n, 0.0)
    assert 13.0 < t < 13.7 and n.sent == []          # 6 m at 0.45 m/s; waits until it stands still
    n.still = True
    assert F._sequence(n, t + 0.1) and n.sent == ['EXCAVATE']
    assert F._sequence(n, t + 5.0) and n.sent == ['EXCAVATE']
    F._on_bucket_done(n, NS(data='EXCAVATE OK'))
    assert F._sequence(n, t + 16.0) and n.sent == ['EXCAVATE', 'DUMP']
    F._on_bucket_done(n, NS(data='DUMP OK'))
    for k in range(5):
        assert F._sequence(n, t + 30.0 + k)
    assert n.sent == ['EXCAVATE', 'DUMP']


def test_again_and_again():
    n = rover()
    n.cfg.update(seq_m=0.01, loop=True)              # bench/arena_test.sh 0 '' loop:=true
    t = 0.0
    for k in range(100):                             # 25 minutes, no end by itself
        assert F._sequence(n, t) and n.sent == ['EXCAVATE', 'DUMP'] * (k // 2) + ['EXCAVATE', 'DUMP'][:k % 2 + 1]
        F._on_bucket_done(n, NS(data=n.sent[-1] + ' OK'))
        t += 15.0
    n = rover()
    n.cfg.update(seq_m=0.01, loop=True)
    F._sequence(n, 0.0)
    F._on_bucket_done(n, NS(data='EXCAVATE ABORT'))  # one that failed ends it, no second round
    assert F._sequence(n, 1.0) and F._sequence(n, 2.0) and n.sent == ['EXCAVATE']


def test_failed_excavate_does_not_dump():
    n = rover()
    t = drive(n, 0.0)
    F._on_bucket_done(n, NS(data='EXCAVATE ABORT'))
    assert F._sequence(n, t + 1.0) and F._sequence(n, t + 2.0) and n.sent == ['EXCAVATE']


def test_a_failed_lift_does_not_end_it():            # JUMP: done without the lift (operator 2026-12-30)
    n = rover()
    t = drive(n, 0.0)
    F._on_bucket_done(n, NS(data='EXCAVATE JUMP'))
    assert F._sequence(n, t + 1.0) and F._sequence(n, t + 2.0) and n.sent == ['EXCAVATE', 'DUMP']


def test_no_distance_outside_auto():
    n = rover()
    n.stm_mode = 'M'
    for k in range(400):
        n.real_speed_t = k * 0.075
        assert not F._sequence(n, k * 0.075)
    assert n.seq_d == 0.0


def test_bucket_only_never_drives():
    n = rover(speed=0.0)
    n.cfg['seq_m'] = 0.01                            # bench/arena_test.sh 0
    assert F._sequence(n, 0.0) and n.sent == ['EXCAVATE']
    F._on_bucket_done(n, NS(data='EXCAVATE OK'))
    assert F._sequence(n, 16.0) and n.sent == ['EXCAVATE', 'DUMP']
