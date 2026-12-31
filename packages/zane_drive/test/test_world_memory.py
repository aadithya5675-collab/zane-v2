import numpy as np

from zane_drive.world_memory import WorldMemory

BODY = (-0.54, 0.31, 0.24, 0.05)
DT = 0.075                                            # lidar scan period


def blob(cx, cy, n=8, w=0.2):
    return np.column_stack((np.full(n, cx), np.linspace(cy - w / 2, cy + w / 2, n)))


def wall(x, n=60):
    return np.column_stack((np.full(n, x), np.linspace(-1.5, 1.5, n)))


def test_static_object_is_remembered_after_it_drops_out():
    wm = WorldMemory()
    t = 0.0
    for _ in range(20):                               # parked, seeing it 1.7 m ahead for 1.5 s
        wm.update(t, (0.0, 0.0, 0.0), blob(1.7, 0.0), BODY)
        t += DT
    out = wm.update(t, (0.5, 0.0, 0.0), wall(4.0), BODY)   # drove 0.5 m; the scan passes over it now
    assert len(out) and np.allclose(np.median(out[:, 0]), 1.2, atol=0.05)


def test_walking_person_is_not_remembered():
    wm = WorldMemory()
    t, y = 0.0, -1.0
    for _ in range(30):                               # legs crossing 1.5 m ahead at 1 m/s
        wm.update(t, (0.0, 0.0, 0.0), blob(1.5, y, n=4, w=0.12), BODY)
        t += DT
        y += 1.0 * DT
    assert len(wm.update(t, (0.0, 0.0, 0.0), np.zeros((0, 2)), BODY)) == 0


def test_person_who_stood_then_walked_away_is_forgotten():
    wm = WorldMemory()
    t = 0.0
    for _ in range(20):                               # standing 1.5 m ahead
        wm.update(t, (0.0, 0.0, 0.0), blob(1.5, 0.0), BODY)
        t += DT
    out = wm.update(t, (0.0, 0.0, 0.0), wall(3.0), BODY)   # gone: the lidar now sees the wall behind
    assert len(out) == 0


def test_low_object_being_approached_is_kept_although_seen_past():
    wm = WorldMemory()
    t = 0.0
    for _ in range(20):
        wm.update(t, (0.0, 0.0, 0.0), blob(1.7, 0.0), BODY)
        t += DT
    for k in range(1, 8):                             # driving at it; the beam passes over it to the wall
        out = wm.update(t, (0.1 * k, 0.0, 0.0), wall(4.0 - 0.1 * k), BODY)
        t += DT
    assert len(out) and np.allclose(np.median(out[:, 0]), 1.0, atol=0.05)


def test_forgotten_after_keep_s():
    wm = WorldMemory(keep_s=10.0)
    for i in range(20):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(1.7, 0.0), BODY)
    assert len(wm.update(5.0, (0.3, 0.0, 0.0), np.zeros((0, 2)), BODY))
    assert len(wm.update(12.0, (0.3, 0.0, 0.0), np.zeros((0, 2)), BODY)) == 0


def test_never_inside_the_rover():
    wm = WorldMemory()
    for i in range(20):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(1.0, 0.0), BODY)
    assert len(wm.update(2.0, (1.0, 0.0, 0.0), np.zeros((0, 2)), BODY)) == 0   # the rover is now where it was


def test_turning_keeps_world_position():
    wm = WorldMemory()
    for i in range(20):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(1.5, 0.0), BODY)
    out = wm.update(2.0, (0.0, 0.0, np.pi / 2), np.zeros((0, 2)), BODY)   # turned 90 deg left: it is on the right
    assert len(out) and np.allclose(np.median(out, axis=0), [0.0, -1.5], atol=0.06)


def test_flicker_after_confirmed_does_not_reset():
    # run 02:12: confirmed while parked, then seen again after a gap as the rover started; that must not wipe it
    wm = WorldMemory()
    t = 0.0
    for _ in range(20):
        wm.update(t, (0.0, 0.0, 0.0), blob(1.7, 0.0), BODY)
        t += DT
    t += 0.4                                          # a gap ...
    wm.update(t, (0.05, 0.0, 0.0), blob(1.7, 0.0), BODY)   # ... seen once more ...
    out = wm.update(t + 1.0, (0.6, 0.0, 0.0), wall(4.0), BODY)   # ... then lost for good
    assert len(out) and np.allclose(np.median(out[:, 0]), 1.1, atol=0.05)


def test_seen_at_the_bumper_is_kept_at_once():
    # run 02:35: the low object appeared only at the bumper for 3 scans after a clash
    wm = WorldMemory()
    for i in range(3):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(0.38, 0.0), BODY)     # 7 cm past the front
    out = wm.update(1.0, (-0.4, 0.0, 0.0), wall(4.0), BODY)            # backed off 0.4 m; gone from the scan
    assert len(out) and np.allclose(np.median(out[:, 0]), 0.78, atol=0.05)


def test_far_flicker_is_still_not_kept():
    wm = WorldMemory()
    for i in range(3):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(1.5, 0.0), BODY)
    assert len(wm.update(1.0, (0.0, 0.0, 0.0), np.zeros((0, 2)), BODY)) == 0


def test_known_leaves_out_what_would_be_under_the_rover():
    wm = WorldMemory()
    for i in range(12):
        wm.update(i * DT, (0.0, 0.0, 0.0), blob(1.0, 0.0), BODY)
    assert len(wm.known((0.0, 0.0, 0.0), BODY))
    assert len(wm.known((1.0, 0.0, 0.0), BODY)) == 0


def test_a_line_of_sand_seen_from_one_place_is_not_kept():
    """2026-12-23, arena recordings: standing on a slope the scan plane touches the sand ahead; that was a wall for a minute."""
    level = np.zeros((0, 2))
    for moved_m, on, kept in ((0.0, 0.1, True), (0.25, 0.1, False), (0.25, 0.3, True)):    # on: how far it drove with the thing still in view
        wm, t = WorldMemory(max_range=4.0, moved_m=moved_m), 0.0
        for x in [0.0] * 20 + [on] * 3:
            wm.update(t, (x, 0.0, 0.0), blob(2.5 - x, 0.0), BODY)
            t += DT
        assert bool(len(wm.known((on, 0.0, 0.0), BODY))) == kept                # nor while in view: at the start it turned 40 and 70 deg away from sand 2.8 m ahead
        #                                                                         (165358 and 173320, 2026-12-30)
        for _ in range(6):
            out = wm.update(t, (on, 0.0, 0.0), level, BODY)
            t += DT
        assert bool(len(out)) == bool(len(wm.known((on, 0.0, 0.0), BODY))) == kept


def test_a_line_on_the_map_is_not_remembered():
    """The fence came with the echoes and stayed where it was, up to 11 cm further in, each time the boards corrected the start (2026-12-30)."""
    m, body = WorldMemory(keep_s=60.0), (-0.55, 0.32, 0.24, 0.09)
    pts = np.array([(1.5, y) for y in np.arange(-0.5, 0.5, 0.04)] + [(1.0, y) for y in np.arange(0.6, 0.8, 0.02)])
    for k in range(40):
        m.update(0.1 * k, (0.0, 0.0, 0.0), pts, body, real=pts[:, 0] < 1.2)
    assert len(m.known((0.0, 0.0, 0.0), body)) and m.known((0.0, 0.0, 0.0), body)[:, 0].max() < 1.2
