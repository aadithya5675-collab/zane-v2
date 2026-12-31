"""hazard_map on ray-traced depth maps: a crater and a rock driven past, with a noisy depth and a wandering pose."""
import numpy as np

from zane_drive.cam_detect import CFG, Geometry, detect
from zane_drive.hazard_map import CRATER, ROCK, HazardMap, craters, whole

H, W = 252, 448
G, OFF = Geometry(H, W), np.array([CFG['cam_x'], 0.0])


def depth(ground, rover, rng):
    """Depth picture from this pose of a ground with the height ground(x, y) in the world, 1 % noise."""
    c, s = np.cos(rover[2]), np.sin(rover[2])
    Z, open_ = np.full((H, W), 6.0, np.float32), np.ones((H, W), bool)
    for z in np.arange(0.2, 3.0, 0.005):
        x, y = z * G.forward + CFG['cam_x'], -z * G.a
        hit = open_ & (CFG['h'] - z * G.down <= ground(rover[0] + c * x - s * y, rover[1] + s * x + c * y))
        Z[hit] = z
        open_ &= ~hit
    return Z * (1 + 0.01 * rng.standard_normal(Z.shape).astype(np.float32))


def look(Z):
    """As camera_hazards does it: everything in the rover's frame."""
    _, _, st, dbg = detect(Z, np.zeros((H, W, 3), np.uint8), G, trusted=True)
    assert st['ok'], st
    found, bare, pits = craters(dbg['Hl'], G, CFG, dbg['inside'])
    assert found or not pits.any()
    return [(kind, q + OFF, h) for kind, q, h in found] + [(ROCK, whole(q, OFF[0]), h) for q, h in dbg['rocks']], bare + OFF


def world(x, y):
    """A bowl 40 cm wide and 12 cm deep at (2.0, 0.1), a rock 12 cm high and 15 cm wide at (1.9, -0.5)."""
    d = np.hypot(x - 2.0, y - 0.1) / 0.2
    return np.where(d < 1, -0.12 * (1 - d ** 4), np.where((np.abs(x - 1.95) < 0.06) & (np.abs(y + 0.5) < 0.075), 0.12, 0.0))


def test_a_shallow_dip_is_only_told_to_the_distance_sensors():
    for deep, crater, dip in ((.06, 1, 0), (.018, 0, 1), (.0, 0, 0)):
        bowl = lambda x, y: -deep * np.clip(1 - (np.hypot(x - 1.1, y) / .2) ** 4, 0, 1)
        _, _, _, dbg = detect(depth(bowl, (0., 0., 0.), np.random.default_rng(1)), np.zeros((H, W, 3), np.uint8), G, trusted=True)
        dips = []
        found = craters(dbg['Hl'], G, CFG, dbg['inside'], dips)[0]
        assert (len(found), len(dips)) == (crater, dip) and all(abs(x + OFF[0] - 1.1) < .15 and abs(y) < .1 for x, y, _ in dips), (deep, len(found), dips)


def test_crater_and_rock_are_mapped_to_a_few_cm():
    rng, m = np.random.default_rng(0), HazardMap()
    for k in range(9):                                            # 0.4 m/s, a frame every 0.42 s
        true = (0.17 * k, 0.0, 0.03 * k)
        if k == 5:
            continue                                              # one lost frame
        found, bare = look(depth(world, true, rng))
        if k == 1:
            found.append((CRATER, np.stack(np.meshgrid(np.arange(.9, 1.1, .03), np.arange(-.6, -.4, .03)), -1).reshape(-1, 2), -.1))       # one false crater
        m.add(k * 0.42, np.array(true) + rng.normal(0, (0.02, 0.02, 0.01)), found, bare, near=0.0)
    got = {t['kind']: t for t in m.things()}
    assert len(m.things()) == 2, m.things()
    c, r = got['crater'], got['rock']
    assert np.hypot(c['x'] - 2.0, c['y'] - 0.1) < 0.08 and abs(c['width'] - 0.4) < 0.12 and c['height'] < -0.05, c
    assert np.hypot(r['x'] - 1.95, r['y'] + 0.5) < 0.1 and r['height'] > 0.05 and r['width'] < 0.3, r


def test_a_rock_is_filled_up_behind_its_front():
    front = np.column_stack((np.full(21, 1.23), np.linspace(-0.15, 0.15, 21)))                # 30 cm wide, 1 m ahead of the camera
    q = whole(front, 0.23)
    assert abs(q[:, 0].max() - 1.51) < 0.03 and np.abs(q[:, 1]).max() < 0.2 and q[:, 0].min() == 1.23
    assert q[np.abs(q[:, 1]) > 0.14][:, 0].max() < 1.35                                       # round: nothing behind its sides
    assert np.array_equal(whole(front[:1], 0.23), front[:1])
    assert whole(front * (1, 5), 0.23)[:, 0].max() < 1.23 + 0.51                              # a cabinet is not as deep as it is wide


def test_flat_and_wavy_sand_has_no_crater():
    rng = np.random.default_rng(1)
    # 2 cm waves as the network shows them: about a third of a hollow's depth, which is what pit_deep is set for
    for ground in (lambda x, y: np.zeros_like(x), lambda x, y: 0.007 * np.sin(x * 12) * np.sin(y * 9 + 1)):
        assert not look(depth(ground, (0.0, 0.0, 0.0), rng))[0]


def test_a_hole_is_closed_all_round():
    rng, r = np.random.default_rng(2), lambda x, y: np.hypot(x - 1.0, y)
    scenes = {'a hole 40 cm wide': (lambda x, y: np.where(r(x, y) < 0.2, -0.10, 0.0), 1), 'ground falling away': (lambda x, y: -0.12 * np.clip(x - 1.0, 0, 1), 0),
              'a valley': (lambda x, y: -0.06 * np.exp(-((y - x + 0.7) / 0.12) ** 2), 0), 'a dip 1.6 m wide': (lambda x, y: -0.08 * np.clip(1 - (r(x, y) / 0.8) ** 2, 0, 1), 0),
              'sand beside a stone': (lambda x, y: np.where((np.abs(x - 1.0) < 0.1) & (np.abs(y - 0.3) < 0.1), 0.15, 0.0), 0)}
    for name, (ground, n) in scenes.items():
        found = [q for q in look(depth(ground, (0.0, 0.0, 0.0), rng))[0] if q[0] == CRATER]
        assert len(found) == n, (name, [(q.min(0), q.max(0), h) for _, q, h in found])


def test_first_look_from_close_counts_at_once_and_old_cells_go():
    m = HazardMap()
    patch = np.stack(np.meshgrid(np.arange(0.6, 0.8, .02), np.arange(-.1, .1, .02)), -1).reshape(-1, 2)
    m.add(1.0, (0.0, 0.0, 0.0), [(CRATER, patch + (1.0, 0.0), -.1)], np.zeros((0, 2)))
    assert not len(m.points(CRATER))
    m.add(1.4, (0.0, 0.0, 0.0), [(CRATER, patch, -.1)], np.zeros((0, 2)))
    assert len(m.points(CRATER))
    assert len(m.points(CRATER, 5.0, 10.0)) and not len(m.points(CRATER, 20.0, 10.0))
    assert len(m.points(CRATER, 20.0, 10.0, (0.0, 0.0, 0.0)))     # right beside it: never forgotten
    assert not len(m.points(CRATER, 20.0, 10.0, (3.0, 0.0, 0.0))) and not len(m.points(CRATER, 20.0, 10.0, (0.0, 0.0, 0.0)))     # given up for good


def test_one_blind_picture_takes_nothing_off_the_map():
    m, far, bare = HazardMap(), np.array([[1.2, 0.0], [1.25, 0.0], [1.2, 0.05]]), np.array([[1.2, 0.0], [1.25, 0.0], [1.2, 0.05]])
    none = np.zeros((0, 2))
    for k, (found, flat, there) in enumerate(((far, none, False), (far, none, True), (None, bare, True), (None, none, True), (None, bare, False))):
        m.add(1.0 + k, (0.0, 0.0, 0.0), [(CRATER, found, -.1)] if found is not None else [], flat)
        assert bool(len(m.points(CRATER))) == there, k


def test_the_map_goes_where_the_rover_goes():
    m, patch = HazardMap(), np.stack(np.meshgrid(np.arange(0.6, 0.8, .02), np.arange(-.1, .1, .02)), -1).reshape(-1, 2)
    none = np.zeros((0, 2))
    for x in (0.0, 50.0):                                          # driven 50 m by hand, to the start in the arena
        m.add(1.0 + x, (x, -x, 0.0), [(CRATER, patch, -.1)], none)
        p = m.points(CRATER)
        assert len(p) and np.abs(p.mean(0) - (x + 0.69, -x)).max() < 0.05
        assert len(m.things()) == 1 and abs(m.things()[0]['x'] - x - 0.69) < 0.05 and m.picture([(x, -x)]).size
    m.add(60.0, (58.9, -50.0, 0.0), [(CRATER, patch, -.1)], none)
    mid, before = m.mid.copy(), m.points(CRATER)
    m.add(61.0, (59.1, -50.0, 0.0), [], none)                      # the map moves on: what lies ahead stays where it is
    assert (m.mid != mid).any() and len(before) > 20 and np.allclose(before[before[:, 0] > 55], m.points(CRATER)[-len(before[before[:, 0] > 55]):])
    assert abs(m.things()[-1]['x'] - 59.59) < 0.05 and abs(m.things()[-1]['height'] + .1) < 0.01


def test_a_miss_counts_less_where_it_often_misses_one():
    light = (0.25, 0.2, 0.1, 0.05, 0.0)
    for bare, there, stays in (((0.7,) * 5, (1.13, 0.0), False), (light, (1.13, 0.0), True), (light, (0.65, 0.4), True), ((0.7,) * 5, (0.65, 0.4), True)):
        m, q = HazardMap(bare=bare, side=0.62), np.array([there])                      # the last two: at the side of the picture, no votes at all
        for t in range(6):
            m.add(t, (0.0, 0.0, 0.0), [(CRATER, q, -0.1)] if t < 2 else [], q[:0] if t < 2 else q)
        assert bool(len(m.points(CRATER, 6, 60, (0.0, 0.0)))) == stays, (bare, there)


def test_a_deep_hollow_counts_at_once():
    spot = np.array([[1.5, 0.0], [1.55, 0.0]])
    for deep, seen in ((-0.05, 2), (-0.03, 0)):
        m = HazardMap(sure=0.035)
        m.add(0.0, (0.0, 0.0, 0.0), [(CRATER, spot, deep)], np.zeros((0, 2)))
        assert len(m.points(CRATER)) == seen
        m.add(0.4, (0.0, 0.0, 0.0), [(CRATER, spot, deep)], np.zeros((0, 2)))
        assert len(m.points(CRATER)) == 2
