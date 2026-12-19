import numpy as np

from zane_drive.memory import ObstacleMemory, age_correct, move_points

CFG = {'half_width': 0.23, 'front_x': 0.31, 'back_x': -0.52}


def test_move_points_forward_and_turn():
    p = np.array([[1.0, 0.0]])
    assert np.allclose(move_points(p, 0.0, 0.3), [[0.7, 0.0]])          # drove 0.3 m toward it
    q = move_points(p, np.pi / 2, 0.0)                                  # turned 90 deg left: it is now on the right
    assert np.allclose(q, [[0.0, -1.0]], atol=1e-9)
    assert move_points(np.zeros((0, 2)), 0.1, 0.1).shape == (0, 2)


def test_age_correct_matches_motion():
    p = np.array([[1.0, 0.5]])
    assert np.allclose(age_correct(p, 1.4, 0.0, 0.1), move_points(p, 0.14, 0.0))


def test_memory_keeps_a_point_that_leaves_the_scan_then_ages_out():
    m = ObstacleMemory(CFG, max_age_s=1.5, max_range=1.2)
    m.update(0.0, np.array([[0.6, 0.5]]), 0.0, 0.0)                     # seen once
    old = m.update(0.5, np.zeros((0, 2)), 0.0, 0.2)                     # gone from the scan; rover drove 0.2 m
    assert np.allclose(old, [[0.4, 0.5]])                              # remembered where it now is
    old = m.update(2.1, np.zeros((0, 2)), 0.0, 0.0)
    assert len(old) == 0                                                # older than 1.5 s: forgotten


def test_memory_ignores_far_points_and_drops_points_inside_the_body():
    m = ObstacleMemory(CFG, max_range=1.2)
    m.update(0.0, np.array([[2.5, 0.0], [0.4, 0.1]]), 0.0, 0.0)
    assert len(m.pts) == 1                                              # 2.5 m is not kept
    old = m.update(0.1, np.zeros((0, 2)), 0.0, 0.3)                     # drove onto it: now inside the outline
    assert len(old) == 0


def test_memory_merges_duplicates_on_a_5cm_grid():
    m = ObstacleMemory(CFG, max_range=1.2)
    for k in range(10):                                                  # same post seen in 10 scans
        m.update(k * 0.1, np.array([[0.8, 0.4], [0.801, 0.401]]), 0.0, 0.0)
    assert len(m.pts) == 1 and m.t[0] == 0.9                            # one point, the newest
