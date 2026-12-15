from zane_drive.mixing import skid_mix, speed_to_pulse

ARGS = dict(max_speed=0.15, neutral=1500, min_off=50, max_off=100)


def test_stop_is_neutral():
    assert speed_to_pulse(0.0, invert=True, **ARGS) == 1500


def test_full_forward_matches_floor_test():
    # floor test 2026-12-15: 1400 us = forward on this wiring
    assert speed_to_pulse(0.15, invert=True, **ARGS) == 1400
    assert speed_to_pulse(-0.15, invert=True, **ARGS) == 1600


def test_small_command_clears_deadband_and_clamps():
    assert speed_to_pulse(0.001, invert=True, **ARGS) <= 1450
    assert speed_to_pulse(9.0, invert=True, **ARGS) == 1400


def test_mix_turn_left_slows_left_wheel():
    left, right = skid_mix(0.1, 0.5, 0.367)
    assert left < 0.1 < right


def test_fast_turn_is_equal_and_opposite_pivot():
    left, right = skid_mix(0.1, 0.5, 0.367, pivot_threshold=0.3)
    assert left == -right and right > 0
    pr = speed_to_pulse(right, invert=True, **ARGS)
    pl = speed_to_pulse(left, invert=True, **ARGS)
    assert pr - 1500 == -(pl - 1500)   # same pulse offset, opposite direction


def test_gentle_curve_keeps_forward_motion():
    left, right = skid_mix(0.1, 0.1, 0.367, pivot_threshold=0.3)
    assert left > 0 and right > 0
