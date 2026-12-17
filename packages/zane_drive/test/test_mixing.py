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


def test_pivot_offset_mapping():
    # what esc_driver does for a turn on the spot: fixed 100 us, equal and opposite, forward below 1500
    off = 100
    right = speed_to_pulse(1.0, 1.0, 1500, off, off, True)
    left = speed_to_pulse(-1.0, 1.0, 1500, off, off, True)
    assert (right, left) == (1400, 1600)


def test_esc_frame_checksum():
    from zane_drive.mixing import esc_frame
    f = esc_frame(1322, 1500)
    assert f.startswith(b'$1322,1500*') and f.endswith(b'\n')
    x = 0
    for ch in b'1322,1500':
        x ^= ch
    assert f[-3:-1] == f'{x:02X}'.encode()
