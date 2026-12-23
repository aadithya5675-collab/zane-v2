"""The steer-zone factor must not take the drive under min_us (it stalls in sand)."""
from collections import deque
from types import SimpleNamespace as NS

import numpy as np

from zane_drive.forward_avoid import US_PER_MPS, ForwardAvoid as F


def out(us, v, min_us=150.0):
    n = NS(cfg={'sector_deg': 45.0, 'half_width': 0.24, 'side_margin': 0.0, 'front_x': 0.31, 'motion_window_s': 1.0,
                'scan_change_m': 0.02, 'forward_speed': 0.15, 'min_us': min_us, 'speed_file': '', 'push_first': False, 'use_camera': False},
           history=deque(), _measured_travel=lambda t: None, _now=lambda: 0.0, cm_active_until=0.0, last_state='x', saved_us=us, last_save=0.0,
           planner=NS(step=lambda *a: us, state='x', speed_us=us))
    m = NS(header=NS(stamp=NS(sec=1, nanosec=0)), range_min=0.1)
    return F._plan_speed(n, m, np.full(360, np.inf), np.radians(np.arange(360.0)), np.zeros((0, 2)), v) * US_PER_MPS


def test_floor():
    assert abs(out(150.0, 0.7 * 0.15) - 150.0) < 1e-6      # was 105: stalls
    assert abs(out(230.0, 0.15) - 230.0) < 1e-6            # free driving unchanged
    assert out(0.0, 0.15) == 0.0                           # 'gave up' still stops
