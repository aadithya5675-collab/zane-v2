"""forward_avoid with camera hazards: the real _scan() on a fake scan (needs rclpy: runs on the Pi / in WSL)."""
import math

import numpy as np
import pytest

rclpy = pytest.importorskip('rclpy')
from geometry_msgs.msg import TransformStamped, Twist  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402


class Rec:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


@pytest.fixture()
def node(tmp_path):
    import yaml
    from pathlib import Path
    from zane_drive.forward_avoid import ForwardAvoid
    p = yaml.safe_load(open(Path(__file__).parent.parent / 'config' / 'forward_avoid.yaml'))['forward_avoid']['ros__parameters']
    p.update(use_camera=True, speed_file=str(tmp_path / 'speed.json'))
    args = ['--ros-args']
    f = tmp_path / 'p.yaml'
    f.write_text(yaml.safe_dump({'forward_avoid': {'ros__parameters': p}}))
    rclpy.init(args=args + ['--params-file', str(f)])
    n = ForwardAvoid()
    n.pub, n.turn_pub = Rec(), Rec()

    class TF:
        def lookup_transform(self, *a):
            t = TransformStamped()
            t.transform.rotation.w = 1.0
            return t
    n.tf = TF()
    n.stm_mode = 'A'
    n.odom_pose = (2.0, 1.0, math.pi / 2)                 # facing +y in odom: checks the odom -> base transform too
    n.odom_first_t = 0.0
    yield n
    n.destroy_node()
    rclpy.shutdown()


def step(n, state='ok', hazards_base=(), lidar_r=2.9):
    now = n._now()
    n.odom_t = n.cam_t = now
    n.cam_state, n.cam_since = state, 0.5
    ox, oy, th = n.odom_pose
    n.cam_pts = np.array([(ox + math.cos(th) * x - math.sin(th) * y, oy + math.sin(th) * x + math.cos(th) * y)
                          for x, y in hazards_base]).reshape(-1, 2)
    m = LaserScan()
    m.header.stamp = n.get_clock().now().to_msg()
    m.angle_min, m.angle_increment, m.scan_time = -math.pi, math.radians(1.0), 0.075
    m.range_min, m.range_max = 0.1, 12.0
    m.ranges = [lidar_r] * 360
    n._scan(m)
    return n.pub.msgs[-1]


def test_clear_drives_forward_under_the_camera_cap(node):
    from zane_drive.stm_link import US_PER_MPS
    cmd = step(node)
    real = cmd.linear.x * US_PER_MPS * node.cfg['mps_per_us']
    assert 0.0 < real <= node.cfg['camera_max_speed'] + 1e-6


@pytest.mark.parametrize('state', ['invalid', 'nodata'])
def test_bad_camera_stops_completely(node, state):
    # something in the steer zone on the left: decide() steers, and v = 0 with that rate left would be a pivot
    cmd = step(node, state, [(1.2, 0.1)])
    assert isinstance(cmd, Twist) and cmd.linear.x == 0.0 and cmd.angular.z == 0.0
    assert not node.turn_pub.msgs


def test_crater_in_the_stop_zone_turns_away(node):
    crater = [(x, y) for x in np.arange(0.7, 1.2, 0.05) for y in np.arange(-0.2, 0.2, 0.05)]
    cmd = step(node, 'ok', crater)
    assert cmd.linear.x == 0.0 and len(node.turn_pub.msgs) == 1


def test_points_under_the_rover_are_ignored(node):
    assert step(node, 'ok', [(0.05, 0.0), (-0.3, 0.1)]).linear.x > 0.0


def test_hazard_that_slid_under_the_bumper_still_stops_it(node):
    assert step(node, 'ok', [(0.28, 0.0), (0.25, 0.05)]).linear.x <= 0.0


def test_escape_grid_keeps_a_crater_the_lidar_looks_over(node):
    node._yaw_now = lambda now: (0.0, 0.0)
    crater = [(x, y) for x in np.arange(0.9, 1.3, 0.05) for y in np.arange(-0.2, 0.2, 0.05)]
    for _ in range(5):                                      # wall at 2.9 m behind it: rays pass over the crater
        step(node, 'ok', crater)
    ix, iy = node.grid.cell(node.pose[0] + np.array([1.1]), node.pose[1] + np.array([0.0]))
    assert node.grid.occupied()[ix[0], iy[0]]


def test_escape_drops_a_forward_move_onto_a_new_hazard(node):
    node._yaw_now = lambda now: (0.0, 0.0)
    step(node)
    node.esc.active = True
    node.move = (tuple(node.pose), 0.5, node._now() + 5, 0.1, 0.0)
    assert step(node, 'ok', [(1.5, 0.0)]).linear.x == 0.1        # far: goes on
    assert step(node, 'ok', [(0.45, 0.0)]).linear.x == 0.0 and node.move is None


def test_the_earlier_picture_is_one_from_a_little_further_back():
    from types import SimpleNamespace as NS
    pytest.importorskip('onnxruntime')
    from zane_drive.camera_hazards import CameraHazards
    drive = [((0.12 * k, 0.0, 0.0), k, (0.0, 0.0)) for k in range(6)]
    blurred = []
    view = NS(both=lambda now, old, guess: ((old, [round(float(v), 3) for v in guess[:3]]), None if old in blurred else guess))
    pick = lambda kept, pose: CameraHazards._hint(NS(kept=kept, cfg={'pair_m': 0.22, 'cam_x': 0.23}, view=view, tilt=(0.0, 0.0),
                                                     sess=NS(get_inputs=lambda: [0, NS(shape=[1, 1])])), pose, 'now')
    assert pick(drive, (0.72, 0.0, 0.0)) == (4, [-0.24, 0.0, 0.0])          # 24 cm back
    blurred += [4]
    assert pick(drive, (0.72, 0.0, 0.0)) == (5, [-0.12, 0.0, 0.0])          # that one can not be laid on: the next best
    blurred += [5]
    assert not np.any(pick(drive, (0.72, 0.0, 0.0)))                        # and no third try
    blurred.clear()
    assert pick(drive + [((0.55, 0.0, 1.3), 9, (0.0, 0.0))], (0.6, 0.2, 1.3))[0] == 9        # it has turned: the one that looks the same way
    none = [drive, None], [[(None, 7, (0.0, 0.0))], (1.0, 0.0, 0.0)], [drive, (-0.1, 0.0, 0.0)], [drive, (0.7, 0.0, 0.5)]        # reversed; turned on the spot
    assert all(isinstance(q, np.ndarray) and not q.any() for q in (pick(*v) for v in none))


def test_a_camera_that_stops_is_started_again(monkeypatch, tmp_path):
    import subprocess
    import sys
    import threading
    from types import SimpleNamespace as NS
    pytest.importorskip('onnxruntime')
    from zane_drive import camera_hazards as ch
    cmd = [sys.executable, '-c', r"import sys; sys.stdout.buffer.write(b'half of one \xff\xd8 a picture \xff\xd9 \xff\xd8 half')"]
    seen, waits = [], []

    class Node(NS):
        def __setattr__(self, k, v):
            super().__setattr__(k, v)
            if k == 'frame':
                seen.append((v[0], self.cam_dead))
    node = Node(cam=subprocess.Popen(cmd, stdout=subprocess.PIPE), cam_dead=False, cam_err=open(tmp_path / 'log', 'w+'), cfg={'latency_s': 0.08},
                lock=threading.Lock(), get_logger=lambda: NS(error=lambda s: None))
    monkeypatch.setattr(ch.time, 'sleep', waits.append)
    monkeypatch.setattr(ch.rclpy, 'ok', lambda: len(waits) < 3)
    ch.CameraHazards._read_camera(node)
    assert seen == [(b'\xff\xd8 a picture \xff\xd9', False)] * 3 and node.state == 'nodata'
