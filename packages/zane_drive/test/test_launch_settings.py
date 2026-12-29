"""What the driver really gets from run.launch.py: in the arena its file wins over the launch defaults (needs ROS: runs on the Pi / in WSL)."""
import importlib.util
import os
from pathlib import Path

import pytest
import yaml

rclpy = pytest.importorskip('rclpy')
launch = pytest.importorskip('launch')
PKG = Path(__file__).parent.parent


def settings(tmp_path, monkeypatch, **args):
    from zane_drive.forward_avoid import ForwardAvoid
    for d in ('share/ament_index/resource_index/packages', 'lib/zane_drive'):
        (tmp_path / d).mkdir(parents=True)
    (tmp_path / 'share/ament_index/resource_index/packages/zane_drive').touch()
    (tmp_path / 'share/zane_drive').symlink_to(PKG)
    for exe in ('forward_avoid', 'gyro_odom'):
        (tmp_path / 'lib/zane_drive' / exe).touch(0o755)
    monkeypatch.setenv('AMENT_PREFIX_PATH', f"{tmp_path}:{os.environ['AMENT_PREFIX_PATH']}")
    spec = importlib.util.spec_from_file_location('run_launch', PKG.parent / 'zane_bringup/launch/run.launch.py')
    run = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(run)
    context = launch.LaunchContext()
    for e in run.generate_launch_description().describe_sub_entities():
        if isinstance(e, launch.actions.DeclareLaunchArgument):
            e.execute(context)
    context.launch_configurations.update(args)
    node = run.planner(context)[-1]
    node._perform_substitutions(context)
    context.extend_locals({'ros_specific_arguments': {'name': '__node:=forward_avoid', 'ns': '__ns:=/'}})
    cmd = [launch.utilities.perform_substitutions(context, c) for c in node.cmd]
    rclpy.init(args=['--ros-args', '--log-level', 'fatal'] + cmd[cmd.index('--ros-args') + 1:])
    n = ForwardAvoid()
    try:
        return n.cfg, n.wm
    finally:
        n.destroy_node()
        rclpy.shutdown()


def test_the_arena_file_wins(tmp_path, monkeypatch):
    cfg, memory = settings(tmp_path, monkeypatch, arena='true', route='8,0,E180;8,-4,D180;0,0')
    assert cfg['min_us'] == 180.0 and cfg['camera_max_speed'] == yaml.safe_load((PKG / 'config/forward_avoid_arena.yaml').read_text())['forward_avoid']['ros__parameters']['camera_max_speed'] and memory is not None
    assert cfg['route'] == '8,0,E180;8,-4,D180;0,0'


def test_indoors_the_launch_line_wins(tmp_path, monkeypatch):
    cfg, memory = settings(tmp_path, monkeypatch, min_us='150.0')
    assert cfg['min_us'] == 150.0 and memory is None
