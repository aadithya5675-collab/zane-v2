from zane_dashboard import server


def test_modes():
    assert 'motors:=false' in server.MODES['scan'] and 'nav:=false' in server.MODES['scan']
    assert 'motors:=true' in server.MODES['run'] and 'simple:=true' in server.MODES['run']
    assert 'nav:=false' in server.MODES['run']


def test_leftover_pids_never_includes_self():
    import os
    assert os.getpid() not in server.leftover_pids()


def test_is_ours_matches_programs_not_shell_text():
    ours = server.is_ours
    assert ours('/opt/ros/jazzy/lib/slam_toolbox/async_slam_toolbox_node --ros-args')
    assert ours('/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch zane_bringup run.launch.py motors:=true')
    assert ours('taskset -c 2,3 ros2 launch zane_bringup slam.launch.py')
    assert ours('/usr/bin/python3 /home/zane/zane-v2/install/zane_drive/lib/zane_drive/esc_driver --ros-args')
    assert ours('/usr/bin/python3 /opt/ros/jazzy/bin/ros2 bag record --max-cache-size 0 -o x /scan')
    # the SSH shell that was killed: only mentions the paths as text
    assert not ours("bash -c ps -u zane | grep -E '/opt/ros/jazzy/lib|ros2 launch'")
    assert not ours('sshd: zane@notty')
    assert not ours('/usr/bin/python3 /home/zane/zane-v2/install/zane_dashboard/lib/zane_dashboard/dashboard')
