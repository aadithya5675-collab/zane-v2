"""Small helpers shared by the launch files (path to this package's config)."""
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


# Core split (operator 2026-12-15, RTOS-style): the time-critical sensor -> odometry -> motor chain
# runs on cores 0-1 at SCHED_FIFO priority 40 (user rtprio limit is 50); SLAM, Nav2, exploration,
# the map view and the bag run on cores 2-3 (where the depth model will also go).
RT_PREFIX = 'taskset -c 0,1 chrt -f 40'
NAV_CPUS = '2,3'
AGAIN = {'respawn': True, 'respawn_delay': 1.0}      # a program that ends in the middle of a run is started again (operator 2026-12-30)


def cfg(name):
    return PathJoinSubstitution([FindPackageShare('zane_bringup'), 'config', name])
