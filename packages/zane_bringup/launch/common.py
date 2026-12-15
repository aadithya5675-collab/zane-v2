"""Small helpers shared by the launch files (path to this package's config)."""
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def cfg(name):
    return PathJoinSubstitution([FindPackageShare('zane_bringup'), 'config', name])
