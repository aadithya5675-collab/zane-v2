"""As much of ROS as forward_avoid uses, for arena_sim.py where there is none (Windows): the same runs, without WSL and the 12 GB it holds."""
import sys
from types import ModuleType, SimpleNamespace as NS

import yaml

given = {}


def init(args=()):
    given.clear()
    args = iter(args)
    for a in args:
        if a == '--params-file':
            with open(next(args), encoding='utf-8') as f:
                given.update(yaml.safe_load(f)['forward_avoid']['ros__parameters'])
        elif a == '-p':
            k, _, v = next(args).partition(':=')
            given[k] = yaml.safe_load(v)


class Node:
    def __init__(self, name):
        self.p = {}

    def declare_parameter(self, k, v):
        self.p[k] = type(v)(given.get(k, v))

    def get_parameter(self, k):
        return NS(value=self.p[k])

    def get_logger(self):
        return NS(info=self.nothing, warn=self.nothing, error=self.nothing)

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=0))

    def nothing(self, *a, **k):
        return None

    create_publisher = create_subscription = create_timer = destroy_node = nothing


def install():
    msg = lambda **k: NS(**k)
    data = lambda data=0.0: NS(data=data)
    time = NS(from_msg=lambda m: NS(nanoseconds=m.sec * 10 ** 9 + m.nanosec))
    for name, has in {'rclpy': dict(init=init, shutdown=lambda: None, ok=lambda: True), 'rclpy.node': dict(Node=Node), 'rclpy.time': dict(Time=time),
                      'rclpy.executors': dict(ExternalShutdownException=type('ExternalShutdownException', (Exception,), {})), 'rclpy.qos': dict(qos_profile_sensor_data=None, QoSProfile=dict, ReliabilityPolicy=NS(BEST_EFFORT=0), DurabilityPolicy=NS(TRANSIENT_LOCAL=0)),
                      'geometry_msgs.msg': dict(Twist=lambda: NS(linear=NS(x=0.0), angular=NS(z=0.0))), 'nav_msgs.msg': dict(Odometry=msg), 'sensor_msgs.msg': dict(LaserScan=msg),
                      'std_msgs.msg': dict.fromkeys(('Float32', 'Float32MultiArray', 'Float64MultiArray', 'Int32MultiArray', 'String'), data), 'builtin_interfaces.msg': dict(Time=msg),
                      'nav2_msgs.msg': dict(CollisionMonitorState=msg), 'tf2_ros': dict(Buffer=lambda: None, TransformListener=lambda *a: None)}.items():
        sys.modules.setdefault(name.split('.')[0], ModuleType(name.split('.')[0]))
        sys.modules[name] = sys.modules.get(name) or ModuleType(name)
        sys.modules[name].__dict__.update(has)
