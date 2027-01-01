"""ROS 2 node: simple run mode. Drive forward; when the lidar sees something in the strip ahead,
turn on the spot toward the open side until the strip is clear; never reverse. Event-driven: one
decision per filtered scan (/scan, ~13 Hz), published as /cmd_vel for esc_driver.
Logic is in avoid.decide (unit-tested); this file only converts the scan to rover-frame points.
variable_speed (operator 2026-12-17): forward speed from speed_plan.SpeedPlanner (ramp up when free from the last
run's speed, slow near obstacles, push harder when the lidar says it is stuck). Off = the fixed forward_speed.
TF/timing (2026-12-19): the laser->base_link transform
is looked up at the scan's own stamp; the scan is corrected for its age (rotation from the STM32 yaw rate, travel from
the commanded speed x real_speed_scale); close points are remembered for memory_age_s (memory.ObstacleMemory) so
obstacles that drop out or pass beside the body still count for the turn and curve checks.
Goal / route mode (operator 2026-12-20, off when goal_m is 0 and route is empty): drive through waypoints given in the
frame of where AUTO started (x ahead, y left; route 'x,y[,hold_s];...', goal_m X = route 'X,0'), using yalio's pose
(/odom_yalio). At each waypoint: hold if asked, turn to face the next leg (the last one: the start heading), go on.
A last step 'back' retraces the path it actually drove (breadcrumbs, loops cut, simplified to corners) to the start.
A waypoint 'x,y,E' / 'x,y,D' (operator 2026-12-22) stops there and runs the bucket's EXCAVATE / DUMP routine on the
STM32 (/bucket_cmd -> /bucket_done) instead of a hold, then turns on; a failed routine ends the route. 'E180' / 'D180':
first turn on the spot until it faces that many degrees (+ left; the bucket is at the back) from the direction of its leg, then the routine
(2026-12-28: it was from the way it came in, up to 60 deg off after a rock: digging left the 1.5 m of the excavation zone). 'T180': only the turn.
loop (operator 2026-12-28; no time limit since 2026-12-29): from the last waypoint it begins the route again, until the operator switches AUTO off.
fence, board_fix, dig_pick (operator 2026-12-29, all off; arena.py): keep fence_m inside the walls the lidar does not see, by the arena's known size; correct where
the start is by up to four flat boards in the start zone; dig where there is room in the excavation zone when the given place has none.
zane_drive.goal steers only while decide() says the way ahead is clear.
seq_m (operator 2026-12-22, arena: yalio got lost with few lidar returns and the route turned the wrong way): plain
forward + avoid, no position and no goal turns; after seq_m driven metres (from the pulses) stop, EXCAVATE, DUMP, stay. With loop
EXCAVATE and DUMP follow each other until AUTO is switched off."""
import math
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray, String
from tf2_ros import Buffer, TransformListener

from zane_drive.avoid import _strip, arc_hits, decide, find_gap, outline, turn_angle
from zane_drive.escape import EscapeController, LocalGrid
from zane_drive.goal import (add_crumb, at_goal, best_heading, blend_start, brake_speed, bucket_turn, corner_kind, from_odom,
                             goal_distance, goal_step, heading_clear, leg_heading, plan_grid, room_behind, simplify_path, to_odom, wrap)
from zane_drive import arena, snap, state
from zane_drive.memory import ObstacleMemory, age_correct
from zane_drive.speed_plan import SpeedPlanner, load_speed, moved_by_scan, save_speed
from zane_drive.stm_link import US_PER_MPS
from zane_drive.world_memory import WorldMemory

DISC = np.array([(a, b) for a in np.arange(-0.4, 0.41, 0.1) for b in np.arange(-0.4, 0.41, 0.1) if math.hypot(a, b) < 0.46])      # a felt crater: under one of the wheels, 35 cm from the middle


class ForwardAvoid(Node):
    def __init__(self):
        super().__init__('forward_avoid')
        defaults = {'forward_speed': 0.15, 'turn_rate': 0.6, 'half_width': 0.24, 'side_margin': 0.05,
                    'front_x': 0.32, 'stop_distance': 0.60, 'clear_margin': 0.15, 'steer_distance': 0.60,
                    'camera_grow_m': 0.0, 'steer_rate': 0.3, 'steer_speed_factor': 0.7, 'back_x': -0.55, 'body_margin': 0.03,
                    'step_deg': 5.0, 'max_turn_deg': 120.0, 'max_range': 3.0,
                    'variable_speed': False, 'speed_file': '~/.zane/last_speed.json', 'start_us': 178.0,
                    'min_us': 110.0, 'cap_us': 230.0, 'ramp_up_us_per_s': 10.0, 'free_distance': 2.0,
                    'slow_distance': 1.6, 'min_valid_ratio': 0.3, 'push_lockout': 0.6, 'stuck_window_s': 1.5,
                    'stuck_steps': 3, 'stuck_step_us': 30.0, 'stuck_max_us': 290.0, 'give_up_s': 2.0,
                    'sector_deg': 45.0, 'motion_window_s': 1.0, 'scan_change_m': 0.02,
                    'real_speed_scale': 1.0, 'arc_horizon_s': 1.0, 'arc_dt': 0.1,
                    'age_correct': True, 'memory': True, 'memory_age_s': 1.5, 'memory_range': 1.2,
                    'yaw_timeout_s': 0.5, 'mps_per_us': 0.35 / 178.0,
                    'turn_mode': 'continuous', 'turn_extra_deg': 5.0, 'turn_wait_s': 6.0, 'bucket_wait_s': 75.0, 'commit_s': 1.5,
                    'reverse_enabled': False, 'wedge_deg': 50.0, 'reverse_speed': 0.12, 'reverse_s': 0.4,
                    'reverse_turn_rate': 0.5, 'reverse_block_s': 1.5,
                    'escape': False, 'escape_speed': 0.12, 'escape_retry': False, 'escape_tight_deg': 70.0, 'route_narrow_m': 0.0, 'move_min_us': 80.0,
                    'measured_pose': False, 'push_first': False, 'odom_stale_s': 1.0, 'stuck_travel_m': 0.06, 'push_keep_m': 0.0,
                    'pivot_x': 0.0,
                    'seq_m': 0.0, 'goal_m': 0.0, 'route': '', 'loop': False, 'back_tol': 0.10, 'goal_tol': 0.05, 'goal_turn_deg': 15.0, 'goal_align_deg': 5.0,
                    'goal_corr_w': 0.35, 'goal_corr_on_deg': 4.0, 'goal_corr_off_deg': 1.0, 'goal_near_m': 1.0,
                    'turn_still_s': 0.3, 'corner_pass_deg': 20.0, 'corner_blend_deg': 75.0, 'blend_v': 0.28,
                    'blend_w': 0.45, 'blend_done_deg': 8.0, 'brake_decel': 0.45, 'brake_latency': 0.12,
                    'snap': False, 'snap_range': 3.0, 'snap_dist': 1.0, 'snap_min_points': 15, 'snap_max_rms': 0.05,
                    'snap_max_shift': 0.6, 'snap_max_deg': 10.0, 'goal_detour_deg': 120.0, 'goal_away_deg': 90.0,
                    'goal_away_s': 3.0, 'goal_side_extra_deg': 30.0, 'goal_commit_m': 0.3, 'goal_margin_deg': 5.0,
                    'goal_comp_deg': 0.0,
                    'world_memory': False, 'wm_range': 2.5, 'wm_keep_s': 10.0, 'wm_confirm_s': 0.5,
                    'wm_confirm_hits': 6, 'wm_see_through': 0.3, 'wm_warmup_s': 1.0, 'wm_close_m': 0.15, 'wm_moved_m': 0.0, 'bump_keep_s': 0.0, 'open_ground': False, 'goal_pass_m': 0.0, 'route_plan': False, 'goal_give_m': 0.0,
                    'fence': False, 'fence_m': 0.3, 'fence_stop_m': 0.6, 'board_fix': False, 'tag_cm': 0.0, 'dig_pick': False, 'dig_step_m': 0.0, 'dig_back_m': 1.5,
                    'first_way': False, 'back_out_m': 0.5, 'dump_behind_m': 0.0, 'dump_aim_deg': 0.0,
                    'arena_back': 1.0, 'arena_left': 1.0, 'arena_long': 9.0, 'arena_wide': 5.0,
                    'board_back_1': 0.7, 'board_back_2': 1.7, 'board_left_1': 0.8, 'board_left_2': 1.8, 'board_back_off': 0.0, 'board_left_off': 0.0,
                    'use_camera': False, 'camera_max_speed': 0.25, 'known_speed': 0.0, 'camera_stale_s': 3.0, 'camera_wait_s': 0.0, 'keep_craters': False, 'felt_deg': 0.0, 'keep_state': False}
        for k, v in defaults.items():
            self.declare_parameter(k, v)
        self.cfg = {k: self.get_parameter(k).value for k in defaults}
        self.began = self.get_clock().now().nanoseconds * 1e-9 - time.monotonic()        # for _now()
        self.turning = 0
        self.planner = None
        if self.cfg['variable_speed']:
            self.planner = SpeedPlanner(self.cfg, load_speed(self.cfg['speed_file'], self.cfg['start_us']))
            self.get_logger().info(f'variable speed: starting at {self.planner.speed_us:.0f} us')
        self.history = deque()        # (t, forward-sector ranges) for the lidar motion check
        self.saved_us = self.planner.speed_us if self.planner else None
        self.last_save = 0.0
        self.last_state = None
        self.memory = ObstacleMemory(self.cfg, self.cfg['memory_age_s'], self.cfg['memory_range']) \
            if self.cfg['memory'] else None
        self.yaw = []                 # recent (t, yaw) from the STM32, unwrapped
        self.last_v = 0.0             # last commanded forward speed (m/s, planner units)
        self.mem_t, self.mem_yaw, self.mem_pose = None, None, None
        self.create_subscription(Float32, 'stm/yaw', self._on_yaw, 10)
        # turn-by-angle (operator 2026-12-19): ask the STM32 for the gap angle, wait for its done report
        self.turn_pub = self.create_publisher(Float32, 'turn_cmd', 10)
        self.create_subscription(Float32MultiArray, 'turn_done', self._on_turn_done, 10)
        self.turn_pending_since = None
        self.stm_mode = None          # turns are only asked for while the STM32 is in AUTO
        self.create_subscription(String, 'stm/mode', lambda m: setattr(self, 'stm_mode', m.data), 10)
        self.turn_started = 0.0       # continuous mode: when the current pivot direction was chosen
        self.reverse_until = 0.0      # wedged: backing off until then (operator 2026-12-19)
        self.reverse_w = 0.0          # yaw rate of the planned reverse arc
        # the rover's real forward speed from the pulses the STM32 actually outputs (after the collision monitor and
        # its own failsafe), not the planner's request: a held rover must not 'move' the memory (research item 3)
        self.real_speed, self.real_speed_t = 0.0, 0.0
        self.create_subscription(Int32MultiArray, 'esc/pulse_us', self._on_pulses, 10)
        self.cm_active_until = 0.0    # collision monitor braking (+0.5 s grace): no stuck detection
        try:
            from nav2_msgs.msg import CollisionMonitorState
            self.create_subscription(CollisionMonitorState, 'collision_monitor_state', self._on_cm, 10)
        except ImportError:
            pass
        # confined-space escape: local grid in a frame that follows
        # the STM32 yaw and the real pulses; only used in turn_mode angle
        self.esc = EscapeController() if self.cfg['escape'] else None
        if self.esc is not None:
            self.esc.retry, self.esc.clear = self.cfg['escape_retry'], self.cfg['body_margin']
            self.esc.tight = math.radians(self.cfg['escape_tight_deg'])
        self.grid = LocalGrid()
        self.grid.pivot_x = self.cfg['pivot_x']
        self.pose = [0.0, 0.0]        # local-frame position (m), integrated from the real speed along the yaw
        self.pose_t = None
        self.pose_ref = None          # measured_pose: the gyro_odom position self.pose was last advanced to
        self.move = None              # escape drive / reverse running: (start xy, distance, give-up time, v, w)
        self.odom_pose, self.goal_start, self.goal_done, self.goal_aligned = None, None, False, False
        self.route, self.actions = self._parse_route(self.cfg['route'])
        self.route = self.route or ([(self.cfg['goal_m'], 0.0, 0.0)] if self.cfg['goal_m'] > 0 else [])
        self.plan, self.start_t, self.lap = list(self.route), 0.0, 1       # loop: the route as given, when AUTO started, which round this is
        self.within = self._reachable(self.plan)       # the same: where the rover stands for it, and with the fence on moved inside it as far as needed
        if self.within != self.plan:
            self.get_logger().info('route: the rover goes to ' + ' -> '.join('back' if len(w) == 1 else f'({w[0]:.2f}, {w[1]:.2f})' for w in self.within))
        self.route = list(self.within)
        self.bucket_state, self.bucket_t = None, 0.0   # None | 'running' | 'done' for the current waypoint's action
        self.tries, self.again, self.kept_t = 0, 0, -9.0         # how often it failed here; how often this program was started again on this leg; when _keep() last wrote
        self.aimed = False            # this dump has been turned to its place
        self.shifting = None          # dump_behind_m: since when and which way it drives the last centimetres before this dump; False: done
        self.worked = []              # where its bucket was while it dug and dumped (odometry frame), every 0.3 m
        self.bucket_pub = self.create_publisher(String, 'bucket_cmd', 10)
        self.create_subscription(String, 'bucket_done', self._on_bucket_done, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))     # the last one, though it came while this program was away
        self.seq_d, self.seq_t, self.seq_i = 0.0, None, None   # seq_m: metres driven, last time, bucket step (None = driving)
        self.leg, self.hold_until, self.arrived = 0, None, False
        self.still_since, self.correcting, self.blend, self.waiting_still = None, False, None, False
        self.real_pts = np.zeros((0, 2))               # this scan as it came, without the fence
        self.snap_ref, self.pose_fix, self.snap_tries = None, None, 0
        self.away_since = None
        self.commit_xy, self.avoid_turn_pending = None, False   # ping-pong fix F1 (2026-12-22)
        self.cam_edge = self.cam_now = self.cam_seen = self.cam_ring = self.bare_pts = np.zeros((0, 2))
        # route_plan: how far to back out first; when, for which leg and what the last plan was, and whether backing out was considered; since when
        # here is as near to the waypoint as it gets, for good; for which leg and when that was so for the first time
        self.back_out, self.way_seen, self.stay_since, self.no_way, self.stay_first = 0.0, (-9.0, 0, None, False), None, False, (-1, 0.0)
        self.body = tuple(self.cfg[k] for k in ('back_x', 'front_x', 'half_width')) + (0.05,)        # for the world memory: nothing real in there
        self.crumbs = [] if self.route and self.route[-1] == ('back',) else None   # driven path for 'back'
        # remembered obstacles (zane_drive/world_memory.py): static things kept in place by yalio's pose
        self.turned_at = None         # where the last turn on the spot ended
        self.asked_for = set()        # legs whose waypoint _make_room has moved
        self.other_way = set()        # dig_pick: legs whose digging faces the other way than given
        self.dug = []                 # dig_step_m: the middles of the pits it has dug, in the route's frame
        self.lacks = {}               # dig_pick: the most that was missing at each place while it drives up to this dig
        self.been = {}                # known_speed: how it went in every round, as trail; not kept over a restart: then it is slow for one more round
        self.trail = {}               # first_way: how it went in the first round, leg by leg, a point every 0.3 m in the route's frame
        self.holes = np.zeros((0, 2))                # the craters on the map that count, odometry frame
        self.boards = arena.Boards(self.cfg) if self.cfg['board_fix'] else None
        self.tags, self.tag_t, self.turned_t = arena.Tags(self.cfg) if self.cfg['tag_cm'] else None, -math.inf, 0.0         # when the last one was read and the last turn ended
        if self.tags is not None:
            self.create_subscription(Float32MultiArray, 'camera/tags', self._on_tags, 10)
        self.wm = WorldMemory(max_range=self.cfg['wm_range'], confirm_s=self.cfg['wm_confirm_s'],
                              confirm_hits=self.cfg['wm_confirm_hits'], keep_s=self.cfg['wm_keep_s'],
                              see_through=self.cfg['wm_see_through'],
                              close_m=self.cfg['wm_close_m'], moved_m=self.cfg['wm_moved_m']) if self.cfg['world_memory'] else None
        self.wm_ahead = 0
        self.odom_first_t = None
        # camera hazards (camera_hazards.py, plan 2026-12-22): low rocks / craters the lidar misses, odom-frame points
        self.cam_pts, self.cam_state, self.cam_since, self.cam_t = np.zeros((0, 2)), 'nodata', -1.0, 0.0
        self.odom_t, self.cam_block, self.cam_bad = 0.0, False, None          # cam_bad: since when the camera is not ok
        self.craters, self.dips, self.cross_t = np.zeros((0, 2)), False, 0.0      # its craters alone; are they among cam_pts; until when it drives across them
        self.pits, self.felt = np.zeros((0, 2)), []       # keep_craters: those it saw, those a wheel was in: [x, y, is it off it], all in the route's frame
        if self.cfg['use_camera'] and self.cfg['felt_deg'] > 0.0:
            self.create_subscription(String, 'stm/serial', self._on_serial, 10)
        if self.cfg['use_camera']:
            self.create_subscription(Float32MultiArray, 'camera/flat', self._on_flat, 10)
            self.create_subscription(Float32MultiArray, 'camera/craters', self._on_craters, 10)       # before the hazards: sent in this order
            self.create_subscription(Float32MultiArray, 'camera/hazards', self._on_cam_pts, 10)
            self.create_subscription(String, 'camera/status', self._on_cam_status, 10)
        self.track, self.gone = deque(), 0.0      # measured_pose: (t, m driven so far) of the last motion_window_s from gyro_odom
        self.push = 0.0               # push_first: speed command that is to free the rover now (0 = not pushing)
        self.push_from = (0.0, 0.0)   # where that push began
        if self.route or self.wm is not None or self.cfg['use_camera'] or self.cfg['measured_pose']:
            # yalio's own pose: the EKF gets no gyro with stm:=true (no /imu/data), so its heading never changes
            self.create_subscription(Odometry, 'odom_yalio', self._on_odom, 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.pub = self.create_publisher(Twist, 'cmd_vel', 10)
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)      # planning may take longer than a scan: go on with the newest, not with those that waited
        self.create_subscription(LaserScan, 'scan', self._scan, newest if self.cfg['route_plan'] else qos_profile_sensor_data)
        self.get_logger().info(f'forward_avoid: {self.cfg}')
        if self.cfg['keep_state']:
            self._resume()

    def create_subscription(self, kind, topic, callback, *args, **more):
        """A fault in one message does not end the run; after one in a scan the rover stands until the next."""
        return super().create_subscription(kind, topic, state.guard(self, callback, *[self._halt] * (callback == self._scan)), *args, **more)

    def _halt(self):
        self.pub.publish(Twist())
        self.last_v = 0.0

    def _keep(self, now):
        """What it needs to go on from here when it ends and is started again, twice a second."""
        self.kept_t, b = now, self.boards
        state.save('route', route=self.cfg['route'], start=self.goal_start, gone=now - self.start_t, lap=self.lap, leg=self.leg, done=self.goal_done, again=self.again,
                   dug=self.dug, worked=self.worked, trail=list(self.trail.items()), pits=self.pits.round(2).tolist(), felt=self.felt, bucket=now - self.bucket_t if self.bucket_state == 'running' else None,
                   boards=None if b is None or b.x is None else (b.known, b.v, b.x.tolist(), b.P.tolist()))

    def _resume(self):
        """It ended in the middle of a run and was started again: on from there."""
        d = state.load('route')
        if not d or d['route'] != self.cfg['route'] or self.crumbs is not None:
            return
        then = self._now() - d['ago']
        self.goal_start, self.start_t, self.lap, self.leg, self.goal_done, self.again = tuple(d['start']), then - d['gone'], d['lap'], d['leg'], d['done'], d['again'] + 1
        try:                                                     # what else it remembers; it finds its way without that too
            self.dug, self.worked = ([tuple(q) for q in d[k]] for k in ('dug', 'worked'))
            self.trail = {leg: [tuple(q) for q in way] for leg, way in d['trail']}
            self.pits, self.felt = np.array(d['pits'], float).reshape(-1, 2), d['felt']
            if self.boards is not None and d['boards']:
                (self.boards.known, self.boards.v), (self.boards.x, self.boards.P), self.boards.then = d['boards'][:2], map(np.array, d['boards'][2:]), then
        except (KeyError, TypeError, ValueError):
            self.get_logger().error('route: started again, but part of what it remembered cannot be read')
        if d['bucket'] is not None:                              # the STM32 goes on with that by itself and reports it
            self.arrived, self.bucket_state, self.bucket_t = True, 'running', then - d['bucket']
        if self.again > 2:                                       # something here ends it every time
            self.leg, self.again, self.arrived, self.bucket_state = self.leg + 1, 0, False, None
            if self.leg == len(self.route):
                self.leg, self.lap, self.goal_done = 0, self.lap + 1, not self.cfg['loop']
        self.get_logger().warn(f'route: started again in round {self.lap}, on to waypoint {self.leg + 1}')

    def _top_speed(self):
        """camera_max_speed: the camera needs that time to see a new crater. known_speed where the rover drove in an earlier round and over no crater (operator 2027-01-01):
        a track of its own within 25 cm here and for the next 1.2 m, and nothing seen or remembered within 25 cm of its sides in the next 1.5 m."""
        c = self.cfg
        been = [q for (lap, _), way in self.been.items() if lap < self.lap for q in way] if c['known_speed'] > 0.0 else ()
        if been and self.cam_bad is None and self.wm is not None:
            pose = self._rpose()
            (x, y), th = from_odom(self.goal_start, pose), pose[2] - self.goal_start[2]
            on_it = all(np.hypot(*(np.array(been) - (x + d * math.cos(th), y + d * math.sin(th))).T).min() < 0.25 for d in (0.0, 0.4, 0.8, 1.2))
            p = np.vstack((self.wm.known(self.odom_pose, self.body), self.bare_pts, self.cam_seen))
            if on_it and not np.any((p[:, 0] > 0.0) & (p[:, 0] < c['front_x'] + 1.5) & (np.abs(p[:, 1]) < c['half_width'] + 0.25)):
                return c['known_speed']
        return c['camera_max_speed']

    def _plan_speed(self, m, r, a, pts, v):
        c = self.cfg
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        ang = (a + math.pi) % (2 * math.pi) - math.pi
        sector = np.abs(ang) < math.radians(c['sector_deg'])
        rs = np.where(np.isfinite(r) & (r > m.range_min), r, np.nan)[sector]
        valid = float(np.mean(np.isfinite(rs))) if rs.size else 0.0
        half = c['half_width'] + c['side_margin']
        ahead = pts[(pts[:, 0] > c['front_x'] - 0.02) & (np.abs(pts[:, 1]) < half)] if len(pts) else pts
        d_ahead = float(ahead[:, 0].min() - c['front_x']) if len(ahead) else math.inf
        self.history.append((t, rs))
        old = None
        while self.history and t - self.history[0][0] > c['motion_window_s']:
            old = self.history.popleft()       # the scan just over motion_window_s ago
        moved = moved_by_scan(old[1], rs, c['scan_change_m']) if old is not None else None
        gone = self._measured_travel(self._now())
        if gone is not None:                   # gyro_odom measures the travel itself: needs no clear view ahead
            moved, valid = gone > c['stuck_travel_m'], max(valid, c['min_valid_ratio'])
            if not self.planner.boost_steps:
                self.push_from = tuple(self.pose)
            elif moved and math.dist(self.pose, self.push_from) < c['push_keep_m']:
                moved = None        # the push works: keep it until it is through the soft spot
        if self._now() < self.cm_active_until:
            moved = None              # the collision monitor is holding it: not 'stuck', don't push harder
        us = self.planner.step(t, v > 0.0, d_ahead, valid, moved)
        p = self.planner
        top = self._top_speed() / c['mps_per_us'] + p.boost_steps * c['stuck_step_us'] if c['use_camera'] else math.inf
        self.push = min(us, top) / US_PER_MPS if c['push_first'] and p.boost_steps and v > 0.0 else 0.0
        if p.state != self.last_state:
            self.get_logger().info(f'speed: {p.state} {min(us, top):.0f} us (free speed {p.speed_us:.0f}, ahead {d_ahead:.2f} m, '
                                   f'lidar valid {valid:.0%})')
            self.last_state = p.state
        if p.state == 'cruise' and abs(p.speed_us - self.saved_us) >= 1.0 and t - self.last_save > 2.0:
            save_speed(c['speed_file'], p.speed_us)
            self.saved_us, self.last_save = p.speed_us, t
        if v <= 0.0:
            return v
        if us <= 0.0:
            return 0.0                # gave up for a moment
        # keeps decide's steer-zone factor, but never under min_us: 100 us stood still in sand for 7 s (arena 2026-12-22)
        return max(us * v / c['forward_speed'], c['min_us']) / US_PER_MPS

    @staticmethod
    def _parse_route(text):
        """'5.8,0;5.8,-4,5;0,0' -> [(5.8, 0, 0), (5.8, -4, 5), (0, 0, 0)]: x ahead, y left of the start, hold s.
        A last 'back' -> ('back',): retrace the driven path to the start. A third field E / D instead of the hold:
        excavate / dump there, 'E180' / 'D-90': turn that many degrees (+ left) first; 'T180': only turn.
        Returns (waypoints, {waypoint index: ('EXCAVATE' | 'DUMP' | 'TURN', turn deg)})."""
        out, actions = [], {}
        parts = [q for q in text.replace(' ', '').split(';') if q]
        for i, part in enumerate(parts):
            if part.lower() == 'back':
                if i != len(parts) - 1 or i == 0:
                    raise ValueError("route: 'back' must be the last step, after at least one waypoint")
                out.append(('back',))
                continue
            if part:
                f = part.split(',')
                if len(f) == 3 and f[2][:1].upper() in ('E', 'D', 'T'):
                    actions[len(out)] = ({'E': 'EXCAVATE', 'D': 'DUMP', 'T': 'TURN'}[f[2][:1].upper()], float(f[2][1:] or 0.0))
                    if actions[len(out)] == ('TURN', 0.0):
                        raise ValueError(f'route waypoint {part!r}: T needs an angle, e.g. T180')
                    f[2] = '0'
                v = [float(x) for x in f]
                if len(v) not in (2, 3):
                    raise ValueError(f'route waypoint {part!r}: want x,y or x,y,hold_s or x,y,E|D|T[turn_deg]')
                out.append((v[0], v[1], v[2] if len(v) == 3 else 0.0))
        return out, actions

    def _on_craters(self, m):
        self.craters = np.asarray(m.data, np.float64).reshape(-1, 2)

    def _on_flat(self, m):
        """Craters of the camera that the TF-Luna saw flat (camera_hazards, luna_act), odom frame: not remembered any longer."""
        for q in np.asarray(m.data, np.float64).reshape(-1, 2) if self.goal_start is not None else ():
            self.pits = self.pits[np.hypot(*(self.pits - from_odom(self.goal_start, q)).T) > 0.4]

    def _on_cam_pts(self, m):
        self.cam_pts = np.asarray(m.data, np.float64).reshape(-1, 2)
        dip = np.isin(self.cam_pts @ (1, 1j), self.craters @ (1, 1j))         # the same points, so exactly equal
        if self.goal_start is not None and self.odom_pose is not None:
            start, turn = self.goal_start[:2], arena.rot(self.goal_start[2])
            q = (self.cam_pts - start) @ turn                     # in the route's frame
            if self.cfg['fence']:                                 # craters lie only in the obstacle zone (rulebook): hollows beside old heaps and boards cost 20 to 70 s a round (1 January)
                keep = ~dip | arena.in_open(self.cfg, q)
                self.cam_pts, q, dip = self.cam_pts[keep], q[keep], dip[keep]
            if self.cfg['keep_craters']:
                more = self._kept(q[dip])
                self.cam_pts, q, dip = np.vstack((self.cam_pts, more @ turn.T + start)), np.vstack((q, more)), np.append(dip, np.ones(len(more), bool))
            if self.cfg['fence']:                                 # legs behind the glass
                x0, x1, y0, y1 = arena.edge(self.cfg)
                keep = (q[:, 0] > x0) & (q[:, 0] < x1) & (q[:, 1] > y0) & (q[:, 1] < y1)
                self.cam_pts, dip = self.cam_pts[keep], dip[keep]
        self.dips, self.holes = bool(dip.any()), self.cam_pts[dip]
        if self._now() < self.cross_t:
            self.cam_pts = self.cam_pts[~dip]
        self.cam_edge, grow = np.zeros((0, 2)), self.cfg['camera_grow_m']
        if grow > 0.0 and len(self.cam_pts):          # the map is 10-20 cm off by the time it turns beside a thing it saw 15 s ago
            self.cam_edge, self.cam_pts = outline(self.cam_pts, grow), outline(self.cam_pts)

    def _kept(self, seen):
        """The craters it knows from earlier in this run and that are not among `seen`, those on the map now, both (N, 2) in the route's frame. The map forgets after a
        minute, and one the camera missed in the first round it drove over in every other (17:33 on 2026-12-30). The boards keep that frame right."""
        me = from_odom(self.goal_start, self._rpose())
        gap = lambda p, q: np.hypot(*(p[:, None] - q[None]).transpose(2, 0, 1)).min(1, initial=9.0)
        left = seen[(np.hypot(*(seen - me).T) > 1.5) & arena.in_open(self.cfg, seen)]            # behind it, out of the picture: the map's last word
        if len(left):
            self.pits = np.vstack((self.pits[gap(self.pits, left) > 0.5], left))
        for f in self.felt:
            f[2] = f[2] or math.dist(f[:2], me) > 1.0
        old = np.vstack([self.pits] + [DISC + f[:2] for f in self.felt if f[2]])
        return old[gap(old, seen) > 0.3]

    def _on_serial(self, m):
        """A wheel in a crater tilts it by 11 to 22 deg, plain sand by 5 to 6.5 in the worst tenth (2026-12-30): so it learns of one the camera did not see."""
        d = dict(q.split('=', 1) for q in m.data.split(',') if '=' in q)
        try:
            tilt = float(d['most']) if 'most' in d else math.hypot(float(d['nose']), float(d['side']))        # most: in the program of the STM32 since 2026-12-30
        except (KeyError, ValueError):
            return
        if not tilt >= self.cfg['felt_deg'] or self.goal_start is None or self.odom_pose is None or self.stm_mode != 'A' or self.bucket_state == 'running':
            return
        x, y, th = self._rpose()
        q = from_odom(self.goal_start, (x + self.cfg['pivot_x'] * math.cos(th), y + self.cfg['pivot_x'] * math.sin(th)))
        if arena.in_open(self.cfg, np.array([q]))[0] and all(math.dist(f[:2], q) > 0.4 for f in self.felt):
            self.felt.append([*q, False])
            self.get_logger().info(f'a wheel in a crater at ({q[0]:.1f}, {q[1]:.1f}), {tilt:.0f} deg: remembered')

    def _on_cam_status(self, m):
        f = m.data.split(' ', 2)
        self.cam_state, self.cam_since, self.cam_t = f[0], float(f[1]), self._now()

    def _camera_points(self, now):
        """Camera hazards in base_link now, and cam_block = no forward driving (camera not ok). Points under the rover's
        own outline are dropped (pose error beside a hazard; they would read as 'wedged'), and what its own bucket left. cam_seen: without the ring of camera_grow_m,
        cam_ring: the ring alone."""
        self.cam_seen = self.cam_ring = np.zeros((0, 2))
        self.cam_bad = None if self._camera_ok(now) else self.cam_bad or now
        # for good it is no reason to stand: a crater crossed costs 30 points, a run that ends all of them (operator 2026-12-30)
        self.cam_block = self.cam_bad is not None and not 0.0 < self.cfg['camera_wait_s'] < now - self.cam_bad
        if self.cam_bad is not None:
            self.get_logger().warn(f'camera not ok ({self.cam_state}, last good frame {self.cam_since:.1f} s ago): '
                                   + ('no forward driving' if self.cam_block else 'on without it'), throttle_duration_sec=3.0)
        if not len(self.cam_pts) or self.odom_pose is None:
            return np.zeros((0, 2))
        ox, oy, th = self.odom_pose
        dx, dy = (np.vstack((self.cam_pts, self.cam_edge)) - (ox, oy)).T
        p = np.column_stack((math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy))
        c = self.cfg
        wide = np.abs(p[:, 1]) < c['half_width']
        seen = np.arange(len(p)) < len(self.cam_pts)
        # first seen close, it has slid 'under' the bumper by the time the frame is ready (0.6 s): it is still in front of it
        p[wide & seen & (p[:, 0] > c['front_x'] - 0.2) & (p[:, 0] < c['front_x'] + 0.02), 0] = c['front_x'] + 0.02
        body = (p[:, 0] > c['back_x']) & (p[:, 0] < c['front_x']) & wide
        if self.worked:                                          # its own pits, heaps and turns: in the next round (loop) it kept away from its own berm
            # in the obstacle zone only beside a dig or dump point of the route: it drove into a crater half a metre from where it had dug (simulated 2026-12-31)
            q = np.column_stack(from_odom(self.goal_start, (dx + ox, dy + oy)))
            own = ~arena.in_open(c, q)
            for i in self.actions:
                own |= np.hypot(*(q - self.route[i][:2]).T) < 0.6
            for x, y in self.worked:
                body |= own & (np.hypot(dx + ox - x, dy + oy - y) < 0.6)
        self.cam_seen, self.cam_ring = p[~body & seen], p[~body & ~seen]
        return p[~body]

    def _camera_ok(self, now):
        """Last frame valid, a valid one within camera_stale_s, status and odometry fresh (GPT-6.3 review: no forward
        driving on invalid, stale or unplaceable vision)."""
        since = self.cam_since + (now - self.cam_t)              # the status itself may be a little old
        return (self.cam_state == 'ok' and self.cam_since >= 0.0 and since <= self.cfg['camera_stale_s']
                and now - self.cam_t < 1.0 and self.odom_pose is not None and now - self.odom_t < 0.5)

    def _stops_at(self, i):
        """Waypoint i is a full stop (hold or bucket action): no passing, blending or blend-speed braking there."""
        return self.route[i][2] > 0.0 or i in self.actions

    def _on_bucket_done(self, m):
        if self.bucket_state != 'running' or self.leg in self.actions and self.actions[self.leg][0] != m.data.split()[0]:       # the report of the one before
            return
        result = m.data.split()[-1]
        ok = result == 'OK'
        self.bucket_state = 'done' if ok or result == 'JUMP' else 'failed'      # JUMP: done without the lift, the route goes on (operator 2026-12-30)
        if ok:                                                   # two lines: ROS refuses another severity from the same one (10:56 on 1 January)
            self.get_logger().info(f'route: bucket {m.data}')
        else:
            self.get_logger().error(f'route: bucket {m.data}')

    def _leg(self):
        """Current leg (a, b) in the odometry frame: a = previous waypoint (the start for the first), b = where base_link has to stop. Where it turns
        before the bucket works that is beside the waypoint: the turn goes round pivot_x and carries base_link on to it (up to 37 cm, 2026-12-30)."""
        pts = [(0.0, 0.0)] + [w[:2] for w in self.route]
        a, b = to_odom(self.goal_start, pts[self.leg]), to_odom(self.goal_start, pts[self.leg + 1])
        if self.odom_pose is not None and self.actions.get(self.leg, (None, 0.0))[1]:
            h, th, p = self._facing(self.leg in self.other_way), self._rpose()[2], self.cfg['pivot_x']
            b = b[0] + p * (math.cos(h) - math.cos(th)), b[1] + p * (math.sin(h) - math.sin(th))
            if self.cfg['fence']:
                b = self._in_reach(b, th)
        return a, b

    def _in_reach(self, b, th):
        """b, or the nearest place its front can get to with heading th: fence_stop_m from the fence, stop_distance from the far wall. Aimed nearer than that it
        circled in front of the dump for minutes (simulated 2026-12-30)."""
        c, (x0, x1, y0, y1), (x, y) = self.cfg, arena.edge(self.cfg), from_odom(self.goal_start, b)
        u, v, f = math.cos(th - self.goal_start[2]), math.sin(th - self.goal_start[2]), c['fence_stop_m']
        keep = lambda to, along, stop: (c['front_x'] + stop) * max(to, 0.0) + (c['half_width'] + c['side_margin']) * abs(along) + 0.02
        return to_odom(self.goal_start, (min(max(x, x0 + keep(-u, v, f)), x1 - keep(u, v, c['stop_distance'])), min(max(y, y0 + keep(-v, u, f)), y1 - keep(v, u, f))))

    def _facing(self, other):
        """Which way it stands at this waypoint while the bucket works, odometry frame; other: the other way than given."""
        return self.goal_start[2] + self._given(self.leg) + math.radians(self.actions[self.leg][1]) + math.pi * other

    def _given(self, i):
        """The direction of leg i as given, not to where _make_room put its end, in the route's frame."""
        way = [(0.0, 0.0)] + [w[:2] for w in self.plan]
        return leg_heading(way[i], way[i + 1])

    def _heap(self):
        """Where the sand of this dump is to land, in the odometry frame."""
        h, d = self._facing(False), self.cfg['dump_behind_m'] or -self.cfg['back_x']
        return np.array(to_odom(self.goal_start, self.within[self.leg][:2])) - d * np.array((math.cos(h), math.sin(h)))

    def _past(self, rp):
        """So far the bucket points past the place of this dump, seen from the point it turns round (rad, at most 35 deg)."""
        d = np.array(rp[:2]) + self.cfg['pivot_x'] * np.array((math.cos(rp[2]), math.sin(rp[2]))) - self._heap()
        return max(min(wrap(math.atan2(d[1], d[0]) - rp[2]), 0.61), -0.61)

    def _shift(self, now, rp):
        """Turned for the dump, it drives the last centimetres ahead or back until the bucket is over the place (it stood 8 to 26 cm off, simulated 2026-12-30). Is it
        still doing that?"""
        c = self.cfg
        if not c['dump_behind_m'] or self.shifting is False:
            return False
        if self.shifting is None and self.tags is not None and not self.aimed:
            self.pub.publish(Twist())
            if self.tag_t < self.turned_t:
                if now - self.turned_t < 1.5:                     # it has just turned to the board: look first, that takes 0.2 to 1 s
                    return True
            elif 0 < math.radians(c['dump_aim_deg']) < abs(self._past(rp)):       # it stands beside its place, and can only go ahead and back: turned a little more the bucket points at it
                self.aimed, self.bucket_state = True, None
                return True
        way = float((self._heap() - rp[:2]) @ (math.cos(rp[2]), math.sin(rp[2]))) + c['dump_behind_m']         # so far it has to go, + ahead
        if self.shifting is None:
            free = way > 0.0 and heading_clear(self.bare_pts, c, 0.0, way + 0.05) and not self.cam_block or way < 0.0 and room_behind(self.bare_pts, c, 0.05 - way)
            self.shifting = (now, math.copysign(1.0, way)) if abs(way) > 0.06 and free else False
        if self.shifting and (way * self.shifting[1] < 0.06 or now - self.shifting[0] > 3.0):               # it rolls on for that much
            self.shifting = False
        cmd = Twist()
        if self.shifting:                                         # a start from sand needs a push: more and more until it goes
            cmd.linear.x = self.shifting[1] * (c['min_us'] + 20.0 + 40.0 * (now - self.shifting[0])) / US_PER_MPS
        self.pub.publish(cmd)
        return bool(self.shifting)

    def _aim(self):
        """The settings for arriving: where the bucket works, and at a waypoint that _make_room moved, it really goes there."""
        c = self.cfg
        return dict(c, goal_pass_m=0.2, goal_near_m=0.4) if self.leg in self.asked_for or c['fence'] and self.leg in self.actions else c

    def _committed(self):
        """F1: after an avoid turn, goal mode waits until the rover has driven goal_commit_m (raw yalio) into the gap the
        avoider chose (2026-12-22: goal turns undid avoid turns before any forward motion, 8-11 times in a row)."""
        if self.commit_xy is None or self.odom_pose is None:
            return False
        if math.hypot(self.odom_pose[0] - self.commit_xy[0], self.odom_pose[1] - self.commit_xy[1]) >= self.cfg['goal_commit_m']:
            self.commit_xy = None
            return False
        return True

    def _goal_turn(self, ang):
        """F3: goal turns ask goal_comp_deg less (mean measured overshoot +3.4 deg over 133 turns)."""
        if abs(ang) > math.radians(8.0):
            ang -= math.copysign(math.radians(self.cfg['goal_comp_deg']), ang)
        return float(ang)

    def _next_leg(self):
        self.commit_xy = None
        self.leg, self.goal_aligned, self.hold_until, self.arrived = self.leg + 1, False, None, False
        self.bucket_state, self.shifting, self.lacks, self.tries, self.again, self.aimed = None, None, {}, 0, 0, False
        self.correcting = self.waiting_still = False
        self.no_way, self.stay_since = False, None
        self._reset_stuck()

    def _goal_err(self):
        """Bearing of the current waypoint relative to the heading (rad, + left), or None outside a route leg."""
        if self.goal_start is None or self.odom_pose is None or self.arrived or self.goal_done:
            return None
        x, y, th = self._rpose()
        b = self._leg()[1]
        return wrap(math.atan2(b[1] - y, b[0] - x) - th)

    def _way(self, back=()):
        """route_plan: the turn that begins the quickest free way to the waypoint, round what is there for sure, the camera's map and, close by,
        all the lidar shows. None: no such way, or not on a route. back: it may back out that far first (self.back_out, m)."""
        e, self.back_out = self._goal_err(), 0.0
        if e is None or self.wm is None or not self.cfg['route_plan']:
            return None
        now, th = self._now(), self._rpose()[2]
        near = self.bare_pts[np.hypot(self.bare_pts[:, 0], self.bare_pts[:, 1]) < 1.2]
        if self.way_seen[0] <= now < self.way_seen[0] + 0.25 and self.way_seen[1] == self.leg and (not back or self.way_seen[3]):
            kept = None if self.way_seen[2] is None else wrap(self.way_seen[2] - th)
            if kept is None or heading_clear(near, self.cfg, kept, -9.0):      # 6 cm of driving do not change the plan, and it takes the Pi a while;
                return kept                                                    # something new in the turn does (-9: what lies ahead after it is not asked)
        known = np.vstack((self.wm.known(self.odom_pose, self.body), near, self.cam_seen))
        if self.cfg['fence']:                                    # beyond 1.2 m too: no way leads between the line and the glass
            known = np.vstack((known, arena.lines(arena.edge(self.cfg), (*from_odom(self.goal_start, self._rpose()), th - self.goal_start[2]), 3.0)))
        fresh = self.way_seen[1] == self.leg and now - self.way_seen[0] < 30.0
        if fresh and self.turned_at is not None and self.way_seen[2] is not None and abs(wrap(self.way_seen[2] - th)) < math.radians(1.5 * self.cfg['step_deg']):
            # the heading it has is favoured only for the first metre after a turn: "a bit further, then turn" won every time, 3 m the wrong way with
            # the goal 60 deg to the side (175202, 2026-12-27; simulated: 2 of 36 drives 28 m long instead of 16)
            fresh = math.dist(self.turned_at, self.odom_pose[:2]) < 1.0
        t0, lane = time.perf_counter(), self.trail.get(self.leg, ()) if self.lap > 1 else ()
        lane = (np.array([to_odom(self.goal_start, q) for q in lane]).reshape(-1, 2) - self._rpose()[:2]) @ arena.rot(th)
        way, stay, self.back_out = plan_grid(known, self._rpose(), self._leg()[1], self.cfg, self.way_seen[2] if fresh else None, back, self.cam_ring, lane)
        if back and self.dips and now > self.cross_t and (way is None or stay and self.leg in self.actions):
            # blocked, and backing out does not help: a crater crossed costs 20 points, standing here the run. False ones up to 1 m wide boxed it in
            # (43 marks in the runs of 2026-12-27; simulated on 9 x 5 m: 17 of 28 runs finished)
            self.cross_t = now + 12.0
            self.get_logger().info('route: the craters leave no way, driving across for 12 s')
        self.stay_since = (self.stay_since or now) if stay and goal_distance(self._rpose(), self._leg()[1]) <= self.cfg['goal_give_m'] else None
        stay = stay and self.cfg['goal_give_m'] > 0.0
        if stay and self.stay_first[0] != self.leg:
            self.stay_first = self.leg, now
        # further off too when the same comes out 8 s later: it circled a heap with the waypoint in it to the end of the run
        self.no_way = self.stay_since is not None and now - self.stay_since > 0.7 or stay and now - self.stay_first[1] > 8.0
        self.way_seen = now, self.leg, None if way is None else th + way, bool(back) and self.back_out == 0.0
        if time.perf_counter() - t0 > 0.12:                      # 0.02 on the laptop; not measured on the Pi yet
            self.get_logger().warn(f'route planner took {(time.perf_counter() - t0) * 1000:.0f} ms', throttle_duration_sec=5.0)
        return way

    def _inset(self):
        """Where a waypoint can stand with the fence on: it stops fence_stop_m short of the fence and stop_distance short of the far wall, so nearer than
        that it never gets there (it circled 20 to 60 cm short of the dump or the dig point for minutes: 5 of 48 simulated runs without a single round)."""
        c = self.cfg
        if not c['fence']:
            return arena.box(c, max(c['fence_m'], 0.3) + 0.35)
        x0, x1, y0, y1 = arena.edge(c, c['front_x'] + c['fence_stop_m'] + 0.05)
        return x0, x1 + c['fence_stop_m'] - c['stop_distance'], y0, y1

    def _reachable(self, route):
        """Where the rover goes for the waypoints. A dump is given by where the sand is to land (dump_behind_m): it stands that far before it. Those too near to
        the fence are moved inside."""
        route, d = list(route), self.cfg['dump_behind_m']
        for i, (act, turn) in self.actions.items():
            if act == 'DUMP' and d:
                h = self._given(i) + math.radians(turn)
                route[i] = route[i][0] + d * math.cos(h), route[i][1] + d * math.sin(h), route[i][2]
        if not self.cfg['fence']:
            return route
        out = []
        for i, w in enumerate(route):                            # only where the bucket works is it worth going that near
            x0, x1, y0, y1 = self._inset() if i in self.actions else arena.edge(self.cfg, self.cfg['front_x'] + self.cfg['stop_distance'] + 0.05)
            out.append(w if len(w) == 1 else (min(max(w[0], x0), x1), min(max(w[1], y0), y1), w[2]))
        return out

    def _make_room(self, rp):
        """A waypoint where it turns before the bucket works moves to the nearest place it can turn in, up to 60 cm off: a rock beside it blocked
        that turn, and a blocked turn ends the route (3 of 28 simulated ones)."""
        c, (act, deg) = self.cfg, self.actions.get(self.leg, (None, 0.0))
        if self.wm is None or self.bucket_state is not None or not deg:
            return
        b, pick = to_odom(self.goal_start, self.route[self.leg][:2]), act == 'EXCAVATE' and (c['dig_pick'] or c['dig_step_m'] > 0.0)
        if goal_distance(rp, b) > (2.5 if pick else 1.5):
            return
        need = math.hypot(max(c['front_x'] - c['pivot_x'], c['pivot_x'] - c['back_x']), c['half_width']) + c['body_margin']
        turn = np.array([[math.cos(rp[2]), math.sin(rp[2])], [-math.sin(rp[2]), math.cos(rp[2])]])
        pts = np.vstack((self.wm.known(self.odom_pose, self.body), self.bare_pts[np.hypot(*self.bare_pts.T) < 1.2], self.cam_seen)) @ turn + rp[:2]      # as in _way
        if c['fence'] and len(pts):                              # the fence itself is no reason to move: there are fence_m more behind it. Moved for it, the
            x0, x1, y0, y1 = arena.edge(c, 0.07)   # waypoint had to be met within 20 cm with the fence in the way: 8 min in front of the dump
            x, y = np.array([from_odom(self.goal_start, q) for q in pts]).T
            pts = pts[(x > x0) & (x < x1) & (y > y0) & (y < y1)]
        if pick:
            self._pick_dig(b, pts, need)
            return
        h = self._facing(False)                                  # it turns round pivot_x, not round base_link
        room = lambda q: np.hypot(*(pts - q - (c['pivot_x'] * math.cos(h), c['pivot_x'] * math.sin(h))).T).min(initial=9.0)
        if room(b) >= need - 0.05:
            return
        first = to_odom(self.goal_start, self.within[self.leg][:2])                 # as given: board_fix may have moved the start since
        self.asked_for.add(self.leg)
        spots = [(first[0] + r * math.cos(a), first[1] + r * math.sin(a)) for r in (0.0, 0.15, 0.3, 0.45, 0.6) for a in np.radians(np.arange(0, 360, 30))]
        best = min(spots, key=lambda q: math.dist(q, first) + 5.0 * max(need - room(q), 0.0))
        if math.dist(best, b) > 0.1:
            self.route[self.leg] = (*from_odom(self.goal_start, best), self.route[self.leg][2])
            self.get_logger().info(f'route: no room to turn at waypoint {self.leg + 1}, {math.dist(best, first):.2f} m beside it instead')

    def _pick_dig(self, b, pts, need):
        """dig_pick: if there is no room to turn at b, or for the dig_back_m it backs up while digging, the nearest place in the excavation zone (the last
        1.5 m) that has both, facing as given or the other way. dig_step_m: each pit at least that far from those it dug before, standing on none of them."""
        c, want = self.cfg, self.within[self.leg][:2]
        x0, x1, y0, y1 = arena.box(c, max(c['fence_m'], 0.3))
        p, begin = np.array([from_odom(self.goal_start, q) for q in pts]).reshape(-1, 2), self.route[self.leg - 1][:2] if self.leg else (0.0, 0.0)

        def lack(q, other):                                      # m of room that are missing
            h = self._facing(other) - self.goal_start[2]
            u, d = np.array((math.cos(h), math.sin(h))), p - q
            end = q - (c['dig_back_m'] - c['back_x']) * u
            behind, side = -d @ u, np.abs(d @ (-u[1], u[0]))
            lane = side[(behind > 0.0) & (behind < c['dig_back_m'] - c['back_x'])].min(initial=9.0)
            out = max(x0 - end[0], end[0] - x1, y0 - end[1], end[1] - y1, 0.0)
            room = np.hypot(*(d - c['pivot_x'] * u).T).min(initial=9.0)              # it turns round pivot_x, not round base_link
            pit, stand = [min((math.dist(k, w) for w in self.dug), default=9.0) for k in (self._pit(q, h), q + c['pivot_x'] * u)]
            way = np.subtract(q, begin) / (math.dist(q, begin) or 1.0)
            ahead = (d @ way)[np.abs(d @ (-way[1], way[0])) < c['half_width'] + c['side_margin']]
            stops = c['front_x'] + c['stop_distance'] - ahead[ahead > 0.0].min(initial=9.0)         # so far short of what stands behind the place it stops
            return (max(need - room, 0.0) + max(c['half_width'] + 0.05 - lane, 0.0) + out + max(c['dig_step_m'] - pit, 0.0) + max(need - stand, 0.0)
                    + max(stops, 0.0))
        here, now_other = from_odom(self.goal_start, b), self.leg in self.other_way
        if lack(here, now_other) < (0.12 if self.leg in self.asked_for else 0.05):         # once moved it stays, unless something new is there
            return
        _, far, low, high = self._inset()
        far = min(far, c['arena_long'] - c['arena_back'] - 0.8)
        spots = [(want, False), (here, now_other)] + [((x, y), o) for x in (far - 0.2, far - 0.1, far) for y in np.arange(low, high + 0.01, 0.15) for o in (False, True)]
        turned = 3.0 if self.dug else 0.3                        # a step further stays on the side it began on
        key = lambda s: (round(float(s[0][0]), 2), round(float(s[0][1]), 2), s[1])
        self.lacks = {key(s): max(lack(*s), self.lacks.get(key(s), 0.0)) for s in spots}          # marks come and go: a place it left stays left
        best = min(spots, key=lambda s: math.dist(s[0], want) + turned * s[1] + 20.0 * self.lacks[key(s)])
        if self.leg in self.asked_for and self.lacks[key(best)] > 0.5 * lack(here, now_other):
            return                                               # hardly better: with no free place it changed between two every half second
        if math.dist(best[0], here) > 0.1 or best[1] != now_other:
            self.asked_for.add(self.leg)
            self.route[self.leg] = (float(best[0][0]), float(best[0][1]), self.route[self.leg][2])
            (self.other_way.add if best[1] else self.other_way.discard)(self.leg)
            why = 'no room to dig there, ' if not self.dug else ''
            self.get_logger().info(f'route: {why}digging at ({best[0][0]:.2f}, {best[0][1]:+.2f}) {"instead" if why else "this time"}' + (', facing the other way' if best[1] else ''))

    def _pit(self, q, h):
        """The middle of the pit it digs from q facing h: the bucket goes down behind it and is dragged on 0.3 to 0.5 m (2026-12-30)."""
        s = 0.3 - self.cfg['back_x']
        return q[0] - s * math.cos(h), q[1] - s * math.sin(h)

    def _blend_cmd(self, sign):
        cmd = Twist()
        cmd.linear.x = self.cfg['blend_v'] / self.cfg['mps_per_us'] / US_PER_MPS   # real m/s -> planner units
        cmd.angular.z = sign * self.cfg['blend_w']
        self.pub.publish(cmd)
        self.last_v = cmd.linear.x

    def _on_odom(self, m):
        if self.odom_pose is None:
            self.odom_first_t = self._now()
        self.odom_t, old = self._now(), self.odom_pose
        q = m.pose.pose.orientation
        self.odom_pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                          math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
        if self.cfg['measured_pose'] and not m.pose.covariance[0]:       # guessed steps (gyro_odom: nothing fits) say nothing about being stuck
            if old is not None:
                h = self.odom_pose[2]
                self.gone += (self.odom_pose[0] - old[0]) * math.cos(h) + (self.odom_pose[1] - old[1]) * math.sin(h)
            self.track.append((self.odom_t, self.gone))
        if self.goal_start is not None and not self.arrived \
                and np.hypot(*(self.holes - self.odom_pose[:2]).T).min(initial=9.0) > 0.35:       # over a crater on the map it is no free way, and no track of its own
            if self.cfg['first_way'] and self.lap == 1:
                add_crumb(self.trail.setdefault(self.leg, []), from_odom(self.goal_start, self.odom_pose))
            if self.cfg['known_speed'] > 0.0:
                add_crumb(self.been.setdefault((self.lap, self.leg), []), from_odom(self.goal_start, self.odom_pose))
        if self.crumbs is not None and self.goal_start is not None and self.route[-1] == ('back',):
            add_crumb(self.crumbs, self.odom_pose[:2])   # the way out, until 'back' is expanded
        if self.cfg['keep_state'] and self.goal_start is not None and self.odom_t - self.kept_t > 0.5:
            self._keep(self.odom_t)

    def _measured_travel(self, now):
        """Metres really driven in the last motion_window_s (gyro_odom), or None when that is not known: measured_pose off,
        position stale or mostly guessed, or less than a full window since the last turn / stop (_reset_stuck). Along the heading only: standing
        under power (173944, 1.6 s at 181-200 us) the position crept 5 cm sideways per window and hid the stall."""
        w = self.cfg['motion_window_s']
        while self.track and now - self.track[0][0] > w + 0.3:
            self.track.popleft()
        if len(self.track) < 4 or now - self.track[-1][0] > 0.5 or self.track[-1][0] - self.track[0][0] < w:
            return None
        return float(abs(self.track[-1][1] - self.track[0][1]))

    def _now(self):
        """s. Not the Pi's clock: that jumps by hours when it gets the time from the network, perhaps in the middle of a run."""
        return self.began + time.monotonic()

    def _reset_stuck(self):
        """A turn started or ended, or escape mode began or ended: the 'not moving while driving' checks start
        fresh. Without this the hold timer kept the time from before a pivot (a pivot does not change the position),
        so a correct 85 deg turn was followed straight away by a false escape (runs 2026-12-19, agy item 1)."""
        self.history.clear()
        self.track.clear()
        if self.esc is not None:
            self.esc.not_driving()
        if self.planner is not None:
            self.planner.boost_steps, self.planner.stuck_since, self.planner.give_up_until = 0, None, None

    def _on_yaw(self, m):
        t, y = self._now(), float(m.data)
        if self.yaw:
            y = self.yaw[-1][1] + (y - self.yaw[-1][1] + math.pi) % (2 * math.pi) - math.pi   # unwrap
        self.yaw = (self.yaw + [(t, y)])[-5:]

    def _on_pulses(self, m):
        if len(m.data) == 2:
            r_off, l_off = 1500 - m.data[0], 1500 - m.data[1]      # forward = below 1500 on this ESC
            fwd = (r_off + l_off) / 2 if r_off * l_off > 0 else 0.0   # opposite sides = pivot: no travel
            if abs(fwd) < self.cfg['move_min_us']:
                fwd = 0.0             # too small to turn the wheels (run 00:35: 46-74 us offsets, rover stood still)
            now = self._now()
            self.real_speed, self.real_speed_t = fwd * self.cfg['mps_per_us'], now
            if max(abs(r_off), abs(l_off)) < self.cfg['move_min_us']:
                self.still_since = self.still_since or now
            else:
                self.still_since = None

    def _still(self, now):
        """Wheels stopped for turn_still_s (research item 1: a turn started from cruise speed coasted ~34 cm forward,
        run 03:22). No pulse reports at all (drive:=gpio) counts as still."""
        if now - self.real_speed_t > 0.5:
            return True
        return self.still_since is not None and now - self.still_since >= self.cfg['turn_still_s']

    def _rpose(self):
        """Pose for the route: yalio's, corrected by the start-scan snap once it has been made (research item 4)."""
        return snap.apply(self.pose_fix, self.odom_pose) if self.pose_fix is not None else self.odom_pose

    def _on_turn_done(self, m):
        if len(m.data) == 3:
            self.get_logger().info(f'turn done: asked {m.data[0] * 57.3:+.0f} deg, turned {m.data[1] * 57.3:+.0f} deg'
                                   + ('' if m.data[2] else ' (not completed)'))
        if self.avoid_turn_pending and self.route and self.odom_pose is not None and len(m.data) == 3 and m.data[2]:
            self.commit_xy = tuple(self.odom_pose[:2])   # F1: commit starts where the avoid turn ended
        now, asked = self._now(), self.turn_pending_since
        self.avoid_turn_pending = False
        self.turn_pending_since = None
        self.turned_at, self.turned_t = None if self.odom_pose is None else tuple(self.odom_pose[:2]), now
        self._reset_stuck()
        # the STM32 gives a turn up after 1.5 s + 1 s per 17 deg; one that ends earlier was called off (the operator took over)
        given_up = len(m.data) == 3 and not m.data[2] and asked is not None and now - asked > 1.4 + abs(m.data[0]) / 0.3 and self.stm_mode == 'A'
        if self.bucket_state == 'turned' and self.cfg['bump_keep_s'] > 0.0 and len(m.data) == 3 and not m.data[2]:
            self.bucket_state = 'blocked' if given_up else 'failed'      # the turn before EXCAVATE / DUMP. A blocked one ended the route: 4 of 28 simulated
            return
        if given_up and abs(m.data[0]) - m.data[1] * math.copysign(1.0, m.data[0]) > math.radians(5) \
                and self.cfg['bump_keep_s'] > 0.0 and self.esc is not None and self.yaw:
            # asked for again and again otherwise, up to the end of the run in bench/arena_sim.py
            self.get_logger().info('turn blocked: trying another way')
            yaw = self.yaw[-1][1]
            self._bump(now, yaw, turn=m.data[0])
            if self.esc.active:
                self.esc.moves = []
            else:
                self.esc.enter(now, yaw, tuple(self.pose))

    def _on_tags(self, m):
        """From camera_hazards: where the rover was when the picture was taken (odometry frame), then number, m ahead and m left of each tag in it."""
        if self.goal_start is None or self.stm_mode != 'A':
            return
        now, seen = self._now(), np.reshape(m.data[3:], (-1, 3))
        new = self.tags.look(now, self.goal_start, m.data[:3], [(int(n), x, y) for n, x, y in seen])
        if new is None:
            return
        self.tag_t = now                                          # one it believes
        self.get_logger().info(f"tags: {', '.join(f'{n:.0f} at {math.hypot(x, y):.1f} m' for n, x, y in seen)}: start moved by {math.dist(new[:2], self.goal_start[:2]) * 100:.0f} cm, "
                               f'{math.degrees(wrap(new[2] - self.goal_start[2])):+.1f} deg', throttle_duration_sec=2.0)
        self.goal_start = new
        if self.boards is not None and self.boards.x is not None:
            self.boards.x[0] = new[2]                             # or the lidar's own filter turns it back with the next scan

    def _on_cm(self, m):
        if m.action_type != 0:
            self.cm_active_until = self._now() + 0.5

    def _yaw_now(self, now):
        """(yaw, yaw_rate) from the STM32, or (None, 0) if it is stale or missing (drive:=gpio)."""
        if len(self.yaw) < 2 or now - self.yaw[-1][0] > self.cfg['yaw_timeout_s']:
            return None, 0.0
        (t0, y0), (t1, y1) = self.yaw[-2], self.yaw[-1]
        return y1, (y1 - y0) / max(t1 - t0, 1e-3)

    def _bump(self, now, yaw, v=0.0, turn=0.0):
        """It pushed (v) or tried to turn on the spot (turn) and did not move: something the scan plane passes over, or sand too soft. As good as
        a wall, and remembered for bump_keep_s: a route otherwise turns straight back to it (2 min against the same rock in bench/arena_sim.py)."""
        c = self.cfg
        front, back, side = c['front_x'] + 0.08, c['back_x'] - 0.08, c['half_width']
        if turn:                    # the front corner swings out on the side it turns to, the rear one on the other: which of them is not known
            side = math.copysign(side + 0.08, turn)
            pts = np.array([(x, side) for x in np.linspace(0.1, front, 7)] + [(x, -side) for x in np.linspace(back, -0.33, 7)])
        else:
            pts = np.array([(front if v > 0.0 else back, y) for y in np.linspace(-side, side, 11)])
        self.grid.mark((self.pose[0], self.pose[1], yaw), pts)
        if self.wm is not None and self.odom_pose is not None and now - self.odom_t < 0.5 and c['bump_keep_s'] > 0.0:
            self.wm.bump(now, self.odom_pose, pts, c['bump_keep_s'])

    def _round(self, rp):
        """What a turn on the spot must not touch: the things it knows, those behind the fence line too (the boards), and the glass itself, not the fence, which stands fence_m before it."""
        q = *from_odom(self.goal_start, rp), rp[2] - self.goal_start[2]
        return np.vstack((self.real_pts, self.cam_seen, arena.lines(arena.box(self.cfg, 0.02), q, 0.8), self.wm.known(self.odom_pose, self.body) if self.wm is not None else np.zeros((0, 2))))

    def _turn_round(self, rp):
        """Shut in between things and the fence: the turn (rad) towards the waypoint, or up to 60 deg beside it, that keeps 5 cm to the glass; None: there is none.
        It went back and forth in such a strip for 7 min (simulated 2026-12-30)."""
        err = self._goal_err()
        if not self.cfg['fence'] or rp is None or err is None:
            return None
        (x, y), e = from_odom(self.goal_start, rp), arena.edge(self.cfg)
        if min(x - e[0], y - e[2], e[3] - y) > 0.6:
            return None
        ang = bucket_turn(self._round(rp), dict(self.cfg, body_margin=0.03), err, 0.0, 0.4)
        return ang if ang is not None and abs(ang) > math.radians(35.0) else None

    def _escape(self, now, yaw):
        """Escape mode: one planned move at a time (turn-by-angle on the STM32, or a timed drive / reverse that the
        STM32 holds straight or on the planned yaw rate), re-planned from the updated grid after each. True while
        escape mode owns the motors."""
        e, c = self.esc, self.cfg
        if not e.active:
            return False
        if self.stm_mode != 'A':
            e.active = False                          # left AUTO: start fresh next time
            self._reset_stuck()
            return False
        if self.turn_pending_since is not None and now - self.turn_pending_since < c['turn_wait_s']:
            self.pub.publish(Twist())
            return True
        if self.turn_pending_since is not None:
            self.turn_pending_since = None            # no report: plan again
            self._reset_stuck()
        if self.move is not None:
            (sx, sy), dist, give_up, v, w = self.move
            gone = self._measured_travel(now) if c['push_first'] and now >= self.cm_active_until and not (self.cam_block and v > 0.0) else None
            if gone is not None and gone < c['stuck_travel_m']:      # soft sand: 62 s on the same move in bench/arena_sim.py
                self.track.clear()                                   # the next look is a full window later
                push = (c['min_us'] + c['stuck_step_us']) / US_PER_MPS
                if abs(v) < push:
                    self.get_logger().info('escape: not moving, pushing once')
                    v = math.copysign(push, v)
                    self.move = ((sx, sy), dist, give_up, v, w)
                else:                                                # not even so: as good as a wall, plan another way
                    self.get_logger().info('escape: stuck there, trying another way')
                    self._bump(now, yaw, v)
                    e.moves, give_up = [], now
                    if v > 0.0:
                        e.tabu.mark(now, yaw, tuple(self.pose))
            # ends by distance (real pulses), so the collision monitor slowing it near something only takes longer
            end = 0.95 * dist if v > 0.0 else max(0.5 * dist, dist - 0.08)       # it rolls on 8 cm backwards (30 back-outs of 2026-12-30)
            if math.hypot(self.pose[0] - sx, self.pose[1] - sy) < end and now < give_up:
                cmd = Twist()
                if not (self.cam_block and v > 0.0):         # no forward leg while the camera is not ok
                    cmd.linear.x, cmd.angular.z = v, w
                self.pub.publish(cmd)
                return True
            self.move = None
            self._reset_stuck()
        act = e.next_action(now, self.grid, (self.pose[0], self.pose[1], yaw))
        self.get_logger().info('escape: ' + ' '.join(f'{x:+.2f}' if isinstance(x, float) else str(x) for x in act))
        if act[0] == 'exit':
            if self.wm is not None and e.cooldown_until > now + 9.0:  # it has just given up: perhaps shut in by its own bumps
                self.wm.unbump()
            if c['open_ground'] and self.route and self.odom_pose is not None:
                self.commit_xy = tuple(self.odom_pose[:2])           # F1 after an escape turn too: the goal turn undid it at once
            self.turning = 0
            self._reset_stuck()
            return False
        if act[0] == 'wait':                          # nothing fits yet: hold still, plan again on the next scan
            self.pub.publish(Twist())
            return True
        if act[0] == 'turn':
            self.turn_pub.publish(Float32(data=float(act[1])))
            self.turn_pending_since = now
            self._reset_stuck()
            self.pub.publish(Twist())
            return True
        real = c['escape_speed'] * c['real_speed_scale']             # m/s the rover actually does
        dur = act[1] / real
        sign = 1.0 if act[0] == 'drive' else -1.0
        w = act[2] / dur if act[0] == 'reverse' else 0.0
        self.move = (tuple(self.pose), act[1], now + 3 * dur + 0.5, sign * c['escape_speed'], w)
        cmd = Twist()
        if not (self.cam_block and sign > 0.0):
            cmd.linear.x, cmd.angular.z = self.move[3], self.move[4]
        self.pub.publish(cmd)
        return True

    def _sequence(self, now):
        """seq_m mode: True while it owns the rover (distance driven: stop, EXCAVATE, DUMP, both again and again with loop, else stay stopped)."""
        dt = 0.0 if self.seq_t is None else min(now - self.seq_t, 0.5)
        self.seq_t = now
        if self.seq_i is None:
            # shortcut: metres from the pulses (floor calibration), so slip on sand counts as driven; wheel encoders fix it
            if self.stm_mode == 'A' and now - self.real_speed_t < 0.5:
                self.seq_d += self.real_speed * dt           # escape reverses count back
            if self.seq_d + 0.01 < self.cfg['seq_m']:         # 0.01 = the bucket only, no driving before it
                return False
            self.seq_i = 0
            self.get_logger().info(f'sequence: {self.seq_d:.1f} m driven, stopping')
        self.pub.publish(Twist())
        self.last_v = 0.0
        steps = ('EXCAVATE', 'DUMP')
        if self.bucket_state == 'failed' or (self.bucket_state == 'running' and now - self.bucket_t > self.cfg['bucket_wait_s']):
            self.get_logger().error(f'sequence: {steps[self.seq_i]} did not finish, staying stopped')
            self.seq_i, self.bucket_state = len(steps), None
        elif self.bucket_state == 'done':
            self.seq_i, self.bucket_state = self.seq_i + 1, None
            if self.seq_i == len(steps):
                self.seq_i = 0 if self.cfg['loop'] else self.seq_i
                self.get_logger().info('sequence: again' if self.cfg['loop'] else 'sequence: finished')
        if self.seq_i < len(steps) and self.bucket_state is None and self.stm_mode == 'A' and self._still(now):
            self.bucket_state, self.bucket_t = 'running', now
            self.bucket_pub.publish(String(data=steps[self.seq_i]))
            self.get_logger().info(f'sequence: {steps[self.seq_i]}')
        return True

    def _scan(self, m):
        if self.cfg['seq_m'] > 0.0 and self._sequence(self._now()):
            return
        if self.route:
            if self.goal_done:
                self.pub.publish(Twist())                # goal reached: stay stopped
                self.last_v = 0.0
                return
            if self.goal_start is None:
                if self.stm_mode != 'A' or self.odom_pose is None:
                    # hold still until the start pose is known (run 02:08: it drove 0.51 m before the first yalio pose
                    # reached this node, so the goal was set from there)
                    self.pub.publish(Twist())
                    self.last_v = 0.0
                    return
                self.goal_start, self.start_t = self.odom_pose, self._now()         # where AUTO started: waypoints are given in this frame
                if self.tags is not None:
                    self.tags.begin(self.start_t, self.goal_start)
                self.get_logger().info(f"route from ({self.goal_start[0]:.2f}, {self.goal_start[1]:.2f}) heading "
                                       f"{math.degrees(self.goal_start[2]):+.0f} deg: " +
                                       ' -> '.join('back the way it came' if w == ('back',) else
                                                   f'({w[0]:g}, {w[1]:g})' + (f' hold {w[2]:g} s' if w[2] else '')
                                                   + (f' turn {self.actions[i][1]:+g} deg, {self.actions[i][0]}'
                                                      if i in self.actions else '')
                                                   for i, w in enumerate(self.route)))
                if self.crumbs is not None:
                    self.crumbs.append(tuple(self.goal_start[:2]))
            if self.cfg['measured_pose'] and self._now() - self.odom_t > self.cfg['odom_stale_s']:
                # gyro_odom went silent (scans that fit nothing, or a gyro fault): never drive a route blind
                self.get_logger().warn(f'route: no position for {self._now() - self.odom_t:.1f} s, standing still',
                                       throttle_duration_sec=2.0)
                self.pub.publish(Twist())
                self.last_v = 0.0
                return
        try:   # at the scan's own time (static TF, but the right habit: research item 1)
            t = self.tf.lookup_transform('base_link', m.header.frame_id, Time.from_msg(m.header.stamp)).transform
        except Exception:
            try:
                t = self.tf.lookup_transform('base_link', m.header.frame_id, Time()).transform
            except Exception:
                return
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        lx, ly = t.translation.x, t.translation.y
        r = np.asarray(m.ranges, np.float32)
        a = m.angle_min + np.arange(len(r)) * m.angle_increment + yaw
        real, blind, line = r, not (np.isfinite(r) & (r > m.range_min)).any(), np.zeros(len(r), bool)              # line: this beam ends at the fence, not at a thing
        if self.goal_start is not None and self.odom_pose is not None:
            if self.boards is not None:
                self.goal_start = self.boards.drifted(self._now(), self.goal_start, self.odom_pose)
                k = np.isfinite(r) & (r > 0.3) & (r < 8.0)
                new = self.boards.look(self._now(), self.goal_start, self.odom_pose, np.column_stack((lx + r[k] * np.cos(a[k]), ly + r[k] * np.sin(a[k]))))
                if new is not None:
                    self.get_logger().info(f'boards: start moved by {math.dist(new[:2], self.goal_start[:2]) * 100:.0f} cm, {math.degrees(wrap(new[2] - self.goal_start[2])):+.1f} deg',
                                           throttle_duration_sec=5.0)
                    self.goal_start = new
            if self.cfg['fence']:
                x, y, h = *from_odom(self.goal_start, self.odom_pose), self.odom_pose[2] - self.goal_start[2]
                e, x, y = arena.edge(self.cfg), x + lx * math.cos(h) - ly * math.sin(h), y + lx * math.sin(h) + ly * math.cos(h)
                d = arena.fence(e, x, y, a + h)
                with np.errstate(invalid='ignore'):              # it is a line on the map, not a thing: straight ahead the bumper may come to fence_stop_m
                    u = x + d * np.cos(a + h)                    # but not along it: heading less than 20 deg into it, its side got to the glass and it could not turn away
                    into = np.where((u < e[0] + 0.01) | (u > e[1] - 0.01), abs(math.cos(h)), abs(math.sin(h))) > 0.35
                    on = into & (np.cos(a) > 0.0) & (np.abs(ly + d * np.sin(a)) < self.cfg['half_width'] + self.cfg['side_margin']) & (u < e[1] - 0.01)
                d = np.where(on, d + self.cfg['stop_distance'] - self.cfg['fence_stop_m'], d)              # not at the far wall: that is the glass itself
                line = (d < m.range_max) & ~(r <= d)
                r = np.where(line, d, r).astype(np.float32)
        ok, whole = (np.isfinite(q) & (q > m.range_min) & (q < self.cfg['max_range']) for q in (r, real))
        pts, self.real_pts = (np.column_stack((lx + q[k] * np.cos(a[k]), ly + q[k] * np.sin(a[k]))) for q, k in ((r, ok), (real, whole)))
        c = self.cfg
        now = self._now()
        if c['push_first'] and self.stm_mode not in (None, 'A'):
            self._reset_stuck()                          # the operator has it: standing now is no reason to push when AUTO starts,
            self.move = self.turn_pending_since = self.blend = None   # and what was interrupted is not finished then
        if c['measured_pose'] and blind:
            # covered or broken; or open sun, where nothing may come back for good (at dusk never under 9 beams, 15 runs): with a working camera it
            # goes on, at camera_max_speed, by what the camera and the memory know (operator 2026-12-24)
            if not c['use_camera'] or not self._camera_ok(now):
                self.get_logger().error('the lidar sees nothing at all: standing still', throttle_duration_sec=2.0)
                self._reset_stuck()
                self.pub.publish(Twist())
                self.last_v = 0.0
                return
            self.get_logger().warn('the lidar sees nothing at all: slowly on with the camera alone', throttle_duration_sec=2.0)
        yaw, yaw_rate = self._yaw_now(now)
        speed = self.real_speed if now - self.real_speed_t < 0.5 else max(self.last_v, 0.0) * c['real_speed_scale']
        if c['age_correct']:
            scan_t = m.scan_time if 0.05 < m.scan_time < 0.15 else 1 / 13.4   # sllidar's first scans report garbage
            age = min(max(now - (Time.from_msg(m.header.stamp).nanoseconds * 1e-9 + scan_t / 2), 0.0), 0.5)
            pts, self.real_pts = (age_correct(q, yaw_rate, speed, age) for q in (pts, self.real_pts))
        cam = self.cam_now = self._camera_points(now) if c['use_camera'] else np.zeros((0, 2))
        all_pts = np.vstack((pts, cam)) if len(cam) else pts     # every branch below plans with these; pts = lidar only
        self.bare_pts = np.vstack((pts, self.cam_seen)) if len(cam) else pts       # the same without the ring round the camera's things
        rp = self._rpose() if self.goal_start is not None and self.odom_pose is not None else None
        if rp is not None and self.no_way and not self.arrived and self.leg not in self.actions:     # something stands on it (a mound: 2 min in front of it)
            self.get_logger().info(f'route: no way to waypoint {self.leg + 1}: {goal_distance(rp, self._leg()[1]):.1f} m from it is near enough')
            self.arrived = True
        if rp is not None and not self.arrived:
            self._make_room(rp)
        if rp is not None and (self.arrived or at_goal(rp, *self._leg(), self._aim())):
            # arrival first, before avoidance and escape (zane_drive/goal.py, run 01:56); latched until the next leg
            # (run 03:18). Then: corners up to corner_pass_deg are passed without stopping; else stop fully, hold if
            # asked, turn to face the next leg (the last: the start heading) if the pivot touches nothing, go on.
            self.arrived = True
            if self.turn_pending_since is not None and now - self.turn_pending_since < c['turn_wait_s']:
                self.pub.publish(Twist())
                self.last_v = 0.0
                return                                   # a turn (the align, or one already running) is not done yet
            if self.turn_pending_since is not None and self.bucket_state == 'turned' and c['bump_keep_s'] > 0.0:
                self.bucket_state = 'failed'             # no report of the turn before EXCAVATE / DUMP: which way it faces is not known
            if self.leg + 1 < len(self.route) and self.route[self.leg + 1] == ('back',):
                # expand 'back': the driven path, reversed, simplified to its corners, in the start frame
                path = simplify_path(list(reversed(self.crumbs + [tuple(self.odom_pose[:2])])), c['back_tol'])
                ways = [from_odom(self.goal_start, q) for q in path[1:-1]] + [(0.0, 0.0)]
                self.route[self.leg + 1:] = [(x, y, 0.0) for x, y in ways]
                self.crumbs = None
                self.get_logger().info('route: back the way it came via ' +
                                       ' -> '.join(f'({x:.2f}, {y:+.2f})' for x, y in ways))
            last = self.leg == len(self.route) - 1
            la, lb = self._leg()
            hold = self.route[self.leg][2]
            if last:
                target, what = self.goal_start[2], 'the start heading'
            else:
                nxt = to_odom(self.goal_start, self.route[self.leg + 1][:2])
                target, what = leg_heading(lb, nxt), 'the next leg'
                if not self._stops_at(self.leg) and corner_kind(la, lb, nxt, c)[0] == 'pass':
                    self.get_logger().info(f'route: passing waypoint {self.leg + 1} '
                                           f'({math.degrees(wrap(target - rp[2])):+.0f} deg, no stop)')
                    self._next_leg()
                    return
            self.pub.publish(Twist())
            self.last_v = 0.0
            act, turn_deg = self.actions.get(self.leg, (None, 0.0))
            if act is not None and self.bucket_state != 'done':
                if self.bucket_state == 'failed' or (self.bucket_state == 'running' and now - self.bucket_t > c['bucket_wait_s']):
                    self.tries += 1                      # it ended the route: a round without sand costs less than all the rounds after it
                    self.bucket_state, self.shifting = None if self.tries < 2 else 'done', None
                    self.get_logger().error(f'route: {act} did not finish at waypoint {self.leg + 1}: ' + ('once more' if self.tries < 2 else 'on without it'))
                    return
                if self.bucket_state is None and turn_deg:
                    if self.stm_mode != 'A' or not self._still(now):
                        return                           # stop fully before turning (research item 1)
                    self.bucket_state = 'done' if act == 'TURN' else 'turned'
                    want = math.radians(turn_deg) + math.pi * (self.leg in self.other_way) + wrap(self.goal_start[2] + self._given(self.leg) - rp[2])
                    want = self._past(rp) if self.aimed else want
                    known = self._round(rp) if act == 'DUMP' and c['fence'] else self.bare_pts if self.wm is None else np.vstack((self.wm.known(self.odom_pose, self.body), self.bare_pts))
                    # digging backs up: that much free behind it if there is a turn for that, else a good half. Dumping: rather with less room as it swings
                    # round than crooked, beside the fence 40 % were 20 to 60 deg off and the sand 30 cm (simulated 2026-12-30)
                    ang = next((a for most in ((15.0, 60.0) if act == 'DUMP' else (60.0,)) for back in ((c['dig_back_m'], 0.6 * c['dig_back_m']) if act == 'EXCAVATE' else (0.0,))
                                for margin in (c['body_margin'], 0.03) if (a := bucket_turn(known, dict(c, body_margin=margin), want, back, 0.4 * (act == 'DUMP'), most)) is not None), None)
                    if ang is None and act == 'DUMP' and c['fence']:
                        self.bucket_state = 'blocked'    # any turn would touch the glass or a thing; the way it stands the sand lands in the zone too
                        return
                    if ang is None:
                        self.get_logger().warn(f'route: no free turn for {act} at waypoint {self.leg + 1}, turning all the same')
                        ang = wrap(want)
                    turn_deg = math.degrees(ang)
                    if abs(turn_deg) < c['goal_align_deg']:
                        self.turn_pending_since = None
                        return                           # it faces that way already
                    self.turn_pub.publish(Float32(data=ang))
                    self.turn_pending_since = now
                    self.get_logger().info(f'route: at waypoint {self.leg + 1}, turning {turn_deg:+g} deg' + ('' if act == 'TURN' else f' before {act}'))
                    return
                if self.bucket_state == 'blocked':       # it works the way it faces now, where there is room behind it; else on without it
                    fits = act == 'DUMP' or room_behind(self.bare_pts, c, 0.6 * c['dig_back_m'])
                    self.bucket_state = 'turned' if fits else 'done'
                    self.get_logger().warn(f'route: turn blocked at waypoint {self.leg + 1}, {act} ' + ('the way it stands' if fits else 'left out'))
                if self.bucket_state in (None, 'turned'):
                    if self.stm_mode != 'A' or act == 'DUMP' and self._shift(now, rp) or not self._still(now):
                        return                           # stand still first: the routine drives on its own
                    self.bucket_state, self.bucket_t = 'running', now
                    self.worked.append((rp[0] + c['pivot_x'] * math.cos(rp[2]), rp[1] + c['pivot_x'] * math.sin(rp[2])))         # where it turned
                    self.bucket_pub.publish(String(data=act))
                    self.get_logger().info(f'route: at waypoint {self.leg + 1}, {act}')
                    if act == 'EXCAVATE' and c['dig_step_m'] > 0.0:
                        self.dug.append(self._pit(from_odom(self.goal_start, rp), rp[2] - self.goal_start[2]))
                bucket = rp[0] - 0.55 * math.cos(rp[2]), rp[1] - 0.55 * math.sin(rp[2])
                if not self.worked or math.dist(bucket, self.worked[-1]) > 0.3:
                    self.worked.append(bucket)
                return                                   # running: the STM32 owns the drive until /bucket_done
            if hold > 0.0 and self.hold_until is None:
                self.hold_until = now + hold
                self.get_logger().info(f'route: at waypoint {self.leg + 1}, holding {hold:g} s')
            if self.hold_until is not None and now < self.hold_until:
                return
            e = wrap(target - rp[2])
            if not self.goal_aligned and abs(e) > math.radians(c['goal_align_deg']) and self.stm_mode == 'A' and (last or not c['route_plan']) \
                    and heading_clear(all_pts, c, e, 0.0):
                if not self._still(now):
                    return                               # stop fully before turning (research item 1)
                self.goal_aligned = True
                self.turn_pub.publish(Float32(data=float(e)))
                self.turn_pending_since = now
                self.get_logger().info(f'route: at waypoint {self.leg + 1}, turning {math.degrees(e):+.0f} deg to {what}')
                return
            x, y, th = rp
            sx, sy, sth = self.goal_start
            along = (x - sx) * math.cos(sth) + (y - sy) * math.sin(sth)
            side = -(x - sx) * math.sin(sth) + (y - sy) * math.cos(sth)
            where = f'at ({along:.2f}, {side:+.2f}) m from the start, heading {math.degrees(wrap(th - sth)):+.0f} deg'
            if last and c['loop']:
                self.lap += 1
                self.get_logger().info(f'route: round {self.lap} begins after {now - self.start_t:.0f} s ' + where)
                self.route, self.asked_for, self.stay_first, self.leg = list(self.within), set(), (-1, 0.0), -1
                self.other_way = set()
                self.crumbs = [tuple(self.odom_pose[:2])] if self.plan[-1] == ('back',) else None
                self._next_leg()
                return
            if last:
                self.goal_done = True
                self.get_logger().info(f'goal reached: {where}' +
                                       ('' if abs(wrap(th - target)) <= math.radians(c['goal_align_deg']) or self.goal_aligned
                                        else ' (no room to turn back)'))
                return
            self.get_logger().info(f'route: waypoint {self.leg + 1} done {where}; next ({self.route[self.leg + 1][0]:g}, '
                                   f'{self.route[self.leg + 1][1]:g})')
            self._next_leg()
            return
        if self.esc is not None and yaw is not None:
            if c['measured_pose'] and self.odom_pose is not None and now - self.odom_t < 0.5:
                # gyro_odom's heading is the STM32 yaw, so its frame is this one; wheels turning in one place do not move it
                if self.pose_ref is not None:
                    self.pose = [self.pose[0] + self.odom_pose[0] - self.pose_ref[0],
                                 self.pose[1] + self.odom_pose[1] - self.pose_ref[1]]
                self.pose_ref = self.odom_pose[:2]
            elif self.pose_t is not None:
                dt = min(now - self.pose_t, 0.5)
                self.pose[0] += speed * dt * math.cos(yaw)
                self.pose[1] += speed * dt * math.sin(yaw)
                self.pose_ref = None
            self.pose_t = now
            self.grid.update(now, (self.pose[0], self.pose[1], yaw), pts, (lx, ly))
            if self.wm is not None and self.wm.bumps and now - self.odom_t < 0.5:
                self.grid.mark((self.pose[0], self.pose[1], yaw), self.wm.bumped(now, self.odom_pose))
            if len(self.cam_seen):
                # escape plans round camera hazards too, but not round their ring: it touched the rover's side, so not even backing out counted
                # as free, and it stood there to the end of the run (bench/arena_sim.py)
                self.grid.mark((self.pose[0], self.pose[1], yaw), self.cam_seen)
                if self.move is not None and self.move[3] > 0.0 and _strip(self.cam_seen, c, c['front_x'] + 0.25).any():
                    self.get_logger().info('escape: camera hazard ahead, dropping the forward move')
                    self.move = None                       # re-planned below from the updated grid
                    self._reset_stuck()
                    self.pub.publish(Twist())
                    self.last_v = 0.0
                    return
            if self._escape(now, yaw):
                return
        if self.memory is not None and yaw is not None:
            dyaw = 0.0 if self.mem_yaw is None else yaw - self.mem_yaw
            dx = 0.0 if self.mem_t is None else speed * (now - self.mem_t)
            if self.pose_ref is not None and self.mem_pose is not None:
                dx = (self.pose[0] - self.mem_pose[0]) * math.cos(yaw) + (self.pose[1] - self.mem_pose[1]) * math.sin(yaw)
            self.mem_pose = tuple(self.pose)
            remembered = self.memory.update(now, pts, dyaw, dx)
            self.mem_t, self.mem_yaw = now, yaw
            all_pts, self.bare_pts = np.vstack((all_pts, remembered)), np.vstack((self.bare_pts, remembered))
        if self.wm is not None and self.odom_pose is not None and not (c['measured_pose'] and now - self.odom_t > 0.5):
            kept = self.wm.update(now, self.odom_pose, pts, self.body, ~line[ok])
            if len(kept):
                all_pts, self.bare_pts = np.vstack((all_pts, kept)), np.vstack((self.bare_pts, kept))
            ahead = int(np.sum((kept[:, 0] > c['front_x']) & (kept[:, 0] < c['front_x'] + c['stop_distance']
                                                              + c['steer_distance']) & (np.abs(kept[:, 1]) < c['half_width'])))
            if (ahead > 0) != (self.wm_ahead > 0):
                self.get_logger().info(f'memory: {ahead} remembered points in the strip ahead' if ahead
                                       else 'memory: nothing remembered ahead')
            self.wm_ahead = ahead
        if self.wm is not None and (self.odom_first_t is None or now - self.odom_first_t < c['wm_warmup_s']):
            # stand still while the memory learns what is in view (run 02:35: it drove off the moment the first pose
            # arrived, and the low object dropped out of the scan before it could be confirmed)
            if self.odom_first_t is None:
                self.get_logger().warn('memory: standing until the first position arrives', throttle_duration_sec=2.0)
            self.pub.publish(Twist())
            self.last_v = 0.0
            return
        if self.goal_start is not None and self.odom_pose is not None and c['snap']:
            near = pts[np.hypot(pts[:, 0], pts[:, 1]) <= c['snap_range']] if len(pts) else pts
            if self.snap_ref is None:
                self.snap_ref = snap.apply(self.odom_pose, near)       # rover frame -> odometry frame at the start
                self.get_logger().info(f'snap: stored {len(near)} start points within {c["snap_range"]:g} m')
            elif self.pose_fix is None and self.snap_tries < 10 and self.leg == len(self.route) - 1 \
                    and self.route[-1] != ('back',) and goal_distance(self.odom_pose, self._leg()[1]) <= c['snap_dist']:
                self.snap_tries += 1
                T, n, rms = snap.icp(snap.apply(self.odom_pose, near), self.snap_ref)
                if snap.accept(T, n, rms, c):
                    self.pose_fix = T
                    self.get_logger().info(f'snap: corrected by ({T[0]:+.2f}, {T[1]:+.2f}) m, {math.degrees(T[2]):+.1f} deg '
                                           f'({n} points, rms {rms * 100:.1f} cm)')
                elif self.snap_tries == 10:
                    self.get_logger().info(f'snap: not used ({n} points, rms {rms * 100:.1f} cm)')
            rp = self._rpose()
        if rp is not None and self.stm_mode == 'A':
            # corner blending (research item 5): curve round corners of corner_pass_deg..corner_blend_deg at
            # blend_v / blend_w instead of stop-turn-go, if the curve and the way ahead are clear
            if self.blend is not None:
                tgt, sign, until = self.blend
                if abs(wrap(tgt - rp[2])) < math.radians(c['blend_done_deg']) or now > until or self.cam_block \
                        or decide(all_pts, c, 0)[0] <= 0.0:
                    self.blend = None
                    self.get_logger().info(f'route: corner done (heading off {math.degrees(wrap(tgt - rp[2])):+.0f} deg)')
                else:
                    self._blend_cmd(sign)
                    return
            elif self.leg < len(self.route) - 1 and self.route[self.leg + 1] != ('back',) \
                    and not self._stops_at(self.leg) and self.turn_pending_since is None:
                la, lb = self._leg()
                nxt = to_odom(self.goal_start, self.route[self.leg + 1][:2])
                kind, d = corner_kind(la, lb, nxt, c)
                if kind == 'blend' and not self.cam_block and not self._committed() and goal_distance(rp, lb) <= blend_start(d, c) \
                        and decide(all_pts, c, 0)[0] > 0.0 \
                        and not arc_hits(all_pts, dict(c, body_margin=c.get('pivot_margin', c['body_margin'])),
                                         c['blend_v'], math.copysign(c['blend_w'], d), abs(d) / c['blend_w'] + 0.3, 0.05):
                    self.get_logger().info(f'route: curving round waypoint {self.leg + 1} ({math.degrees(d):+.0f} deg)')
                    self._next_leg()
                    self.blend = (leg_heading(lb, nxt), math.copysign(1.0, d), now + 2 * abs(d) / c['blend_w'] + 1.0)
                    self._blend_cmd(self.blend[1])
                    return
        ge = self._goal_err() if self.stm_mode == 'A' and self.blend is None and not self._committed() else None
        if ge is not None and abs(ge) > math.radians(c['goal_away_deg']) and self.turn_pending_since is None \
                and self._way() is None:                                                   # a planned way round something may lead away for a while
            # wrong-way guard (run 03:44: after avoiding it curved on until it faced the start, 100 deg off the goal):
            # heading this far away for goal_away_s -> stop, then turn to the clear heading nearest the goal
            self.away_since = self.away_since or now
            if now - self.away_since >= c['goal_away_s']:
                ang = best_heading(all_pts, c, ge, c['stop_distance'] + c['steer_distance'])
                if ang is not None and abs(ang) > math.radians(c['goal_turn_deg']):
                    self.pub.publish(Twist())
                    self.last_v = 0.0
                    if not self._still(now):
                        return                           # stop fully before turning (research item 1)
                    self.turn_pub.publish(Float32(data=self._goal_turn(ang)))
                    self.turn_pending_since = now
                    self._reset_stuck()
                    self.away_since = None
                    self.get_logger().info(f'goal: heading away ({math.degrees(ge):+.0f} deg off) for '
                                           f'{c["goal_away_s"]:g} s: turn {math.degrees(ang):+.0f} deg to the clear '
                                           f'heading nearest the goal')
                    return
        else:
            self.away_since = None
        plan_cfg = c
        if self.esc is not None and yaw is not None:
            plan_cfg = dict(c, reverse_enabled=False)    # tight spots go to the escape planner instead
        elif now < self.reverse_until + c['reverse_block_s']:
            plan_cfg = dict(c, reverse_enabled=False)    # just reversed: turn into the new room first
        v, w, new_turn = decide(all_pts, plan_cfg, self.turning)
        planned, seen = None, all_pts
        if v > 0.0 and w != 0.0 and self._way() is not None:
            w = 0.0                                      # goal_step below steers by the plan: "away from it" bent off the middle of a gap 1 m before it
        if c['route_plan'] and v == 0.0 and self.turn_pending_since is None and self.stm_mode == 'A':
            # blocked for the usual clearance: what does the way to the waypoint do here? Backing out first is escape mode's job
            backs = tuple(f * c['back_out_m'] for f in (0.2, 0.4, 0.7, 1.0)) if self.esc is not None and yaw is not None else ()
            narrow = c['route_narrow_m'] or c['side_margin']
            go = decide(self.bare_pts, dict(plan_cfg, side_margin=narrow, steer_distance=0.0), 0)       # straight on, through a gap narrower than that?
            planned = self._way(backs)
            if planned is not None and abs(planned) < math.radians(1.0) and go[0] <= 0.0:              # it was free when that was planned, up to 0.25 s ago
                self.way_seen = (min(self.way_seen[0], now - 0.3), *self.way_seen[1:])
                planned = self._way(backs)
            if planned is None:
                pass                                                                   # as without a route: the avoider's turn or escape mode
            elif self.back_out > 0.0:
                self.get_logger().info(f'route: backing out {self.back_out:.2f} m, then a {math.degrees(planned):+.0f} deg turn')
                self._reset_stuck()
                self.esc.lead(now, yaw, tuple(self.pose), [('R', self.back_out, 0.0), ('P', planned)])
                self._escape(now, yaw)
                return
            else:
                if abs(planned) <= math.radians(c['goal_turn_deg']) and go[0] > 0.0:
                    v, w, new_turn = 0.5 * go[0], 0.0, 0                               # half of any speed it has is below min_us: at min_us
                    if abs(planned) > math.radians(c['goal_corr_on_deg']) and not arc_hits(self.bare_pts, dict(c, body_margin=narrow), v * c['real_speed_scale'],
                                                                                           math.copysign(c['goal_corr_w'], planned), c['arc_horizon_s'], c['arc_dt']):
                        w = math.copysign(c['goal_corr_w'], planned)                   # to the middle of the gap by a curve: turns on the spot swing its corners
                    # what is beside it there is not 'close ahead': that kept the check for standing still off (65 s in a soft patch)
                    seen = self.bare_pts[np.abs(self.bare_pts[:, 1]) < c['half_width'] + narrow]
                elif planned:
                    w = math.copysign(c['turn_rate'], planned)
                    new_turn = 1 if w > 0 else -1
                else:
                    planned = None
        if now < self.reverse_until or (v < 0.0 and self.turn_pending_since is None):
            if now >= self.reverse_until:
                self.reverse_until, self.reverse_w = now + c['reverse_s'], w
                side = 'straight' if w == 0 else ('curving left' if w > 0 else 'curving right')
                self.get_logger().info(f"wedged: reversing {c['reverse_s']:.1f} s {side}")
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = -c['reverse_speed'], self.reverse_w   # the STM32 holds this yaw rate
            self.pub.publish(cmd)
            self.last_v = 0.0
            return
        if v < 0.0:
            v, w = 0.0, 0.0                              # a turn is still running: no reverse now
        if c['turn_mode'] == 'angle':
            if self.turn_pending_since is not None:
                if now - self.turn_pending_since < c['turn_wait_s']:
                    self.pub.publish(Twist())        # the STM32 is turning; the bridge ignores this meanwhile
                    self.last_v = 0.0
                    return
                self.turn_pending_since = None       # no report: plan again
                self._reset_stuck()
            if v == 0.0 and w == 0.0 and self.stm_mode == 'A' and self.esc is not None and yaw is not None \
                    and now >= self.esc.cooldown_until:
                planned = self._turn_round(rp)
                if planned is None:
                    self.get_logger().info('wedged (cannot turn either way): escape mode')
                    self._reset_stuck()
                    self.esc.enter(now, yaw, tuple(self.pose))
                    self._escape(now, yaw)
                    return
                w, new_turn = math.copysign(c['turn_rate'], planned), 1 if planned > 0 else -1
            if v == 0.0 and w != 0.0 and self.stm_mode == 'A':
                if c['route_plan'] and rp is not None and goal_distance(rp, self._leg()[1]) <= c['goal_pass_m'] and self.leg not in self.actions:
                    self.arrived = True                  # something stands right behind the waypoint: as near as driving past it. Not to dig there
                    self.pub.publish(Twist())
                    self.last_v = 0.0
                    return
                ge = self._goal_err() if planned is None else None
                if ge is not None and abs(ge) > math.radians(c['goal_turn_deg']):
                    # both ways open: prefer the goal's side unless its gap is goal_side_extra_deg further (run 03:44
                    # turned +80 deg past the goal direction and drove on away)
                    gaps = find_gap(all_pts, c)
                    side = 1 if ge > 0 else -1
                    if side != new_turn and gaps[side][0] is not None and (gaps[-side][0] is None or gaps[side][0]
                                                                           <= gaps[-side][0] + math.radians(c['goal_side_extra_deg'])):
                        new_turn, w = side, side * c['turn_rate']
                if self.esc is not None and yaw is not None and planned is None:
                    # open_ground: how far it can really swing. Without it the window is the two gap angles, so the easier a thing is
                    # to pass the tighter the spot: 7 of 11 avoid turns in the arena became 45 deg escape turns (2026-12-22)
                    gaps = find_gap(all_pts, c, c['open_ground'])
                    window = sum(r for _, r in gaps.values())
                    if self.esc.check_turn(now, tuple(self.pose), new_turn, gaps[new_turn][0] is not None, window):
                        self.get_logger().info(f'tight spot (window {math.degrees(window):.0f} deg): escape mode')
                        self._reset_stuck()
                        self.esc.enter(now, yaw, tuple(self.pose))
                        self._escape(now, yaw)
                        return
                ang = turn_angle(all_pts, c, new_turn)
                ang += math.copysign(math.radians(c['turn_extra_deg']), ang)
                if planned is not None:
                    ang = planned                        # the way begins there, perhaps through a gap the avoider does not take
                self.turn_pub.publish(Float32(data=float(ang)))
                self.turn_pending_since = now
                self.avoid_turn_pending = True               # F1: commit once it has turned
                self._reset_stuck()
                self.get_logger().info(f'blocked: turn {ang * 57.3:+.0f} deg')
                if self.esc is not None:
                    self.esc.turned(now, ang)
                self.turning = new_turn              # remembered for the next plan; cleared once it drives on
                self.pub.publish(Twist())
                self.last_v = 0.0
                return
        elif new_turn != 0 and self.turning != 0 and new_turn != self.turning \
                and now - self.turn_started < c['commit_s']:
            new_turn, w = self.turning, self.turning * c['turn_rate']   # keep the chosen direction for commit_s
        if new_turn != 0 and new_turn != self.turning:
            self.turn_started = now
        if self.cam_block and v > 0.0:
            self._reset_stuck()                              # held on purpose: not 'stuck', no push, no escape
            self.turning = 0
            self.pub.publish(Twist())
            self.last_v = 0.0
            return
        if self.goal_start is not None and self.odom_pose is not None and v > 0.0 and w == 0.0 and new_turn == 0 \
                and c['turn_mode'] == 'angle' and self.stm_mode == 'A' and not self._committed():
            # stopped for a turn: it makes it, though the way is a degree less off by now. At exactly goal_turn_deg it stopped and drove on eight times in 3 s (2026-12-30)
            aim = dict(self._aim(), goal_turn_deg=0.5 * c['goal_turn_deg']) if self.waiting_still else self._aim()
            kind, val = goal_step(self._rpose(), self._leg()[1], all_pts, aim, v * c['real_speed_scale'], self.correcting, self._way())
            if kind == 'steer':
                w = val
                self.correcting = val != 0.0
                self.waiting_still = False
            else:                                        # 'turn' toward the goal
                if not self._still(now):
                    if not self.waiting_still:
                        self.get_logger().info(f'goal: stopping before a {math.degrees(val):+.0f} deg turn')
                    self.waiting_still = True
                    self.pub.publish(Twist())            # stop fully first (research item 1)
                    self.last_v = 0.0
                    return
                self.waiting_still = False
                self.correcting = False
                self.turn_pub.publish(Float32(data=self._goal_turn(val)))
                self.turn_pending_since = now
                # a detour, not towards the waypoint: drive goal_commit_m of it before the next turn, or two ways just as good alternate
                self.avoid_turn_pending = c['route_plan'] and abs(wrap(self._goal_err() - val)) > math.radians(c['goal_turn_deg'])
                self._reset_stuck()
                self.get_logger().info(f'goal: turn {math.degrees(val):+.0f} deg')
                self.pub.publish(Twist())
                self.last_v = 0.0
                return
        if self.planner is not None:
            v = self._plan_speed(m, r, a, seen, v)
        if self.goal_start is not None and self.odom_pose is not None and v > 0.0:
            # braking curve to the waypoint (research item 5; was: the whole last metre at min_us); to blend / pass
            # corners only down to blend_v
            la, lb = self._leg()
            floor = c['min_us'] * c['mps_per_us']
            if self.leg < len(self.route) - 1 and self.route[self.leg + 1] != ('back',) and not self._stops_at(self.leg) \
                    and corner_kind(la, lb, to_odom(self.goal_start, self.route[self.leg + 1][:2]), c)[0] != 'stop':
                floor = max(floor, c['blend_v'])
            cap = brake_speed(goal_distance(self._rpose(), lb), max(self.real_speed, 0.0), c, floor)
            v = min(v, cap / c['mps_per_us'] / US_PER_MPS)
        if c['use_camera']:          # the camera sees ~1.2-1.5 m ahead at ~1 Hz: slow enough to stop in that
            v = min(v, self._top_speed() / c['mps_per_us'] / US_PER_MPS)
        v = max(v, self.push)        # it stands still: the steer factor and the limits above took the push away (bench/arena_sim.py: 33 s)
        self.last_v = v
        if self.esc is not None and yaw is not None:
            gave_up = self.planner is not None and self.planner.state == 'gave_up'
            if v > 0.0:
                self.esc.drove_on(tuple(self.pose))
            if v > 0.0 or (gave_up and c['push_first']):
                # not moving although told to drive: the lidar stuck check (speed planner; run 00:35 sat 50 s curving
                # into an obstacle beside the bucket) or no travel from the pulses
                lidar_stuck = self.planner is not None and (self.planner.boost_steps > 0 or gave_up)
                pushing = c['push_first'] and self.planner is not None and not gave_up and now >= self.cm_active_until \
                    and (self.planner.boost_steps > 0 or self.planner.stuck_since is not None)
                if gave_up and c['push_first'] and self.stm_mode == 'A':
                    self._bump(now, yaw, 1.0)
                if c['turn_mode'] == 'angle' and self.stm_mode == 'A' and now >= self.esc.cooldown_until \
                        and not pushing and (lidar_stuck or self.esc.held(now, tuple(self.pose))):
                    self.get_logger().info('not moving while driving (' + ('lidar' if lidar_stuck else 'pulses')
                                           + '): escape mode')
                    self._reset_stuck()
                    self.esc.enter(now, yaw, tuple(self.pose))
                    self._escape(now, yaw)
                    return
            else:
                self.esc.not_driving()
        if new_turn != self.turning:
            self.get_logger().info('clear: forward' if new_turn == 0 else f'blocked: turning {"left" if new_turn > 0 else "right"}')
        self.turning = new_turn
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = ForwardAvoid()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.pub.publish(Twist())   # stop
        except Exception:
            pass
        if node.planner is not None and node.planner.boost_steps == 0:
            save_speed(node.cfg['speed_file'], node.planner.speed_us)   # next run starts from here
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
