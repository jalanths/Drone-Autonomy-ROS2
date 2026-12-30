"""Independent SITL command gateway. No imports from the navigation controller."""
from collections import deque
import math
import time
from enum import Enum
from dataclasses import dataclass

import numpy as np
import rclpy
from rclpy.impl.implementation_singleton import rclpy_implementation
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped, Point
from mavros_msgs.msg import State, RCIn
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from drone_autonomy.scan_fusion import ScanFusion, attitude, yaw
from std_msgs.msg import String, Bool
from visualization_msgs.msg import Marker, MarkerArray


FLYING = ('MISSION', 'RETRACE')
SERVICES = {
    'set_mode': (SetMode, 'SET_GUIDED'),
    'cmd/arming': (CommandBool, 'ARM'),
    'cmd/takeoff': (CommandTOL, 'TAKEOFF'),
    'cmd/land': (CommandTOL, 'LAND'),
}


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


class SafetyState(Enum):
    """Safety supervisor state machine."""
    INITIALISING = 'INITIALISING'
    NORMAL = 'NORMAL'
    CAUTION = 'CAUTION'
    BRAKING = 'BRAKING'
    HOLD = 'HOLD'
    HANDOVER = 'HANDOVER'
    MANUAL = 'MANUAL'
    FAILSAFE = 'FAILSAFE'


@dataclass
class TrackedObstacle:
    """Obstacle track with position, velocity, and confidence."""
    pos: np.ndarray      # ENU position [x, y]
    vel: np.ndarray      # ENU velocity [vx, vy]
    t: float             # Last update time (ROS time)
    hits: int            # Number of associations
    confirmed: bool      # Passed confirmation threshold
    radius: float        # Estimated obstacle radius
    uid: int = 0
    residual: float = 0.
    evidence: int = 0
    surface: object = None


def broad_flat_face(face):
    chord = face[-1]-face[0]
    span = np.linalg.norm(chord)
    return span > 1.3 and np.std(face @ np.array([-chord[1], chord[0]])) < .08*span


def aligned_jump(old, new, delta):
    """Match a displaced plane only along its normal, with similar extent."""
    if old is None or min(len(old), len(new)) < 10:
        return False
    if not broad_flat_face(old) or not broad_flat_face(new):
        return False
    u, v = old[-1]-old[0], new[-1]-new[0]
    a, b = np.linalg.norm(u), np.linalg.norm(v)
    return (abs(a-b) < .4 and abs(u @ v) > .99*a*b
            and abs(u @ delta) < .25*a)


def cpa(rel_pos, rel_vel):
    """Closest point of approach between two bodies moving at constant velocity."""
    rel_pos = np.asarray(rel_pos, dtype=float)
    rel_vel = np.asarray(rel_vel, dtype=float)
    vv = float(np.dot(rel_vel, rel_vel))
    now_gap = float(np.linalg.norm(rel_pos))
    if vv < 1e-6:
        return float('inf'), now_gap
    t = -float(np.dot(rel_pos, rel_vel)) / vv
    if t <= 0.0:
        return t, now_gap
    return t, float(np.linalg.norm(rel_pos + rel_vel * t))


class SafetySupervisor(Node):
    """Single-threaded callbacks. Only service replies yield to the executor."""

    def __init__(self):
        super().__init__('safety_supervisor')
        self.wall = time.monotonic
        self.ros_ns = lambda: self.get_clock().now().nanoseconds

        def positive(name, default):
            value = self.declare_parameter(name, default).value
            if not 0 < value < math.inf:
                raise ValueError(name)
            return value

        self.limits = [positive('horizontal_limit', 1.0), positive('vertical_limit', 1.5),
                       positive('yaw_limit', 0.4)]
        self.ceiling = positive('ceiling', 4.0)
        self.mask = positive('self_filter', 0.7)
        self.radius = positive('clearance', 1.0)
        if self.mask >= self.radius:
            raise ValueError('Self filter obscures safety radius')
        self.horizon = positive('projection_s', 0.4)

        # Deadline parameters
        self.clock_deadline = positive('clock_timeout_s', 0.5)
        self.heartbeat_deadline = positive('heartbeat_timeout_s', 0.35)
        self.scan_deadline = positive('scan_timeout_s', 0.19)
        self.pose_deadline = positive('pose_timeout_s', 0.5)
        self.costmap_deadline = positive('costmap_timeout_s', 2.0)
        self.state_deadline = positive('state_timeout_s', 3.0)
        self.command_deadline = positive('command_timeout_s', 0.35)
        self.deadlines = {
            'clock': self.clock_deadline,
            'heartbeat': self.heartbeat_deadline,
            'scan': self.scan_deadline,
            'pose': self.pose_deadline,
            'costmap': self.costmap_deadline,
            'state': self.state_deadline,
            'command': self.command_deadline,
        }

        # Prediction parameters
        self.track_cluster_gap = positive('track_cluster_gap', 0.8)
        self.track_min_points = int(positive('track_min_points', 3))
        self.track_assoc_radius = positive('track_assoc_radius', 1.2)
        self.track_confirm_frames = int(positive('track_confirm_frames', 4))
        self.track_max_age_s = positive('track_max_age_s', 0.6)
        self.track_min_speed = positive('track_min_speed', 0.35)
        self.track_max_speed = positive('track_max_speed', 5.0)
        self.track_alpha = positive('track_alpha', 0.5)
        self.track_beta = positive('track_beta', 0.25)
        self.track_max_count = int(positive('track_max_count', 12))
        self.cpa_horizon_s = positive('cpa_horizon_s', 5.0)
        self.cpa_miss_distance = positive('cpa_miss_distance', 2.0)
        self.vehicle_radius = positive('vehicle_radius', 0.5)

        # Braking state machine parameters
        self.brake_hold_s = positive('brake_hold_s', 1.5)
        self.brake_stop_speed = positive('brake_stop_speed', 0.25)
        self.resume_clearance_margin = positive('resume_clearance_margin', 2.0)
        self.resume_clear_s = positive('resume_clear_s', 2.0)
        self.handover_deadline_s = positive('handover_deadline_s', 5.0)

        self.receipts = {}
        self.stamps = {}
        self.clock_ns = 0
        self.phase = ''
        self.state = State()
        self.points = np.empty((0, 2))
        self.yaw = self.z = 0.
        self.xy = np.zeros(2)
        self.poses = deque(maxlen=80)
        self.frames = deque(maxlen=40)
        self.serial = 0
        self.pose_ns = 0
        self.escape = None
        self.escape_until = 0.
        self.status = ''
        self.fault = ''
        self.veto = ''
        self.started = False
        self.airborne = False
        self.landing = False
        self.sent = set()
        self.service_pending = {}
        self.service_timeout = positive('service_timeout_s', 4.0)
        self.in_flight_phase_seen = False
        self.forwarded = self.rejected = 0

        # Safety state machine
        self.safety_state = SafetyState.INITIALISING
        self.brake_until = 0.0
        self.hold_since = 0.0
        self.handover_requested = False
        self.handover_acknowledged = False
        self.handover_since = 0.0
        self.manual_control_confirmed = False

        # Predictive tracking
        self.tracks = []
        self.prev_scan_stamp = 0
        self.processed_scan_stamp = 0

        # Sensor health
        self.sensor_health = {
            'lidar': {'ok': False, 'last_update': 0, 'frozen_count': 0},
            'pose': {'ok': False, 'last_update': 0},
            'costmap': {'ok': False, 'last_update': 0},
            'fcu': {'ok': False, 'last_update': 0},
            'mission': {'ok': False, 'last_update': 0},
        }

        # Metrics
        self.metrics = {
            'commands_forwarded': 0,
            'commands_rejected': 0,
            'predicted_threats': 0,
            'emergency_brakes': 0,
            'handover_requests': 0,
            'handover_confirmations': 0,
        }

        # Publishers
        self.out = self.create_publisher(Twist, '/mavros/setpoint_velocity/cmd_vel_unstamped', 1)
        self.rc_at = -math.inf
        self.rc_stamp = -1
        self.rc_centered = False
        self.create_subscription(RCIn, '/mavros/rc/in', self.on_rc, qos_profile_sensor_data)
        self.ready_pub = self.create_publisher(Bool, '/safety/receiver_ready', 1)
        self.transfer_pub = self.create_publisher(String, '/safety/handover', 10)
        self.transfer = ''
        self.released = False
        self.state_pub = self.create_publisher(String, "/safety/state", 1)
        self.status_pub = self.create_publisher(String, '/safety/status', 1)
        self.events = self.create_publisher(String, '/safety/events', 20)
        self.sensor_health_pub = self.create_publisher(String, '/safety/sensor_health', 10)
        self.risk_pub = self.create_publisher(String, '/safety/risk', 10)
        self.markers_pub = self.create_publisher(MarkerArray, '/safety/markers', 10)

        self.fusion = None
        if self.declare_parameter('enable_scan_fusion', False).value:
            self.fusion = ScanFusion()
            self.sensor_health['fusion'] = {'ok': False, 'last_update': 0}
            self.deadlines['fusion'] = .35
            self.create_subscription(Imu, '/mavros/imu/data', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/mavros/local_position/odom', self.on_odom,
                                     qos_profile_sensor_data)

        # Subscribers
        self.create_subscription(State, '/mavros/state', self.on_state, 1)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self.on_pose, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/costmap/costmap', self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/mission/heartbeat', self.on_heartbeat, 1)
        self.create_subscription(TwistStamped, '/mission/cmd_vel_proposed', self.on_command, 1)
        self.create_subscription(Bool, '/safety/request_takeover', self.on_takeover_request, 1)
        self.create_subscription(Bool, '/safety/acknowledge', self.on_acknowledge, 1)
        self.create_subscription(Bool, '/safety/resume', self.on_resume, 1)

        # Service proxies
        self.clients_by_path = {}
        group = ReentrantCallbackGroup()
        for path, (srv, _) in SERVICES.items():
            self.clients_by_path[path] = self.create_client(srv, '/mavros/' + path)
            self.create_service(srv, '/safety/' + path, self.proxy(path), callback_group=group)

        # Timer at 40 Hz for safety checks
        self.create_timer(0.025, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def touch(self, key, msg=None):
        if msg is not None:
            ns = stamp(msg)
            if ns <= self.stamps.get(key, -1):
                return False
            self.stamps[key] = ns
        self.receipts[key] = self.wall()
        return True

    def on_rc(self, msg):
        ns = stamp(msg)
        if ns <= self.rc_stamp or not -.1 <= (self.ros_ns()-ns)*1e-9 <= .55:
            return
        self.rc_stamp = ns
        self.rc_at = self.wall()
        self.rc_centered = len(msg.channels) >= 4 and all(
            abs(v-1500) <= 50 for v in msg.channels[:4])

    def receiver_ready(self):
        return self.rc_centered and 0 <= self.wall()-self.rc_at <= .55

    def on_state(self, msg):
        self.state = msg
        self.touch('state')
        self.sensor_health['fcu']['ok'] = msg.connected and msg.armed and msg.mode == 'GUIDED'
        self.sensor_health['fcu']['last_update'] = self.wall()
        if self.airborne and not self.landing and not self.authority():
            if (self.transfer == 'TAKEOVER_ACKNOWLEDGED' and not self.released
                    and msg.connected and msg.armed and msg.mode == 'LOITER' and self.receiver_ready()
                    and self.wall()-self.handover_since < self.handover_deadline_s):
                self.manual_control_confirmed = True
                self.safety_state = SafetyState.MANUAL
                self.transition('MANUAL')
            self.released = True
            self.trip('authority lost', release=True)

    def on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        if (not math.isfinite(math.hypot(p.x, p.y, p.z))
                or not 0.95 <= math.hypot(q.x, q.y, q.z, q.w) <= 1.05):
            self.receipts.pop('pose', None)
            self.sensor_health['pose']['ok'] = False
            return
        if self.started and 'pose' in self.stamps:
            dt = (stamp(msg) - self.stamps['pose']) * 1e-9
            if dt > 0 and math.dist((p.x, p.y, p.z), (*self.xy, self.z)) > 1.0 + 5.0 * dt:
                self.trip('pose discontinuity')
                return
        if self.touch('pose', msg):
            self.z = p.z
            self.xy = np.array([p.x, p.y])
            self.yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
            self.poses.append((stamp(msg), self.xy, self.yaw))
            self.sensor_health['pose']['ok'] = True
            self.sensor_health['pose']['last_update'] = self.wall()

    def on_map(self, msg):
        m = msg.info
        if (m.width*m.height == len(msg.data) > 0 and 0 < m.resolution < math.inf
                and msg.header.frame_id == 'odom'):
            self.touch('costmap', msg)
            self.sensor_health['costmap']['ok'] = True
            self.sensor_health['costmap']['last_update'] = self.wall()
        else:
            self.receipts.pop('costmap', None)
            self.sensor_health['costmap']['ok'] = False

    def on_imu(self, msg):
        if (msg.header.frame_id == 'base_link' and msg.orientation_covariance[0] >= 0
                and msg.angular_velocity_covariance[0] >= 0):
            self.fusion.add(self.fusion.imu, stamp(msg)*1e-9,
                            attitude(msg.orientation, msg.angular_velocity.z))

    def on_odom(self, msg):
        p = msg.pose.pose
        if msg.header.frame_id in ('map', 'odom') and msg.child_frame_id == 'base_link':
            self.fusion.add(self.fusion.odom, stamp(msg)*1e-9,
                            [p.position.x, p.position.y, yaw(p.orientation), p.position.z])

    def on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        if (msg.header.frame_id not in ('iris_demo::laser_link', 'laser_link')
                or r.size < 72 or not 6 <= r.size*msg.angle_increment <= 6.5
                or not math.isfinite(msg.angle_min)
                or not 0 <= msg.range_min <= self.mask < self.radius < msg.range_max < math.inf
                or np.mean(np.isposinf(r) | ((r >= msg.range_min) & (r <= msg.range_max))) < .9):
            self.receipts.pop('scan', None)
            self.sensor_health['lidar']['ok'] = False
            return

        # Check for frozen timestamps
        current_stamp = stamp(msg)
        now_ns = self.ros_ns()
        age_s = (now_ns-current_stamp)*1e-9
        if self.started and not -.10 <= age_s <= self.scan_deadline:
            self.get_logger().error(
                f'Scan rejected age_s={age_s:.9f} clock_ns={now_ns} scan_ns={current_stamp}',
                throttle_duration_sec=1.0)
            self.trip('scan time')
            return
        if current_stamp <= self.prev_scan_stamp:
            self.sensor_health['lidar']['frozen_count'] += 1
        else:
            self.sensor_health['lidar']['frozen_count'] = 0
        self.prev_scan_stamp = max(self.prev_scan_stamp, current_stamp)

        if self.touch('scan', msg):
            keep = (r > self.mask) & (r <= min(msg.range_max, max(8., self.radius + self.limits[0]*self.horizon)))
            a = msg.angle_min + np.flatnonzero(keep)*msg.angle_increment
            self.points = r[keep, None] * np.column_stack((np.cos(a), np.sin(a)))
            if self.fusion:
                self.update_tracks()
                self.processed_scan_stamp = current_stamp
            self.sensor_health['lidar']['ok'] = True
            self.sensor_health['lidar']['last_update'] = self.wall()

    def on_heartbeat(self, msg):
        if self.in_flight_phase_seen and msg.data in ('CLIMB', 'TAKEOFF'):
            self.trip('phase regression')
        if msg.data in FLYING and self.phase not in FLYING:
            self.in_flight_phase_seen = True
            # Allow a single initial command interval, never extend on repeated beats.
            if 'command' not in self.receipts:
                self.touch('command')
        self.phase = msg.data
        self.touch('heartbeat')
        self.sensor_health['mission']['ok'] = True
        self.sensor_health['mission']['last_update'] = self.wall()
        if self.airborne and not self.landing and self.phase not in (*FLYING, 'CLIMB', 'LAND', 'TAKEOFF'):
            self.trip('mission ' + self.phase)

    def transition(self, stage):
        self.transfer = stage
        self.get_logger().warn(f'{stage} reason={self.reason} mode={self.state.mode}')
        self.notify_operator()

    def notify_operator(self):
        self.ready_pub.publish(Bool(data=self.receiver_ready()))
        self.transfer_pub.publish(String(data=f'{self.transfer} {self.reason}'))

    def request_control(self, reason):
        if self.released or self.transfer or not self.airborne or self.landing or not self.authority():
            return
        self.reason = reason
        self.handover_requested = True
        self.handover_since = self.wall()
        self.metrics['handover_requests'] += 1
        self.safety_state = SafetyState.HANDOVER
        self.transition('TAKEOVER_REQUESTED')
        if not self.fault:
            self.out.publish(Twist())

    def on_takeover_request(self, msg):
        if msg.data:
            self.request_control('operator request')

    def on_acknowledge(self, msg):
        if (msg.data and self.transfer == 'TAKEOVER_REQUESTED' and self.authority()
                and self.wall()-self.handover_since < self.handover_deadline_s):
            self.handover_acknowledged = True
            self.metrics['handover_confirmations'] += 1
            self.transition('TAKEOVER_ACKNOWLEDGED')

    def on_resume(self, msg):
        # Never resume an interrupted mission in flight.
        if (msg.data and self.transfer in ('MANUAL', 'FAILSAFE') and self.state.connected
                and not self.expired('state') and not self.state.armed):
            self.transition('RECOVERY_RESTART_REQUIRED')

    def transfer_tick(self):
        if not self.transfer:
            return
        waiting = self.transfer.startswith('TAKEOVER_')
        if not self.authority():
            self.released = True
        if waiting and (self.released or self.wall()-self.handover_since >= self.handover_deadline_s):
            self.safety_state = SafetyState.FAILSAFE
            self.transition('FAILSAFE')
        if self.transfer == 'MANUAL' and (self.expired('state') or not self.state.connected
                                          or self.wall()-self.rc_at > .55
                                          or not self.state.armed or self.state.mode != 'LOITER'):
            self.manual_control_confirmed = False
            self.safety_state = SafetyState.FAILSAFE
            self.transition('FAILSAFE')
        self.notify_operator()

    def expired(self, key):
        return self.wall() - self.receipts.get(key, -math.inf) > self.deadlines[key]

    def authority(self):
        return (not self.expired('state') and self.state.connected and self.state.armed
                and self.state.mode == 'GUIDED')

    def trip(self, reason, release=False):
        if not self.fault or (release and not self.fault.startswith('RELEASED')):
            self.fault = ('RELEASED ' if release else 'FAULT ') + reason

    def health(self):
        now = self.ros_ns()
        if now < self.clock_ns and self.started:
            self.trip('clock reset')
        if now > self.clock_ns:
            self.touch('clock')
        self.clock_ns = now

        for path, (start, future) in list(self.service_pending.items()):
            if self.wall() - start > self.service_timeout:
                self.service_pending.pop(path)
                self.landing = False
                self.trip('service timeout ' + path)
                future.cancel()

        if self.landing:
            return 'LANDING'

        if self.airborne and not self.authority():
            self.trip('authority lost', release=True)

        missing = [k for k in self.deadlines if (k != 'command' or self.phase in FLYING)
                   and self.expired(k)]
        if not self.state.connected:
            missing.append('connection')
        if missing and self.started:
            self.trip('stale ' + ','.join(missing))
        if self.fault:
            return self.fault
        if self.transfer:
            return 'VETO takeover'
        if missing:
            return 'WAIT ' + ','.join(missing)
        return 'ACTIVE' if self.airborne else 'READY'

    def proxy(self, path):
        async def handle(request, response):
            client = self.clients_by_path[path]
            valid = (self.health() in ('READY', 'ACTIVE') and path not in self.sent
                     and self.phase == SERVICES[path][1] and client.service_is_ready())
            if path == 'set_mode':
                valid &= not self.state.armed and request.custom_mode == 'GUIDED'
            elif path == 'cmd/arming':
                valid &= self.state.mode == 'GUIDED' and not self.state.armed and request.value
            else:
                valid &= self.authority() and all(math.isfinite(v) for v in
                         (request.altitude, request.latitude, request.longitude,
                          request.yaw, request.min_pitch))
                valid &= request.latitude == request.longitude == 0.
                if path == 'cmd/takeoff':
                    valid &= 'cmd/arming' in self.sent and 0 < request.altitude <= self.ceiling
                else:
                    valid &= self.airborne and request.altitude == 0.
            if not valid:
                self.get_logger().warn('Denied ' + path + ' in ' + self.phase)
                return response
            self.started = True
            self.sent.add(path)
            if path == 'cmd/land':
                self.landing = True
            try:
                future = client.call_async(request)
                self.service_pending[path] = (self.wall(), future)
                result = await future
            except Exception as exc:
                self.get_logger().error(str(exc))
                result = None
            finally:
                self.service_pending.pop(path, None)
            if not getattr(result, 'success', getattr(result, 'mode_sent', False)):
                self.landing = False
                self.trip('service failure ' + path)
                return response
            if path == 'cmd/takeoff':
                self.airborne = True
            self.get_logger().info('Accepted ' + path)
            return result
        return handle

    def conflict(self, vx, vy):
        """Check if proposed velocity conflicts with immediate obstacles."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        velocity = np.array([c*vx + s*vy, -s*vx + c*vy])
        speed2 = velocity @ velocity
        if not speed2 or not len(self.points):
            return False
        closing = self.points @ velocity
        t = np.clip(closing/speed2, 0., self.horizon)
        gap = np.linalg.norm(self.points - t[:, None]*velocity, axis=1)
        return bool(np.any((closing > 0) & (gap <= self.radius)))

    def scan_faces(self, world):
        """Split connected surfaces at corners, including boxes between walls."""
        groups = np.split(world, np.flatnonzero(np.linalg.norm(
            np.diff(world[:, :2], axis=0), axis=1) > self.track_cluster_gap)+1)
        if len(groups) > 1 and np.linalg.norm(groups[0][0]-groups[-1][-1]) < self.track_cluster_gap:
            groups[0] = np.vstack((groups.pop(), groups[0]))
        for group in groups:
            if len(group) < 9:
                yield group
                continue
            # Compare chords spanning several beams to suppress range noise.
            chords = group[3:, :2]-group[:-3, :2]
            unit = chords/np.maximum(np.linalg.norm(chords, axis=1)[:, None], 1e-6)
            turns = np.sum(unit[:-3]*unit[3:], axis=1)
            cuts = []
            for i in np.flatnonzero(turns < .55):
                if not cuts or i+3-cuts[-1] > 4:
                    cuts.append(i+3)
                elif turns[i] < turns[cuts[-1]-3]:
                    cuts[-1] = i+3
            yield from np.split(group, cuts)

    def update_tracks(self, scan_ns=None):
        """Compare surfaces in odom, independent of proposal frequency."""
        now = (self.ros_ns() if scan_ns is None else scan_ns)*1e-9
        xy, yaw = self.xy, self.yaw
        if self.fusion:
            now = self.prev_scan_stamp*1e-9
            self.pose_ns = self.prev_scan_stamp
            world = self.fusion.align(now, self.points, self.xy)
            self.sensor_health['fusion']['ok'] = world is not None
            if world is None:
                self.tracks.clear()
                self.frames.clear()
                # Never command from an unaligned frame. Preserve only the
                # previous face geometry briefly for fresh re-association.
                if self.wall()-self.receipts.get('fusion', -math.inf) > self.deadlines['fusion']:
                    self.escape_until = 0.
                    self.escape = None
                return
            if self.wall()-self.receipts.get('fusion', -math.inf) > self.deadlines['fusion']:
                self.escape = None
                self.escape_until = 0.
            self.touch('fusion')
            self.sensor_health['fusion']['last_update'] = self.wall()
        elif scan_ns is not None and self.poses:
            self.pose_ns, xy, yaw = min(self.poses, key=lambda p: abs(p[0]-scan_ns))
            if abs(self.pose_ns-scan_ns) > 200000000:
                self.tracks.clear()
                self.frames.clear()
                return
        c, s = math.cos(yaw), math.sin(yaw)
        rotation = np.array([[c, s], [-s, c]])
        if not self.fusion:
            world = self.points.reshape(-1, 2) @ rotation + xy
        self.frames.append((now, world[:, :2]))
        prior = next(((now-t, pts) for t, pts in reversed(self.frames)
                      if .6 <= now-t <= 1. and len(pts)), None)
        clusters = []
        for group in self.scan_faces(world):
            if len(group) < self.track_min_points:
                continue
            centre = group[:, :2].mean(axis=0)
            radius = np.linalg.norm(group[:, :2]-centre, axis=1).max()
            clusters.append((*centre, radius, group))

        # Forget anything not seen recently
        self.tracks = [t for t in self.tracks if now - t.t <= self.track_max_age_s]

        used = set()
        for tr in self.tracks:
            dt = now - tr.t
            if dt <= 1e-3:
                continue
            pred = tr.pos + tr.vel * dt
            best, best_d = -1, self.track_assoc_radius
            for i, c in enumerate(clusters):
                if i in used or abs(c[2]-tr.radius) > .65:
                    continue
                d = math.hypot(c[0] - pred[0], c[1] - pred[1])
                if d < min(best_d, self.track_assoc_radius):
                    best, best_d = i, d
                elif ((best < 0 or d < best_d) and self.fusion and dt <= .16 and d <= 1.8
                      and aligned_jump(tr.surface, c[3][:, :2], np.array(c[:2])-pred)):
                    best, best_d = i, d
            if best < 0:
                continue
            used.add(best)
            resid = np.array([clusters[best][0], clusters[best][1]]) - pred
            tr.pos = pred + self.track_alpha * resid
            tr.vel = tr.vel + (self.track_beta / dt) * resid
            tr.t = now
            tr.hits += 1
            tr.residual = best_d
            tr.radius = clusters[best][2]
            tr.surface = clusters[best][3][:, :2]
            # A sliding centroid on a static wall is not surface motion.
            moving = False
            surface = clusters[best][3]
            # At a wall junction the edge rays match the stationary wall.
            # Use the central strip for correspondence on broad planar faces.
            if self.fusion and len(surface) >= 12 and broad_flat_face(tr.surface):
                trim = len(surface)//3
                surface = surface[trim:-trim]
            if prior is not None and (not self.fusion or self.fusion.moving(surface)):
                elapsed, old = prior
                face = surface[:, :2]
                sample = face[::max(1, len(face)//24)]
                offsets = sample[:, None, :] - old
                nearest = np.argmin(np.sum(offsets**2, axis=2), axis=1)
                delta = sample-old[nearest]
                shift = np.median(delta, axis=0)
                length = np.linalg.norm(shift)
                moving = (.24 < length <= self.track_max_speed*elapsed
                          and np.mean(delta @ shift > .5*length**2) >= .7
                          and shift @ tr.vel > 0)
                if moving:
                    tr.vel = shift/elapsed
            if self.fusion and dt > .16:
                tr.evidence = 0
            tr.evidence = tr.evidence+1 if moving else 0
            tr.confirmed = tr.hits >= self.track_confirm_frames and tr.evidence >= 3

        if self.fusion:
            for tr in self.tracks:
                if tr.t != now:
                    tr.evidence = 0
                    tr.confirmed = False

        for i, c in enumerate(clusters):
            if i not in used:
                self.serial += 1
                self.tracks.append(TrackedObstacle(uid=self.serial,
                    pos=np.array([c[0], c[1]]),
                    vel=np.zeros(2),
                    t=now,
                    hits=1,
                    confirmed=False,
                    radius=c[2]
                ))

        if len(self.tracks) > self.track_max_count:
            self.tracks.sort(key=lambda t: -t.hits)
            self.tracks = self.tracks[:self.track_max_count]

    def cluster_points(self):
        """Cluster lidar points into obstacles. Returns [(x, y, radius)]."""
        if self.points.size == 0:
            return []

        clusters = []
        current = [self.points[0]]

        for i in range(1, len(self.points)):
            d = np.linalg.norm(self.points[i] - self.points[i-1])
            if d > self.track_cluster_gap:
                if len(current) >= self.track_min_points:
                    pts = np.array(current)
                    cx, cy = pts.mean(axis=0)
                    radius = np.max(np.linalg.norm(pts - [cx, cy], axis=1))
                    clusters.append((cx, cy, radius))
                current = [self.points[i]]
            else:
                current.append(self.points[i])

        if len(current) >= self.track_min_points:
            pts = np.array(current)
            cx, cy = pts.mean(axis=0)
            radius = np.max(np.linalg.norm(pts - [cx, cy], axis=1))
            clusters.append((cx, cy, radius))

        return clusters

    def assess_predictive_risk(self, vx, vy, horizon=None):
        """Assess collision risk for proposed velocity using CPA."""
        if not self.tracks:
            return None

        own_vel = np.array([vx, vy])
        own_pos = self.xy

        best_risk = None
        for tr in self.tracks:
            if not tr.confirmed:
                continue
            speed = float(np.linalg.norm(tr.vel))
            if not (self.track_min_speed <= speed <= self.track_max_speed):
                continue

            rel_p = tr.pos - own_pos
            rel_v = tr.vel - own_vel
            t_cpa, d_cpa = cpa(rel_p, rel_v)

            # Account for obstacle radius and vehicle radius
            effective_miss = d_cpa - tr.radius - self.vehicle_radius

            if 0.0 < t_cpa <= (horizon or self.cpa_horizon_s) and effective_miss <= self.cpa_miss_distance:
                risk_level = 'CRITICAL' if effective_miss <= 0.5 else 'HIGH' if effective_miss <= 1.5 else 'ELEVATED'
                if best_risk is None or t_cpa < best_risk[1]:
                    best_risk = (tr, t_cpa, effective_miss, risk_level)

        return best_risk

    def evaluate_safety(self, vx, vy, vz=0.0):
        """Evaluate overall safety of proposed command. Returns (safe, veto_reason, risk_info)."""
        # Hold at close range but retain separating retreat commands.
        if len(self.points) > 0:
            min_dist = float(np.min(np.linalg.norm(self.points, axis=1)))
            if min_dist <= self.radius and not (vx or vy):
                return False, 'collision', {'type': 'immediate', 'distance': min_dist}

        # Check immediate collision along proposed path
        if self.conflict(vx, vy):
            return False, 'collision', {'type': 'path', 'distance': 'within radius'}

        # Check predictive collision
        risk = self.assess_predictive_risk(vx, vy)
        if risk:
            tr, t_cpa, d_cpa, level = risk
            self.metrics['predicted_threats'] += 1
            return False, f'predicted_collision_{level.lower()}', {
                'type': 'predictive',
                't_cpa': t_cpa,
                'd_cpa': d_cpa,
                'level': level,
                'obstacle_vel': float(np.linalg.norm(tr.vel))
            }

        # Check ceiling - only veto positive z velocity at ceiling
        if vz > 0 and self.z >= self.ceiling:
            return False, 'ceiling', {'type': 'ceiling', 'altitude': self.z}

        return True, '', {}

    def update_safety_state(self, vx, vy, vz=0.0):
        """Update the safety state machine."""
        health = self.health()
        now = self.wall()

        # Handle handover state
        if self.safety_state == SafetyState.HANDOVER:
            if self.handover_acknowledged and self.manual_control_confirmed:
                self.safety_state = SafetyState.MANUAL
                self.get_logger().info('Handover complete - manual control confirmed')
            elif now - self.handover_since > self.handover_deadline_s:
                self.safety_state = SafetyState.FAILSAFE
                self.get_logger().error('Handover timeout - entering failsafe')
            return

        if self.safety_state == SafetyState.MANUAL:
            # Stay in manual until explicit resume
            return

        if self.safety_state == SafetyState.FAILSAFE:
            # Stay in failsafe
            return

        # Evaluate safety
        safe, veto, risk = self.evaluate_safety(vx, vy, vz)

        if self.safety_state == SafetyState.INITIALISING:
            if health == 'ACTIVE' or health == 'READY':
                self.safety_state = SafetyState.NORMAL
        elif self.safety_state == SafetyState.NORMAL:
            if not safe:
                if veto == 'collision' or (veto.startswith('predicted') and risk.get('level') == 'CRITICAL'):
                    self.safety_state = SafetyState.BRAKING
                    self.brake_until = now + self.brake_hold_s
                    self.metrics['emergency_brakes'] += 1
                    self.get_logger().warn(f'EMERGENCY BRAKE - {veto}: {risk}')
                else:
                    self.safety_state = SafetyState.CAUTION
                    self.get_logger().warn(f'CAUTION - {veto}: {risk}')
            elif self.handover_requested:
                self.safety_state = SafetyState.HANDOVER
                self.handover_since = now
        elif self.safety_state == SafetyState.CAUTION:
            if not safe:
                if veto == 'collision' or (veto.startswith('predicted') and risk.get('level') == 'CRITICAL'):
                    self.safety_state = SafetyState.BRAKING
                    self.brake_until = now + self.brake_hold_s
                    self.metrics['emergency_brakes'] += 1
                # Stay in CAUTION for elevated risk
            elif self.handover_requested:
                self.safety_state = SafetyState.HANDOVER
                self.handover_since = now
            else:
                self.safety_state = SafetyState.NORMAL
        elif self.safety_state == SafetyState.BRAKING:
            # Check if stopped
            speed = math.hypot(vx, vy)
            if speed <= self.brake_stop_speed and now >= self.brake_until:
                self.safety_state = SafetyState.HOLD
                self.hold_since = now
                self.get_logger().info('Brake hold timer elapsed, assessing clearance')
        elif self.safety_state == SafetyState.HOLD:
            # Re-evaluate safety
            safe, veto, risk = self.evaluate_safety(vx, vy, vz)
            if safe and now - self.hold_since >= self.resume_clear_s:
                # Check clearance margin
                if len(self.points) == 0 or np.min(np.linalg.norm(self.points, axis=1)) >= self.resume_clearance_margin:
                    self.safety_state = SafetyState.NORMAL
                    self.get_logger().info('Resuming normal operation - sustained clearance')
            elif not safe:
                if veto == 'collision' or (veto.startswith('predicted') and risk.get('level') == 'CRITICAL'):
                    # Extend brake hold
                    self.brake_until = now + self.brake_hold_s
                    self.safety_state = SafetyState.BRAKING
                # Stay in HOLD for other risks
            elif self.handover_requested:
                self.safety_state = SafetyState.HANDOVER
                self.handover_since = now

    def clear_escape(self, direction, target, speed):
        """Sweep a two-metre capsule and check competing moving tracks."""
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        x, y = direction
        body = np.array([c*x+s*y, -s*x+c*y])
        along = self.points @ body
        gap = np.linalg.norm(self.points-np.clip(along, 0., 2.)[:, None]*body, axis=1)
        if np.any((along > 0.) & (gap <= self.radius)):
            return False
        for other in self.tracks:
            if other is target or not other.confirmed:
                continue
            eta, miss = cpa(other.pos-self.xy, other.vel-speed*direction)
            if 0 < eta <= 2./speed and miss <= other.radius+self.radius:
                return False
        return True

    def face_memory(self):
        # A closing plane can pause between updates. Only a straight retreat
        # can retain association longer. Each tick still needs fresh planar
        # returns and a clear swept corridor. A stationary face cannot renew it.
        # End the extra retreat once the observed face is outside the
        # two-metre swept path plus the vehicle margin and stopping reserve.
        if (self.escape is not None and self.escape @ self.approach > .98
                and self.front is not None and (self.xy-self.front) @ self.approach < 5.0):
            return 2.8
        return 1.6

    def observe_face(self, now):
        """Associate a fresh planar return in odom across intermittent motion.

        A discontinuously moving surface may lose the centroid ID. Require
        overlapping returns, bounded progression and a recent advance. Never
        extend on elapsed command ticks or motion of the vehicle itself.
        """
        if not self.frames or self.front is None:
            return False
        stamp, cloud = self.frames[-1]
        if not -.11 <= now-stamp <= .2 or stamp-self.front_time > self.face_memory():
            return False
        lateral = np.array([-self.approach[1], self.approach[0]])
        cross = (cloud-self.front) @ lateral
        depth = (cloud-self.front) @ self.approach
        keep = (abs(cross) < self.half_span) & (depth >= -.18) & (depth <= 2.2)
        if keep.sum() < 6:
            return False
        # Edge-on views mix the approaching face with its receding side.
        # Choose the densest depth band, then require lateral support below.
        depths = np.sort(depth[keep])
        ends = np.searchsorted(depths, depths + .20)
        first = int(np.argmax(ends - np.arange(len(depths))))
        step = np.median(depths[first:ends[first]])
        face = keep & (abs(depth-step) < .12)
        if (step < -.10 or face.sum() < 6 or np.ptp(cross[face]) < .75
                or np.ptp(cross[face]) < .55*self.half_span):
            return False
        if step > .12:
            self.front += step*self.approach
            self.front_time = stamp
        along = (self.xy-self.front) @ self.approach
        across = abs((self.xy-self.front) @ lateral)
        return 0 < along < 7.5 and across < self.half_span+self.radius+self.vehicle_radius

    def finish_sidestep(self, now, target):
        """Allow a brief continuation only while a close edge is still visible."""
        if self.front is None or not self.frames or not 0 <= now-self.front_time <= .65:
            return None
        stamp, cloud = self.frames[-1]
        if not -.11 <= now-stamp <= .15 or abs(self.escape @ self.approach) > .7:
            return None
        side = np.array([-self.approach[1], self.approach[0]])
        if self.escape @ side < 0:
            side = -side
        # Use fresh returns for edge clearance. Perspective biases the
        # centroid as the visible portion shrinks.
        if (self.xy-self.front) @ side <= 0:
            return None
        rel = self.xy-cloud
        ahead, offset = rel @ self.approach, rel @ side
        edge = (ahead > 0.) & (ahead < 3.) & (offset > 0.) & (offset < self.radius+self.vehicle_radius)
        if edge.sum() < 4 or max(np.ptp(ahead[edge]), np.ptp(offset[edge])) < .25:
            return None
        speed = min(1., self.limits[0])
        if not self.clear_escape(side, target, speed):
            return None
        response = Twist()
        response.linear.x, response.linear.y = map(float, side*speed)
        return response

    def crossing_response(self):
        """Reassess a confirmed closing surface before each substitution."""
        if self.fusion and not self.frames and self.escape is not None:
            return None
        now = self.ros_ns()*1e-9
        tr = None
        if self.escape is not None and now < self.escape_until and len(self.points):
            old = self.escape_track
            if self.observe_face(now):
                tr = old
                eta = max(0., (self.xy-self.front) @ self.approach)
            elif (any(t is old for t in self.tracks) and old.confirmed
                    and 0 <= now-old.t <= .2
                    and self.track_min_speed <= np.linalg.norm(old.vel) <= self.track_max_speed
                    and old.vel @ self.approach > .8*np.linalg.norm(old.vel)):
                eta, miss = cpa(old.pos-self.xy, old.vel)
                if eta > 0 and miss < old.radius+self.radius:
                    tr = old
            if tr is None:
                continuation = self.finish_sidestep(now, old)
                if continuation is not None:
                    return continuation
                # One partial scan can hide a plane during straight retreat.
                # Hold zero, never reuse the old velocity. Fresh planar support
                # and a free escape path are required before moving again.
                if (self.front is not None and self.escape @ self.approach > .98
                        and 0 <= now-self.front_time < .3 and self.frames
                        and len(self.frames[-1][1]) >= 6):
                    return Twist()
        if tr is None:
            self.escape = None
            self.escape_until = 0.
            threat = self.assess_predictive_risk(0., 0., horizon=7.5)
            if not threat:
                return None
            tr, eta, miss, _ = threat
            if (tr.radius < .65 or tr.hits < (max(4, self.track_confirm_frames) if self.fusion else 7) or not 0 <= now-tr.t <= .2
                    or miss > .5 or np.linalg.norm(tr.pos-self.xy) > 7.0):
                return None
            # Transient parallax on curved surfaces can mimic lateral motion.
            # Require sustained displacement for distant non-planar tracks.
            # Immediate collision vetoes and close encounters stay unchanged.
            if (self.fusion and eta > 3. and np.linalg.norm(tr.pos-self.xy) > 3.
                    and tr.evidence < 8 and (tr.surface is None or len(tr.surface) < 6
                                             or not broad_flat_face(tr.surface))):
                return None
            self.approach = tr.vel / np.linalg.norm(tr.vel)
            self.escape_track = tr
            self.front = None
            if tr.surface is not None and len(tr.surface) >= 6:
                centre = tr.surface.mean(axis=0)
                # Minor axis of the planar covariance without a LAPACK call.
                x, y = (tr.surface-centre).T
                theta = .5*math.atan2(2*(x @ y), x @ x - y @ y)
                normal = np.array([-math.sin(theta), math.cos(theta)])
                if normal @ self.approach < 0:
                    normal = -normal
                if (normal @ self.approach > .93
                        and np.std((tr.surface-centre) @ normal) < .08):
                    self.approach = normal
                    self.front = centre
                    self.front_time = tr.t
                    self.half_span = tr.radius
            self.escape_until = now + min(5., eta+1.)
            self.get_logger().info(
                f'Crossing scan={self.prev_scan_stamp} pose={self.pose_ns} id={tr.uid} '
                f'xy={self.xy} v={tr.vel} r={tr.radius:.2f} residual={tr.residual:.2f} '
                f'miss={miss:.2f} eta={eta:.2f} evidence={tr.evidence} planar={self.front is not None}')
        side = np.array([-self.approach[1], self.approach[0]])
        if side @ (tr.pos-self.xy) > 0:
            side *= -1
        # Prefer the nearer edge. Once committed, avoid flips near the centre.
        if self.escape is not None and self.escape @ side < -.8:
            side *= -1
        speed = min(1., self.limits[0])
        choices = [v for v in (side, -side) if self.clear_escape(v, tr, speed)]
        retreat = self.clear_escape(self.approach, tr, speed)
        # If lateral travel is marginal, use a diagonal which also opens
        # range. Keep a clear retreat in a confined passage until the
        # measured face ceases advancing or lateral clearance is reached.
        response = Twist()
        # Either wall can interrupt a lateral escape as the visible edge
        # changes. Prefer a checked straight retreat for a confirmed plane.
        # When already passing the edge, finish the checked sidestep
        # instead of chasing a parallel route indefinitely.
        past_edge = (self.front is not None and
                     (self.xy-self.front) @ side > self.half_span)
        if self.front is not None and tr.surface is not None and len(tr.surface) >= 6:
            # Direct edge projection avoids treating an overestimated radius
            # or a foreshortened face as a reason to abandon a clear exit.
            edge_distance = np.max((tr.surface-self.xy) @ side)
            if (edge_distance < .35 and (self.xy-self.front) @ side > .5
                    and any(v @ side > .99 for v in choices)):
                # Open both components of corner clearance until there is
                # at least one radius of measured lateral separation.
                direction = side
                # Finish an open sidestep before trading lateral speed for
                # depth. A pause in the approach can end association before
                # a diagonal has carried us past the corner. Keep the
                # existing diagonal at close range or with a blocked side.
                open_side = (self.escape is not None and self.escape @ side > .5
                             and len(choices) == 2
                             and (self.xy-self.front) @ self.approach >= 3*self.radius)
                if edge_distance > -self.radius and retreat and not open_side:
                    # Only favour rearward motion once the edge is clear
                    # by more than the 0.20 m depth association band.
                    diagonal = (.6*side + .8*self.approach if -.65 < edge_distance < -.20
                                else .8*side + .6*self.approach)
                    if self.clear_escape(diagonal, tr, speed):
                        direction = diagonal
                self.escape = direction
                response.linear.x, response.linear.y = map(float, direction*speed)
                return response
        if self.front is not None and retreat and len(choices) == 1 and not past_edge:
            choices = []
        if self.escape is not None and self.escape @ self.approach > .98 and retreat and not past_edge:
            choices = []
        for v in choices:
            travel = tr.radius+self.vehicle_radius + (tr.pos-self.xy) @ v
            # Reserve a metre for velocity lag and distance to the closing face.
            along = (self.xy-tr.pos) @ self.approach
            budget = min(speed*max(0., eta-.5), along-self.radius)
            if (budget < travel or along < 3*self.radius) and retreat:
                diagonal = .8*v+.6*self.approach
                if not self.clear_escape(diagonal, tr, speed):
                    continue
                v = diagonal
            self.escape = v
            break
        else:
            if not retreat:
                if self.status != "VETO separation":
                    self.request_control('no verified escape corridor')
                self.escape = None
                return response
            self.escape = self.approach
            speed = min(1., self.limits[0])
            if self.front is not None:
                self.escape_until = max(self.escape_until, self.front_time+self.face_memory())
        response.linear.x, response.linear.y = map(float, self.escape*speed)
        return response

    def on_command(self, msg):
        if self.health() != 'ACTIVE' or not self.authority() or self.phase not in FLYING:
            return
        v, w = msg.twist.linear, msg.twist.angular
        age = (self.ros_ns() - stamp(msg))*1e-9
        if (msg.header.frame_id != 'odom' or not -0.1 <= age <= self.deadlines['command']
                or stamp(msg) < self.stamps.get('command', 0)
                or not all(math.isfinite(x) for x in (v.x, v.y, v.z, w.x, w.y, w.z))
                or w.x or w.y or math.hypot(v.x, v.y) > self.limits[0] + 1e-6
                or abs(v.z) > self.limits[1] or abs(w.z) > self.limits[2] + 1e-6):
            self.trip('invalid command')
            self.tick()
            return
        self.stamps['command'] = stamp(msg)
        self.touch('command')
        self.veto = ''

        # Update tracks from fresh scan
        if self.prev_scan_stamp > self.processed_scan_stamp:
            self.update_tracks(self.prev_scan_stamp)
            self.processed_scan_stamp = self.prev_scan_stamp

        if self.fusion and not self.sensor_health['fusion']['ok']:
            self.veto = 'fusion unavailable'
            self.out.publish(Twist())
            self.rejected += 1
            self.tick()
            return

        # Update safety state machine
        self.update_safety_state(v.x, v.y, v.z)

        # Evaluate safety for this specific command
        safe, veto, risk = self.evaluate_safety(v.x, v.y, v.z)

        response = self.crossing_response() if self.phase in ('RETRACE', 'MISSION') else None
        # Computation may outlive the scan deadline. Recheck before publishing.
        if self.health() != "ACTIVE" or not self.authority():
            self.tick()
            return
        if response is not None:
            if self.status != 'VETO separation':
                self.get_logger().info(f'Separation output {response.linear.x} {response.linear.y}')
            self.veto = 'separation'
            self.rejected += 1
            self.out.publish(response)
            self.tick()
            return

        if not safe and veto != 'ceiling':
            self.veto = veto
            self.rejected += 1
            self.out.publish(Twist())
            if self.status != 'VETO ' + veto:
                self.tick()
            return

        # Apply ceiling limit
        if v.z > 0 and self.z >= self.ceiling:
            self.veto = 'ceiling'
            v.z = 0.

        self.forwarded += 1
        self.out.publish(msg.twist)

    def tick(self):
        status = self.health()
        now = self.wall()

        if status.startswith('RELEASED'):
            self.released = True
        if status.startswith('FAULT') and not self.transfer:
            self.request_control(status)
        self.transfer_tick()
        if self.transfer and not self.released and self.authority() and not status.startswith('FAULT'):
            self.out.publish(Twist())

        # Publish zero velocity on fault
        if status.startswith('FAULT') and self.airborne and self.authority() and not self.released:
            self.out.publish(Twist())

        # Update safety state machine even without new command
        if self.safety_state == SafetyState.INITIALISING:
            if status == 'ACTIVE' or status == 'READY':
                self.safety_state = SafetyState.NORMAL
                self.get_logger().info('Safety state: INITIALISING -> NORMAL')

        elif self.safety_state == SafetyState.HANDOVER:
            if self.handover_acknowledged and self.manual_control_confirmed:
                self.safety_state = SafetyState.MANUAL
                self.get_logger().info('Handover complete - manual control confirmed')
            elif now - self.handover_since > self.handover_deadline_s:
                self.safety_state = SafetyState.FAILSAFE
                self.get_logger().error('Handover timeout - entering failsafe')

        elif self.safety_state == SafetyState.BRAKING:
            # Check if stopped and brake hold expired (for transitions without new commands)
            if self.brake_until <= now:
                # Will transition to HOLD on next command evaluation
                pass

        self.state_pub.publish(String(data=self.safety_state.value))
        if status == 'ACTIVE' and self.veto:
            status = 'VETO ' + self.veto
        self.status_pub.publish(String(data=status))

        # Publish sensor health
        health_msg = String()
        health_msg.data = ','.join(f'{k}:{"ok" if v["ok"] else "bad"}' for k, v in self.sensor_health.items())
        self.sensor_health_pub.publish(health_msg)

        # Publish risk info
        if self.safety_state in (SafetyState.BRAKING, SafetyState.HOLD, SafetyState.CAUTION):
            risk_msg = String()
            risk_msg.data = f'{self.safety_state.value} veto={self.veto}'
            self.risk_pub.publish(risk_msg)

        # Publish markers for RViz
        self.publish_markers()

        if status != self.status:
            self.status = status
            event = (f'{self.clock_ns} {status} forwarded={self.forwarded} '
                     f'blocked={self.rejected} state={self.safety_state.value}')
            self.events.publish(String(data=event))
            self.get_logger().info(event)

    def publish_markers(self):
        """Publish safety visualization markers."""
        from std_msgs.msg import ColorRGBA

        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def color(r, g, b, a):
            c = ColorRGBA()
            c.r, c.g, c.b, c.a = float(r), float(g), float(b), float(a)
            return c

        def base(ns, mid, mtype, scale, color):
            m = Marker()
            m.header.frame_id = 'odom'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.scale.x, m.scale.y, m.scale.z = scale
            m.color = color
            m.pose.orientation.w = 1.0
            return m

        # Safety radius
        m = base('safety_radius', 0, Marker.CYLINDER, (self.radius*2, self.radius*2, 0.1),
                 color(1.0, 0.5, 0.0, 0.3))
        m.pose.position.x, m.pose.position.y = map(float, self.xy)
        m.pose.position.z = self.z
        arr.markers.append(m)

        # Tracked obstacles
        for i, tr in enumerate(self.tracks):
            m = base('tracks', i, Marker.SPHERE, (tr.radius*2, tr.radius*2, tr.radius*2),
                     color(1.0, 0.0, 0.0, 0.7) if tr.confirmed else color(1.0, 1.0, 0.0, 0.5))
            m.pose.position.x = float(tr.pos[0])
            m.pose.position.y = float(tr.pos[1])
            m.pose.position.z = self.z
            arr.markers.append(m)

            # Velocity arrow
            if np.linalg.norm(tr.vel) > 0.1:
                v = base('track_vel', i, Marker.ARROW, (0.1, 0.2, 0.0), color(1.0, 0.0, 0.0, 0.8))
                v.pose.position.x = float(tr.pos[0])
                v.pose.position.y = float(tr.pos[1])
                v.pose.position.z = self.z
                yaw = math.atan2(tr.vel[1], tr.vel[0])
                v.pose.orientation.z = math.sin(yaw/2)
                v.pose.orientation.w = math.cos(yaw/2)
                v.scale.x = float(np.linalg.norm(tr.vel))
                arr.markers.append(v)

        # Proposed velocity (green) vs Actual (blue)
        # This would need the actual commanded velocity - for now show safety state
        state_colors = {
            SafetyState.NORMAL: color(0.0, 1.0, 0.0, 0.8),
            SafetyState.CAUTION: color(1.0, 1.0, 0.0, 0.8),
            SafetyState.BRAKING: color(1.0, 0.5, 0.0, 0.8),
            SafetyState.HOLD: color(1.0, 0.0, 0.0, 0.8),
            SafetyState.HANDOVER: color(0.0, 0.0, 1.0, 0.8),
            SafetyState.MANUAL: color(0.5, 0.0, 1.0, 0.8),
            SafetyState.FAILSAFE: color(1.0, 0.0, 1.0, 0.8),
        }
        m = base('state', 0, Marker.TEXT_VIEW_FACING, (0.0, 0.0, 1.5),
                 state_colors.get(self.safety_state, color(1.0, 1.0, 1.0, 0.8)))
        m.pose.position.x = float(self.xy[0])
        m.pose.position.y = float(self.xy[1])
        m.pose.position.z = self.z + 5.0
        m.text = self.safety_state.value
        arr.markers.append(m)

        self.markers_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SafetySupervisor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        # Humble can invalidate the wait set between executor iterations.
        # Never swallow an executor fault while the ROS context is live.
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()