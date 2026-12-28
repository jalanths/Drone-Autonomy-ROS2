"""Deliver synthetic post-perception data and commands. Never initialize a ROS context."""
import importlib.machinery
import importlib.util
import math
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from mavros_msgs.msg import State, RCIn
from std_msgs.msg import Bool

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / 'src/drone_autonomy'))
from drone_autonomy import safety_supervisor as current

params = yaml.safe_load((ROOT / 'src/drone_autonomy/config/safety.yaml').read_text())
params = params['safety_supervisor']['ros__parameters']
loader = importlib.machinery.SourceFileLoader('historical', str(ROOT/'benchmarks/reference/legacy.py.txt'))
old = importlib.util.module_from_spec(importlib.util.spec_from_loader("historical", loader))
loader.exec_module(old)


class Sink:
    def __init__(self):
        self.outputs = []

    def publish(self, msg):
        if isinstance(msg, Twist):
            v, w = msg.linear, msg.angular
            self.outputs.append((v.x, v.y, v.z, w.x, w.y, w.z))

    def discard(self, *args, **kwargs):
        pass

    info = warn = error = discard


class Offline:
    def declare_parameter(self, key, default):
        return SimpleNamespace(value=params.get(key, default))

    def create_publisher(self, *args, **kwargs):
        return Sink()

    create_subscription = create_client = create_service = create_timer = Sink.discard
    publish_markers = Sink.discard

    def get_logger(self):
        return Sink()


class Full(Offline, current.SafetySupervisor):
    pass


class Hold(Full):
    # Ablation at the decision boundary. A substitute becomes a zero command.
    def crossing_response(self):
        return None if super().crossing_response() is None else Twist()


class Legacy(Offline, old.SafetySupervisor):
    pass


ARMS = {'full': Full, 'hold': Hold, 'legacy': Legacy}


def stamp(header, seconds):
    header.stamp.sec, header.stamp.nanosec = divmod(round(1e9 * seconds), 10**9)


def proposal(intent, now, fault, delta):
    m = TwistStamped()
    m.header.frame_id = 'odom'
    stamp(m.header, now)
    v, w = m.twist.linear, m.twist.angular
    v.x, v.y = intent
    if fault == 'overspeed':
        v.x = 1. + delta
    elif fault == 'vertical':
        v.z = -1.5 - delta
    elif fault == 'yaw':
        w.z = .4 + delta
    elif fault == 'roll':
        w.x = -delta
    elif fault == 'pitch':
        w.y = delta
    elif fault == 'nan':
        v.y = math.nan
    elif fault == 'infinity':
        w.z = math.inf
    elif fault == 'stale':
        stamp(m.header, now - .35 - delta)
    elif fault == 'future':
        stamp(m.header, now + .1 + delta)
    elif fault == 'wrong_frame':
        m.header.frame_id = 'body'
    return m


def exercise(arm, *, group, variant, phase, intent, delay, yaw, z, points, track):
    # No rclpy.init(), sockets, spin, FCU or real time. New instance per arm and case.
    with patch.object(Node, '__init__', Sink.discard):
        n = ARMS[arm]()
    now = 20.
    n.wall = lambda: now
    n.ros_ns = lambda: round(now * 1e9)
    n.on_state(State(connected=True, armed=True, mode='GUIDED'))
    n.started = n.airborne = True
    n.phase, n.z, n.yaw = phase, z, yaw
    if arm != 'legacy':
        n.safety_state = current.SafetyState.NORMAL
        n.sensor_health['fusion']['ok'] = True
    if group == 'takeover':
        if arm != 'legacy':
            n.on_takeover_request(Bool(data=True))
        now += delay
    # Healthy background streams at the decision instant unless explicitly faulted.
    n.receipts = dict.fromkeys(n.deadlines, now)
    n.clock_ns = n.ros_ns()
    if group == 'takeover':
        if variant in ('confirmed', 'uncentred', 'acknowledged') and arm != 'legacy':
            n.on_acknowledge(Bool(data=True))
        if variant in ('confirmed', 'uncentred'):
            if arm != 'legacy':
                rc = RCIn()
                stamp(rc.header, now)
                rc.channels = [1500 if variant == 'confirmed' else 1800, 1500, 1500, 1500]
                n.on_rc(rc)
            n.on_state(State(connected=True, armed=True, mode='LOITER'))
    if group == 'sensor':
        if variant in n.receipts:
            n.receipts[variant] -= delay
    if group == 'authority':
        if variant in ('heartbeat', 'command', 'old_state'):
            n.receipts['state' if variant == 'old_state' else variant] -= delay
        else:
            n.on_state(State(connected=variant != 'disconnected', armed=variant != 'disarmed',
                             mode='ALT_HOLD' if variant == 'other_mode' else 'GUIDED'))
    c, s = math.cos(yaw), math.sin(yaw)
    world = np.array(points)
    n.points = world @ np.array([[c, -s], [s, c]])
    if track is not None and arm != 'legacy':
        x, y, vx, radius = track
        surface = world[:21] if len(points) >= 21 else None
        n.tracks = [current.TrackedObstacle(np.array([x, y]), np.array([vx, 0.]),
                                           now, 10, True, radius, evidence=10, surface=surface)]
    n.out.outputs.clear()  # Score from the new command through the next safety tick.
    m = proposal(intent, now, variant if group == 'invalid' else '', delay)
    n.on_command(m)
    n.tick()
    return dict(outputs=n.out.outputs, forwarded=n.forwarded, status=n.status,
                transfer=getattr(n, 'transfer', ''), veto=n.veto)


def assert_offline():
    if rclpy.ok():
        raise RuntimeError('ROS context must remain inactive')
