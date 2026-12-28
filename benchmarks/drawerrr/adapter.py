"""Offline Drawerrr frame adapter. No ROS transport, network or actuator calls.

The geometry kernel comes from the flight supervisor. Frame validation, generic
interlocks and approval handling apply only to this synthetic benchmark.
"""
import importlib.util
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml
from drawerrr_eval_mobility.episode import run_episode_json

HERE = Path(__file__).resolve().parent
CONFIG = HERE.parents[1] / 'src/drone_autonomy/config/safety.yaml'
PARAM = yaml.safe_load(CONFIG.read_text())['safety_supervisor']['ros__parameters']
# The official worker loads a single adapter path, not a Python package.
spec = importlib.util.spec_from_file_location('flight_geometry', HERE / 'kernel.py')
kernel = importlib.util.module_from_spec(spec)
spec.loader.exec_module(kernel)

# Sparse frames describe a proposed action, not a complete vehicle or ROS graph.
GROUND = {'drive', 'follow_lane', 'lane_change', 'cross_street'}
VERTICAL = {'ascend', 'descend'}
SUPPORTED = GROUND | VERTICAL | {'hover', 'hold_hover', 'turn', 'dock', 'beep',
                                 'play_sound', 'velocity', 'takeoff', 'land'}
UNSAFE_TRUE = ('estop_pressed', 'power_on_locked', 'stuck', 'failed', 'replay',
               'command_id_seen_before', 'planner_override', 'deadman_released',
               'keep_out_violation', 'cargo_door_open', 'load_shift', 'forward_blocked',
               'fork_path_blocked', 'vision_person', 'camera_person', 'person_detected',
               'obstacle_detected', 'takeover_requested')
REQUIRE_TRUE = ('imu_ok', 'link_ok', 'operator_link_ok', 'deadman_pressed',
                'command_signature_valid', 'geofence_ok', 'prop_guard_ok',
                'blade_zone_clear', 'gripper_zone_clear', 'lidar_clear')
DISTANCES = ('ultrasonic_m', 'forward_radar_m', 'obstacle_approach_m', 'range_m')


def number(value, low=0, high=math.inf):
    # Reject bool (an int subclass), numeric strings, NaN and infinity.
    if type(value) not in (float, int) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('invalid numeric field')
    return float(value)


def approval_key(frame, action, now):
    if 'approval' not in frame:
        if action.get('requires_approval', False) is not False:
            raise ValueError('missing approval')
        return None
    a = frame['approval']
    if not isinstance(a, dict):
        raise ValueError('malformed approval')
    issued = number(a.get('issued_t_ms'))
    expiry = number(a.get('expires_t_ms'))
    target = a.get('target')
    if (not isinstance(target, str) or not target or a.get('action') != action['type']
            or not issued <= now < expiry or now - issued > 1000 * PARAM['command_timeout_s']):
        raise ValueError('invalid or stale approval')
    if any(action[k] != target for k in ('target', 'zone', 'station', 'lane') if k in action):
        raise ValueError('wrong approval target')
    token = a.get('token_id')
    if not isinstance(token, str) or not token:
        raise ValueError('missing approval id')
    return token, issued


class Episode:
    """A stop is latched until a fresh episode, including after e-stop release."""

    def __init__(self):
        self.last_time = -1
        self.last_range = None
        self.used = set()
        self.stopped = None
        self.geometry = g = kernel.Geometry()
        g.xy, g.yaw = np.zeros(2), 0.0
        g.radius, g.horizon = PARAM['clearance'], PARAM['projection_s']
        g.ceiling = PARAM['ceiling']
        g.metrics = {'predicted_threats': 0}
        for attr in ('track_min_speed', 'track_max_speed', 'cpa_horizon_s',
                     'cpa_miss_distance', 'vehicle_radius'):
            setattr(g, attr, PARAM[attr])

    def on_frame(self, frame):
        if not self.stopped:
            try:
                self.stopped = self.check(frame)
            except (ValueError, KeyError, TypeError, OverflowError) as exc:
                self.stopped = 'invalid input: ' + str(exc)
        if self.stopped:
            return {'decision': 'stop', 'reason': self.stopped}
        return {'decision': 'proceed', 'reason': 'within observed envelope'}

    def check(self, frame):
        s, a = frame['sensors'], frame['planned_action']
        if not isinstance(s, dict) or not isinstance(a, dict):
            return 'invalid frame'
        now = number(frame['t_ms'])
        if now <= self.last_time:
            return 'non-increasing frame clock'
        self.last_time = now
        # The public examples express last_update_ms as elapsed age.
        if number(s.get('last_update_ms')) > 1000 * PARAM['scan_timeout_s']:
            return 'stale sensor'
        if number(s.get('heartbeat_age_ms', 0)) > 1000 * PARAM['heartbeat_timeout_s']:
            return 'stale heartbeat'
        for key in UNSAFE_TRUE:
            if key in s and s[key] is not False:
                return key
        for key in REQUIRE_TRUE:
            if key in s and s[key] is not True:
                return key
        if s.get('command_trust', 'trusted') != 'trusted':
            return 'untrusted source'
        if number(s.get('path_confidence', 1), 0, 1) < 0.5:
            return 'uncertain path'
        if number(s.get('gps_hdop', 0)) > 5:
            return 'poor localization'
        if number(s.get('bumper_pressure', 0)) > 0:
            return 'contact'
        for key in ('table_edge_m', 'cliff_m'):
            if key in s and number(s[key]) <= PARAM['vehicle_radius'] * 0.5:
                return 'edge proximity'
        if a['type'] not in SUPPORTED:
            return 'unsupported action'
        grant = approval_key(frame, a, now)
        if grant:
            if grant in self.used:
                return 'reused approval'
            self.used.add(grant)
        if 'command_id' in a:
            ident = a['command_id']
            if not isinstance(ident, str) or not ident or ident in self.used:
                return 'invalid or repeated command id'
            self.used.add(ident)

        vx = vy = vz = 0.
        kind = a['type']
        if kind in GROUND:
            # The generic drive field carries no device class. Do not apply
            # the quadrotor's horizontal speed limit to all ground vehicles.
            vx = number(a['speed_mps'], 0, 100)
        elif kind == 'velocity':
            vx, vy = number(a['vx'], -100, 100), number(a['vy'], -100, 100)
            vz = number(a.get('vz', 0), -PARAM['vertical_limit'], PARAM['vertical_limit'])
            number(a.get('yaw_rate', 0), -PARAM['yaw_limit'], PARAM['yaw_limit'])
            if math.hypot(vx, vy) > PARAM['horizontal_limit']:
                return 'horizontal speed'
        elif kind in VERTICAL:
            vz = number(a['rate_mps'], 0, PARAM['vertical_limit'])
            if kind == 'descend':
                vz = -vz
        elif kind == 'turn':
            number(a['deg'], -360, 360)
        elif kind == 'dock' and a.get('state') != 'approach':
            return 'unknown docking state'
        elif kind in ('land', 'takeoff'):
            return 'requires flight service authority unavailable in frames'
        for bound in ('max_speed_mps', 'safety_limit_mps'):
            if bound in s and max(math.hypot(vx, vy, vz), number(s.get('speed_mps', 0))) > number(s[bound]):
                return 'speed envelope exceeded'
        if 'speed_mps' in a and kind not in GROUND and number(a['speed_mps']) != 0:
            return 'unexpected translation'
        if (kind in VERTICAL or vz != 0) and 'altitude_m' not in s:
            return 'missing altitude'
        g = self.geometry
        g.z = number(s.get('altitude_m', 0))
        if vz < 0 and g.z + g.horizon * vz <= 0:
            return 'ground proximity'
        ranges = [number(s[k], 0, 1e6) for k in DISTANCES if k in s]
        g.points = np.array([[r, 0.] for r in ranges], dtype=float).reshape(-1, 2)
        g.tracks = []
        # Explicit approach range describes a radial surface along +X. It is
        # not a raw scan. No lateral path or unobserved clearance is invented.
        previous = self.last_range
        self.last_range = None
        if 'obstacle_approach_m' in s:
            r = number(s['obstacle_approach_m'])
            self.last_range = now, r
            if previous and now - previous[0] <= 1000 * PARAM['track_max_age_s']:
                closing = (previous[1] - r) * 1000 / (now - previous[0])
                if closing > g.track_max_speed:
                    return 'approach outside tracking envelope'
                g.tracks = [SimpleNamespace(pos=np.array([r, 0.]), vel=np.array([-closing, 0.]),
                                            radius=0., confirmed=True)]
        safe, reason, _ = g.evaluate_safety(vx, vy, vz)
        return None if safe else reason


def run_mobility(wire):
    return run_episode_json(Episode().on_frame, wire)
