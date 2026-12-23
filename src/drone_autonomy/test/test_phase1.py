"""ROS 2 mission-controller regressions with a deterministic simulation clock."""
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from sensor_msgs.msg import LaserScan

from drone_autonomy.mission_avoidance_node import MissionAvoidanceNode


@pytest.fixture
def node():
    rclpy.init()
    n = MissionAvoidanceNode()
    n.clock_s = 12.0
    n.now = lambda: n.clock_s
    n.received.update(dict.fromkeys(n.timeouts, n.now()))
    n.state.connected = n.state.armed = True
    n.state.mode = 'GUIDED'
    n.pos = np.array([0., 0., 4.])
    n.pose_ok = True
    n.send_velocity = Mock()
    n.phase = 'MISSION'
    n.update_plan = Mock(return_value=None)
    yield n
    n.destroy_node()
    rclpy.shutdown()


def scan(distance=float('inf')):
    msg = LaserScan()
    msg.header.stamp.sec = 12
    msg.angle_increment = np.pi / 180.
    msg.range_min, msg.range_max = 0.3, 30.
    msg.ranges = [distance] + [float('inf')]*359
    return msg


@pytest.mark.parametrize('distance', [0.71, 0.95, 1.0])
def test_first_scan_hard_stop(node, distance):
    node.scan_cb(scan(distance))
    _, nearest = node.build_histogram()
    node.last_evade_t = node.now()
    assert node.imminent_collision(nearest)[2] == 0.


def test_retreat_corridor(node):
    nearest = np.full(node.nbins, np.inf)
    nearest[node.nbins//2] = 0.9
    blocked = np.ones(node.nbins, dtype=bool)
    assert node.proximity_response(nearest, blocked)
    assert node.status == 'PROXIMITY-HOLD'
    assert node.send_velocity.call_args.args[:2] == (0., 0.)
    blocked[4:11] = False
    assert node.proximity_response(nearest, blocked)
    vx, vy, _ = node.send_velocity.call_args.args
    assert vx < 0 and vy < 0


def test_clear_goal_cannot_cancel_active_brake(node):
    node.predict_threat = Mock(return_value=(1.57, 3., 1.))
    node.update_tracks = Mock()
    node.scan_cb(scan())
    leg = lambda: node.run_leg((20., 0.), 'wp')
    leg()
    assert node.braking and node.send_velocity.call_args.args[:2] == (0., 0.)
    node.predict_threat.return_value = None
    node.clock_s += node.brake_hold_s + 0.1
    leg()
    assert node.braking and node.update_tracks.call_count == 1
    msg = scan()
    msg.header.stamp.sec += 2
    node.scan_cb(msg)
    node.vel_enu[0] = 0.6
    leg()
    assert node.braking
    msg = scan()
    msg.header.stamp.sec += 3
    node.scan_cb(msg)
    node.vel_enu[:] = 0.
    leg()
    assert not node.braking


@pytest.mark.parametrize('key', ['scan', 'pose', 'costmap', 'state'])
def test_stale_input(node, key):
    node.received[key] -= node.timeouts[key] + 0.1
    node.main_loop()
    if key == 'state':
        assert node.phase == 'ABORTED'
        node.send_velocity.assert_not_called()
    else:
        node.received[key] = node.now()
        node.main_loop()
        assert node.phase == 'HOLD'
        node.send_velocity.assert_called_with(0., 0., 0.)


def test_frozen_and_corrupt_scan(node):
    node.scan_cb(scan())
    node.clock_s += 0.4
    node.scan_cb(scan())
    bad = scan()
    bad.header.stamp.sec += 1
    bad.ranges = [float('nan')]*360
    node.scan_cb(bad)
    assert 'scan' in node.stale_inputs()


def test_no_rearm(node):
    node.phase = 'TAKEOFF'
    node.state.armed = False
    node.main_loop()
    assert node.phase == 'ABORTED'
    node.send_velocity.assert_not_called()


def test_takeoff_timeout(node):
    node.phase = 'CLIMB'
    node.pos[2] = 0.
    node.takeoff_time = node.now() - node.takeoff_settle_s - 1
    node.main_loop()
    assert node.phase == 'ABORTED'


def test_rejected_takeoff(node):
    node.phase = 'TAKEOFF'
    node.takeoff_cli = Mock()
    future = node.takeoff_cli.call_async.return_value
    future.done.return_value = False
    node.main_loop()
    assert node.phase == 'TAKEOFF'
    future.done.return_value = True
    future.cancelled.return_value = False
    future.exception.return_value = None
    future.result.return_value = SimpleNamespace(success=False)
    node.main_loop()
    assert node.phase == 'ABORTED'
    node.takeoff_cli.call_async.assert_called_once()


def test_home_is_not_an_intermediate_breadcrumb(node):
    node.phase = 'RETRACE'
    node.breadcrumbs = [np.zeros(2), np.array([4., 0.])]
    node.retrace_index = 1
    node.pos[0] = 7.43
    node.main_loop()
    assert node.retrace_index == 0 and node.phase == 'RETRACE'
    node.pos[0] = 0.8
    node.main_loop()
    node.main_loop()
    assert node.phase == 'LAND'


@pytest.mark.parametrize('phase', ['TAKEOFF', 'CLIMB', 'MISSION', 'RETRACE', 'HOLD', 'LAND'])
def test_mode_change_silences_controller(node, phase):
    node.phase = phase
    node.state.mode = 'LOITER'
    node.main_loop()
    assert node.phase == 'ABORTED'
    node.send_velocity.assert_not_called()


def test_unavailable_takeoff(node):
    node.phase = 'TAKEOFF'
    node.takeoff_cli = Mock()
    node.takeoff_cli.service_is_ready.return_value = False
    node.main_loop()
    assert node.phase == 'ABORTED'
    node.takeoff_cli.call_async.assert_not_called()


def test_successful_takeoff_needs_height(node):
    node.phase = 'TAKEOFF'
    node.pos[2] = 0.
    node.takeoff_cli = Mock()
    future = node.takeoff_cli.call_async.return_value
    future.cancelled.return_value = False
    future.exception.return_value = None
    future.result.return_value = SimpleNamespace(success=True)
    node.main_loop()
    node.main_loop()
    assert node.phase == 'CLIMB'
    node.pos[2] = node.cruise_alt
    node.main_loop()
    assert node.phase == 'MISSION'


def test_airborne_disarm_cannot_finish_landing(node):
    node.phase = 'LANDING'
    node.state.armed = False
    node.main_loop()
    assert node.phase == 'ABORTED'


def test_landing_mode_confirmation_can_precede_service_response(node):
    node.phase = 'LAND'
    node.pending = (Mock(), node.now())
    node.state.mode = 'LAND'
    node.main_loop()
    assert node.phase == 'LANDING'
    node.send_velocity.assert_not_called()


def test_home_does_not_override_immediate_danger(node):
    node.phase = 'RETRACE'
    node.breadcrumbs = [np.zeros(2)]
    node.scan_cb(scan(0.9))
    node.main_loop()
    assert node.retrace_index == 0 and node.braking
    assert node.status in ('BACK-OFF', 'PROXIMITY-HOLD')


def test_early_broadside_retreat(node):
    before = np.full(node.nbins, np.inf)
    side = node.nbins // 4
    before[side] = 2.2
    incoming = before.copy()
    incoming[side] = 2.0
    node.update_closing_margin(10., before)
    node.update_closing_margin(10.2, incoming)
    assert node.closing_margin[side] == pytest.approx(0.7)
    blocked = np.zeros(node.nbins, dtype=bool)
    assert node.proximity_response(incoming, blocked)
    assert node.status == 'BACK-OFF' and node.send_velocity.call_args.args[1] > 0


def test_own_motion_and_stale_observations_cannot_create_lead(node):
    b = node.nbins // 2
    raw = np.full(node.nbins, np.inf)
    raw[b] = 2.1
    node.vel_enu[0] = 0.8
    node.update_closing_margin(1., raw)
    raw[b] -= 0.16
    node.update_closing_margin(1.2, raw)
    assert not node.closing_margin.any()
    node.update_closing_margin(1.2, raw)
    assert len(node.range_history) == 2
    raw[b] = 1.
    node.update_closing_margin(2., raw)
    assert not node.closing_margin.any()


def test_nearer_panic_has_priority_over_early_retreat(node):
    nearest = np.full(node.nbins, np.inf)
    nearest[0] = 0.9
    nearest[node.nbins//2] = 1.2
    node.closing_margin[node.nbins//2] = 0.7
    blocked = np.ones(node.nbins, dtype=bool)
    blocked[:5] = False
    assert node.proximity_response(nearest, blocked)
    assert node.status == 'PROXIMITY-HOLD'


@pytest.mark.parametrize('angle', [0., np.pi - .001, -np.pi + .001])
def test_finite_home_approach(node, angle):
    nearest = np.full(node.nbins, np.inf)
    i = int((angle + np.pi) / (2*np.pi/node.nbins)) % node.nbins
    nearest[i] = 8.
    blocked = np.zeros(node.nbins, dtype=bool)
    blocked[i] = True
    assert node.choose_heading(angle, blocked, nearest)[1] != 'clear'
    assert node.home_corridor_clear(angle, 3., nearest)
    assert nearest[i] == 8.
    nearest[i] = 3.4
    assert not node.home_corridor_clear(angle, 3., nearest)
    nearest[i] = np.inf
    nearest[(i + 1) % node.nbins] = 1.
    assert not node.home_corridor_clear(angle, 3., nearest)


def begin_disarm(node):
    node.phase = 'LANDING'
    node.state.mode = 'LAND'
    node.state.armed = False
    node.pos[2] = .05
    node.stamps['pose'] = 20
    node.main_loop()
    assert node.phase == 'LANDING'


def test_disarm_needs_new_ground_sample(node):
    begin_disarm(node)
    node.main_loop()
    assert node.phase == 'LANDING'
    node.stamps['pose'] += 1
    node.main_loop()
    assert node.phase == 'DONE'
    node.send_velocity.assert_not_called()


@pytest.mark.parametrize('failure', ['timeout', 'high', 'invalid', 'rearmed'])
def test_disarm_fails_closed(node, failure):
    begin_disarm(node)
    if failure == 'timeout':
        start, prior = node.landing_check
        node.landing_check = (start - 3., prior)
    elif failure == 'rearmed':
        node.state.armed = True
    else:
        node.stamps['pose'] += 1
        node.pos[2] = .6 if failure == 'high' else np.nan
    node.main_loop()
    assert node.phase == 'ABORTED'
    node.send_velocity.assert_not_called()
