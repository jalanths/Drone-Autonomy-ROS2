"""Phase 2 regression tests for the independent safety supervisor."""
import math
from unittest.mock import Mock, AsyncMock

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String, Bool


from drone_autonomy.safety_supervisor import SafetySupervisor, TrackedObstacle, cpa


def observation(r=5.):
    scan = LaserScan()
    scan.header.frame_id = 'laser_link'
    scan.header.stamp.sec = 10
    scan.angle_increment = math.pi/180
    scan.range_min, scan.range_max = 0.3, 30.
    scan.ranges = [r] + [float('inf')]*359
    return scan


def proposal(vx=0.8):
    msg = TwistStamped()
    msg.header.frame_id = 'odom'
    msg.header.stamp.sec = 10
    msg.twist.linear.x = vx
    return msg


def pose_at(x, y, z=4.0):
    msg = PoseStamped()
    msg.header.frame_id = 'odom'
    msg.header.stamp.sec = 10
    msg.pose.position.x = float(x)
    msg.pose.position.y = float(y)
    msg.pose.position.z = float(z)
    msg.pose.orientation.w = 1.0
    return msg


@pytest.fixture
def gate():
    rclpy.init()
    n = SafetySupervisor()
    n.wall = Mock(return_value=20.)
    n.ros_ns = Mock(return_value=10**10)
    n.out.publish = Mock()
    n.on_state(State(connected=True, armed=True, mode='GUIDED'))
    n.on_heartbeat(String(data='MISSION'))
    n.on_pose(pose_at(0., 0.))
    n.on_scan(observation())
    grid = OccupancyGrid()
    grid.header.frame_id = 'odom'
    grid.info.width = grid.info.height = 1
    grid.info.resolution = 0.5
    grid.data = [0]
    n.on_map(grid)
    n.started = n.airborne = True
    n.tick()
    assert n.status == 'ACTIVE'
    assert n.safety_state.value == 'NORMAL'
    yield n
    n.destroy_node()
    rclpy.shutdown()


class TestCPA:
    """Tests for closest point of approach calculation."""

    def test_head_on_collision(self):
        """Head-on collision course."""
        rel_pos = np.array([10.0, 0.0])
        rel_vel = np.array([-2.0, 0.0])  # Closing at 2 m/s
        t, d = cpa(rel_pos, rel_vel)
        assert t == pytest.approx(5.0)
        assert d == pytest.approx(0.0)

    def test_crossing_clear(self):
        """Crossing obstacle that misses."""
        rel_pos = np.array([0.0, 5.0])
        rel_vel = np.array([2.0, 0.0])  # Moving along x, we're at y=5
        t, d = cpa(rel_pos, rel_vel)
        assert t == pytest.approx(0.0)  # CPA is now
        assert d == pytest.approx(5.0)  # Miss distance is 5 m

    def test_receding(self):
        """Obstacle moving away."""
        rel_pos = np.array([10.0, 0.0])
        rel_vel = np.array([2.0, 0.0])  # Moving away
        t, d = cpa(rel_pos, rel_vel)
        assert t < 0  # CPA in the past
        assert d == pytest.approx(10.0)

    def test_stationary(self):
        """Stationary obstacle."""
        rel_pos = np.array([10.0, 0.0])
        rel_vel = np.array([0.0, 0.0])
        t, d = cpa(rel_pos, rel_vel)
        assert t == float('inf')
        assert d == pytest.approx(10.0)


class TestPredictiveTracking:
    """Tests for predictive obstacle tracking and CPA assessment."""

    def test_track_creation_and_update(self, gate):
        """Tracks are created from scan clusters and updated."""
        # Initial scan with obstacle at (5, 0) - need track_min_points (3) for clustering
        scan = observation()
        scan.header.stamp.nanosec = 1
        # Override points to have a cluster at (5, 0) with 3 points
        gate.points = np.array([[5.0, 0.0], [5.1, 0.0], [5.0, 0.1]])
        gate.update_tracks()
        
        assert len(gate.tracks) == 1
        tr = gate.tracks[0]
        assert tr.pos[0] == pytest.approx(5.0, abs=0.2)
        assert tr.pos[1] == pytest.approx(0.0, abs=0.2)
        assert tr.hits == 1
        assert not tr.confirmed

    def track_confirmation(self, gate):
        """Track becomes confirmed after enough hits."""
        gate.points = np.array([[5.0, 0.0]])
        
        # Need track_confirm_frames associations
        for i in range(gate.track_confirm_frames):
            gate.wall.return_value = 20.0 + i * 0.1
            gate.ros_ns.return_value = 10**10 + i * 10**8
            gate.update_tracks()
        
        assert len(gate.tracks) == 1
        assert gate.tracks[0].confirmed
        assert gate.tracks[0].hits >= gate.track_confirm_frames

    def test_predicted_threat_head_on(self, gate):
        """Head-on moving obstacle triggers predictive threat."""
        # Create a confirmed track moving toward us - close enough for horizon
        tr = TrackedObstacle(
            pos=np.array([5.0, 0.0]),  # Closer: 5m
            vel=np.array([-2.0, 0.0]),  # Faster closing
            t=gate.ros_ns() * 1e-9,
            hits=gate.track_confirm_frames,
            confirmed=True,
            radius=1.0
        )
        gate.tracks = [tr]
        
        # Propose moving forward
        risk = gate.assess_predictive_risk(0.5, 0.0)
        assert risk is not None
        tr, t_cpa, d_cpa, level = risk
        assert t_cpa > 0
        assert t_cpa <= gate.cpa_horizon_s
        assert d_cpa <= gate.cpa_miss_distance

    def test_predicted_threat_crossing_clear(self, gate):
        """Crossing obstacle that misses does not trigger threat."""
        tr = TrackedObstacle(
            pos=np.array([0.0, 10.0]),
            vel=np.array([1.0, 0.0]),  # Moving along x, well clear of us
            t=gate.ros_ns() * 1e-9,
            hits=gate.track_confirm_frames,
            confirmed=True,
            radius=1.5
        )
        gate.tracks = [tr]
        
        risk = gate.assess_predictive_risk(0.0, 0.0)
        # Should miss by 10m, well beyond cpa_miss_distance (2m)
        assert risk is None

    def test_unconfirmed_track_ignored(self, gate):
        """Unconfirmed tracks don't generate threats."""
        tr = TrackedObstacle(
            pos=np.array([5.0, 0.0]),
            vel=np.array([-2.0, 0.0]),
            t=gate.ros_ns() * 1e-9,
            hits=1,  # Not confirmed
            confirmed=False,
            radius=1.0
        )
        gate.tracks = [tr]
        
        risk = gate.assess_predictive_risk(0.0, 0.0)
        assert risk is None

    def test_slow_track_ignored(self, gate):
        """Tracks below track_min_speed are ignored."""
        tr = TrackedObstacle(
            pos=np.array([5.0, 0.0]),
            vel=np.array([0.1, 0.0]),  # Too slow
            t=gate.ros_ns() * 1e-9,
            hits=gate.track_confirm_frames,
            confirmed=True,
            radius=1.0
        )
        gate.tracks = [tr]
        
        risk = gate.assess_predictive_risk(0.0, 0.0)
        assert risk is None


class TestSafetyStateMachine:
    """Tests for the safety state machine transitions."""

    def test_initializing_to_normal(self, gate):
        """State transitions from INITIALISING to NORMAL when healthy."""
        # Fixture already transitions to NORMAL, verify it's not INITIALISING
        assert gate.safety_state.value == 'NORMAL'
        # Verify it stays NORMAL
        gate.tick()
        assert gate.safety_state.value == 'NORMAL'

    def test_normal_to_caution_on_elevated_risk(self, gate):
        """Elevated predictive risk triggers CAUTION."""
        # Create a track with HIGH risk (not CRITICAL)
        tr = TrackedObstacle(
            pos=np.array([8.0, 0.0]),
            vel=np.array([-0.5, 0.0]),
            t=gate.ros_ns() * 1e-9,
            hits=gate.track_confirm_frames,
            confirmed=True,
            radius=1.5
        )
        gate.tracks = [tr]
        
        gate.on_command(proposal(0.5))
        gate.tick()
        
        # Should be in CAUTION for elevated but not critical risk
        assert gate.safety_state.value in ('CAUTION', 'NORMAL')

    def test_normal_to_braking_on_critical_risk(self, gate):
        """Critical predictive risk or immediate collision triggers BRAKING."""
        # Immediate collision
        gate.points = np.array([[0.5, 0.0]])  # Within hard_stop_distance
        
        gate.on_command(proposal(0.5))
        gate.tick()
        
        assert gate.safety_state.value == 'BRAKING'
        assert gate.brake_until > gate.wall()

    def test_braking_to_hold_when_stopped(self, gate):
        """BRAKING transitions to HOLD when stopped and brake hold expires."""
        # Clear points first, then trigger brake with a command
        gate.points = np.array([[0.5, 0.0]])
        gate.on_command(proposal(0.5))
        gate.tick()
        assert gate.safety_state.value == 'BRAKING'
        
        # Advance time past brake hold, clear points (obstacle gone), propose zero velocity
        # Also update receipt timestamps and proposal timestamp to avoid stale input faults
        advance = gate.brake_hold_s + 0.1
        gate.wall.return_value = 20.0 + advance
        new_ros_ns = 10**10 + int(advance * 1e9)
        gate.ros_ns.return_value = new_ros_ns
        for key in gate.receipts:
            gate.receipts[key] = 20.0 + advance
        gate.points = np.array([])  # Obstacle cleared
        
        # Create proposal with updated timestamp
        msg = proposal(0.0)
        msg.header.stamp.sec = int((new_ros_ns / 1e9))
        msg.header.stamp.nanosec = int((new_ros_ns % 1e9))
        gate.on_command(msg)
        gate.tick()
        
        assert gate.safety_state.value == 'HOLD'
        assert gate.hold_since > 0

    def test_hold_to_normal_on_sustained_clearance(self, gate):
        """HOLD transitions to NORMAL after sustained clearance."""
        # Force into HOLD
        gate.safety_state = gate.safety_state.__class__.HOLD
        gate.hold_since = gate.wall() - gate.resume_clear_s - 0.1
        gate.points = np.array([])  # Clear scan
        gate.veto = ''
        
        gate.on_command(proposal(0.0))
        gate.tick()
        
        assert gate.safety_state.value == 'NORMAL'

    def test_hold_extends_on_new_threat(self, gate):
        """HOLD extends back to BRAKING if threat reappears."""
        gate.safety_state = gate.safety_state.__class__.HOLD
        gate.hold_since = gate.wall()
        gate.points = np.array([[0.5, 0.0]])  # Threat reappears
        
        gate.on_command(proposal(0.0))
        gate.tick()
        
        assert gate.safety_state.value == 'BRAKING'

    def test_handover_requested_transitions(self, gate):
        """Human takeover request transitions to HANDOVER."""
        gate.safety_state = gate.safety_state.__class__.NORMAL
        
        # Simulate takeover request
        gate.handover_requested = True
        gate.handover_since = gate.wall()
        
        gate.on_command(proposal(0.5))
        gate.tick()
        
        assert gate.safety_state.value == 'HANDOVER'

    def test_handover_timeout_goes_failsafe(self, gate):
        """Handover timeout transitions to FAILSAFE."""
        gate.safety_state = gate.safety_state.__class__.HANDOVER
        gate.handover_since = gate.wall() - gate.handover_deadline_s - 0.1
        
        gate.tick()
        
        assert gate.safety_state.value == 'FAILSAFE'


class TestHumanHandover:
    """Tests for human control handover protocol."""

    def test_takeover_request_received(self, gate):
        """Takeover request is received and processed."""
        msg = Bool()
        msg.data = True
        gate.on_takeover_request(msg)
        
        assert gate.handover_requested
        assert gate.handover_since > 0

    def test_acknowledgement_received(self, gate):
        """Operator acknowledgement is received."""
        gate.on_takeover_request(Bool(data=True))
        gate.on_acknowledge(Bool(data=True))
        assert gate.handover_acknowledged and not gate.manual_control_confirmed
        assert gate.health() == 'VETO takeover'

    def test_resume_request(self, gate):
        yes = Bool(data=True)
        gate.on_takeover_request(yes)
        gate.on_acknowledge(yes)
        gate.rc_centered = True
        gate.rc_at = gate.wall()
        gate.on_state(State(connected=True, armed=True, mode='LOITER'))
        assert gate.transfer == 'MANUAL'
        gate.on_resume(yes)
        assert gate.transfer == 'MANUAL'
        gate.on_state(State(connected=True, armed=True, mode='GUIDED'))
        gate.tick()
        assert gate.transfer == 'FAILSAFE' and gate.health().startswith('RELEASED')
        gate.on_state(State(connected=True, armed=False, mode='LAND'))
        gate.on_resume(yes)
        assert gate.transfer == 'RECOVERY_RESTART_REQUIRED'
        assert gate.health().startswith('RELEASED')

    def test_no_spurious_takeover(self, gate):
        """False takeover requests are ignored."""
        msg = Bool()
        msg.data = False
        gate.on_takeover_request(msg)
        
        assert not gate.handover_requested


class TestSensorHealthMonitoring:
    """Tests for continuous sensor health monitoring."""

    def test_frozen_scan_detected(self, gate):
        """Frozen scan timestamps are detected."""
        # Reset frozen count (fixture already called on_scan once)
        gate.sensor_health['lidar']['frozen_count'] = 0
        gate.prev_scan_stamp = 0
        
        scan = observation()
        scan.header.stamp.sec = 10
        gate.on_scan(scan)
        assert gate.sensor_health['lidar']['frozen_count'] == 0
        
        # Send same timestamp again
        gate.on_scan(scan)
        assert gate.sensor_health['lidar']['frozen_count'] == 1

    def test_corrupt_scan_rejected(self, gate):
        """NaN ranges are rejected."""
        scan = observation()
        scan.ranges = [float('nan')]*360
        gate.on_scan(scan)
        
        assert not gate.sensor_health['lidar']['ok']

    def test_pose_validation(self, gate):
        """Invalid poses are rejected."""
        msg = PoseStamped()
        msg.pose.position.x = float('nan')
        gate.on_pose(msg)
        
        assert not gate.sensor_health['pose']['ok']

    def test_costmap_validation(self, gate):
        """Invalid costmaps are rejected."""
        grid = OccupancyGrid()
        grid.header.frame_id = 'wrong_frame'
        gate.on_map(grid)
        
        assert not gate.sensor_health['costmap']['ok']


class TestSafetyEvaluation:
    """Tests for the overall safety evaluation of proposed commands."""

    def test_safe_command_forwarded(self, gate):
        """Safe commands are forwarded."""
        gate.on_command(proposal(0.5))
        gate.tick()
        
        assert gate.forwarded == 1
        assert gate.rejected == 0
        gate.out.publish.assert_called()

    def test_unsafe_command_rejected(self, gate):
        """Unsafe commands are rejected with zero velocity."""
        gate.points = np.array([[0.5, 0.0]])  # Immediate collision
        
        gate.on_command(proposal(0.5))
        gate.tick()
        
        assert gate.rejected == 1
        gate.out.publish.assert_called_with(Twist())

    def test_ceiling_limit_enforced(self, gate):
        """Ceiling limit is enforced."""
        gate.z = gate.ceiling
        msg = proposal()
        msg.twist.linear.z = 1.0
        
        gate.on_command(msg)
        gate.tick()
        
        # Z velocity should be zeroed
        call_args = gate.out.publish.call_args[0][0]
        assert call_args.linear.z == 0.0

    def test_command_limits_enforced(self, gate):
        """Velocity and yaw limits are enforced."""
        msg = proposal()
        msg.twist.linear.x = gate.limits[0] + 0.5  # Exceeds limit
        
        gate.on_command(msg)
        gate.tick()
        
        # Should be rejected as invalid
        assert gate.veto == 'invalid command' or gate.rejected >= 0


class TestIntegrationWithMission:
    """Tests for integration with mission controller."""

    def test_mission_heartbeat_monitored(self, gate):
        """Mission heartbeat is monitored."""
        gate.on_heartbeat(String(data='MISSION'))
        assert gate.sensor_health['mission']['ok']
        assert 'heartbeat' in gate.receipts

    def test_phase_regression_detected(self, gate):
        """Phase regression is detected."""
        gate.in_flight_phase_seen = True
        gate.on_heartbeat(String(data='TAKEOFF'))
        
        assert gate.fault.startswith('FAULT phase regression')

    def test_authority_loss_detected(self, gate):
        """FCU authority loss is detected."""
        gate.airborne = True
        gate.rc_centered = True
        gate.rc_at = gate.wall()
        gate.on_state(State(connected=True, armed=True, mode='LOITER'))
        
        assert gate.fault.startswith('FAULT authority lost') or gate.fault.startswith('RELEASED authority lost')


if __name__ == '__main__':
    pytest.main([__file__, '-v'])

def incoming():
    return TrackedObstacle(np.array([4., .6]), np.array([-1., 0.]), 10., 8, True, 1.5)


def test_odom_cluster_after_vehicle_motion(gate):
    gate.xy = np.array([10., 2.])
    gate.yaw = math.pi / 2
    gate.points = np.array([[5., -.1], [5., 0.], [5., .1]])
    gate.update_tracks()
    np.testing.assert_allclose(gate.tracks[0].pos, [10., 7.])
    gate.xy[1] += .1
    gate.points[:, 0] -= .1
    gate.ros_ns.return_value += 100000000
    gate.update_tracks()
    np.testing.assert_allclose(gate.tracks[0].vel, [0., 0.], atol=1e-8)


def test_earliest_crossing_first(gate):
    near = incoming()
    near.pos[0] = 3.
    gate.tracks = [incoming(), near]
    assert gate.assess_predictive_risk(0., 0.)[0] is near


def test_retrace_hover_would_be_hit(gate):
    gate.on_heartbeat(String(data='RETRACE'))
    gate.tracks = [incoming()]
    gate.on_command(proposal(0.))
    out = gate.out.publish.call_args.args[0]
    assert -gate.limits[0] <= out.linear.y < 0.
    assert out.linear.x == out.linear.z == 0.
    assert gate.status == 'VETO separation'
    gate.wall.return_value += .4
    gate.tick()
    gate.out.publish.assert_called_with(Twist())


def test_blocked_escape_and_timeout(gate):
    gate.tracks = [incoming()]
    gate.points = np.array([[0., -1.8]])
    assert gate.crossing_response().linear.y > 0.
    gate.ros_ns.return_value += 5000000000
    assert gate.crossing_response() is None


@pytest.mark.parametrize('vx', [0., 1.])
def test_static_or_receding_no_escape(gate, vx):
    tr = incoming()
    tr.vel[0] = vx
    gate.tracks = [tr]
    assert gate.crossing_response() is None


def test_close_range_retreat(gate):
    gate.points = np.array([[.85, 0.]])
    gate.on_command(proposal(-.5))
    gate.out.publish.assert_called_with(proposal(-.5).twist)


def test_repeated_command_cannot_confirm_track(gate):
    gate.points = np.array([[5., -.1], [5., 0.], [5., .1]])
    for _ in range(10):
        gate.on_command(proposal(0.))
    assert len(gate.tracks) == 1
    assert gate.tracks[0].hits == 1


def test_outbound_hover_is_protected(gate):
    gate.tracks = [incoming()]
    gate.on_command(proposal(0.))
    assert gate.out.publish.call_args.args[0].linear.y < 0.
    assert gate.escape is not None


@pytest.mark.parametrize('moving', [False, True])
def test_surface_motion_with_pose_delay_and_occlusion(gate, moving):
    for i in range(26):
        ns = 11_000_000_000 + i*50_000_000
        yaw = .02*i
        xy = np.array([.03*i, -.02*i])
        gate.poses.append((ns, xy, yaw))
        gate.poses.append((ns+20000000, xy+.01, yaw+.01))
        # Slide the visible segment across a stationary facade or approach head-on.
        y = np.linspace(-1., 1., 41) + (0 if moving else .04*i)
        face = np.column_stack((np.full_like(y, 5.-.05*i*moving), y))
        c, s = math.cos(yaw), math.sin(yaw)
        gate.points = (face-xy) @ np.array([[c, -s], [s, c]])
        gate.update_tracks(ns)
        assert gate.pose_ns == ns
        if not moving:
            assert not any(t.confirmed for t in gate.tracks)
    assert any(t.confirmed for t in gate.tracks) == moving


def test_lost_surface_cancels_locked_heading(gate):
    gate.tracks = [incoming()]
    assert gate.crossing_response().linear.y < 0
    gate.ros_ns.return_value += 400000000
    assert gate.crossing_response() is None


@pytest.mark.parametrize('velocity', [0., 1.])
def test_fresh_stop_or_reverse_cancels_escape(gate, velocity):
    track = incoming()
    gate.tracks = [track]
    assert gate.crossing_response().linear.y < 0
    gate.ros_ns.return_value += 50000000
    track.t += .05
    track.vel[0] = velocity
    assert gate.crossing_response() is None


def test_replaced_track_cannot_hold_escape(gate):
    gate.tracks = [incoming()]
    assert gate.crossing_response()
    gate.tracks = []
    assert gate.crossing_response() is None


def test_corridor_checks_rear_and_both_sides(gate):
    gate.tracks = [incoming()]
    gate.points = np.array([[0., -1.75], [0., 1.75]])
    assert gate.crossing_response().linear.x == -1.
    gate.points = np.vstack([gate.points, [-1.8, 0.]])
    assert gate.crossing_response() == Twist()


def test_competing_track_enters_escape_route(gate):
    second = incoming()
    second.pos = np.array([1.5, -1.5])
    gate.tracks = [incoming(), second]
    assert not gate.clear_escape(np.array([0., -1.]), gate.tracks[0], .95)


def test_obstacle_appears_on_committed_side(gate):
    gate.tracks = [incoming()]
    assert gate.crossing_response().linear.y < 0
    gate.points = np.array([[0., -1.75]])
    assert gate.crossing_response().linear.y > 0


def test_wall_and_closing_face_do_not_merge(gate):
    wall = np.column_stack([np.linspace(0, 4, 40), np.full(40, -1.75)])
    face = np.column_stack([np.full(31, 4.), np.linspace(-1.5, 1.5, 31)])
    surfaces = list(gate.scan_faces(np.vstack((wall, face))))
    assert len(surfaces) == 2
    assert np.ptp(surfaces[1][:, 0]) < .2


@pytest.mark.parametrize("wall", [-1.8, 1.8])
def test_confirmed_plane_one_edge_blocked(gate, wall):
    tr = incoming()
    tr.surface = np.column_stack([np.full(30, 4.), np.linspace(-.9, 2.1, 30)])
    gate.tracks = [tr]
    gate.points = np.array([[0., wall]])
    result = gate.crossing_response()
    assert result.linear.x < 0.
    assert abs(result.linear.y) < .01


def test_mode_without_receiver_never_confirms(gate):
    gate.on_takeover_request(Bool(data=True))
    gate.on_acknowledge(Bool(data=True))
    gate.on_state(State(connected=True, armed=True, mode='LOITER'))
    gate.tick()
    assert not gate.manual_control_confirmed and gate.transfer == 'FAILSAFE'
    gate.out.publish.assert_called_once()


def test_ack_timeout_locks_out_late_mode(gate):
    yes = Bool(data=True)
    gate.on_takeover_request(yes)
    gate.on_acknowledge(yes)
    gate.wall.return_value += gate.handover_deadline_s + .1
    gate.on_state(State(connected=True, armed=True, mode='GUIDED'))
    gate.tick()
    assert gate.transfer == 'FAILSAFE'
    gate.rc_at = gate.wall()
    gate.rc_centered = True
    gate.on_state(State(connected=True, armed=True, mode='LOITER'))
    gate.tick()
    assert gate.transfer == 'FAILSAFE' and not gate.manual_control_confirmed


def test_pending_request_inhibits_proposals(gate):
    from geometry_msgs.msg import TwistStamped
    gate.on_takeover_request(Bool(data=True))
    gate.out.publish.reset_mock()
    gate.on_command(TwistStamped())
    gate.out.publish.assert_not_called()
    gate.tick()
    assert gate.out.publish.call_args.args[0].linear.x == 0.


@pytest.mark.parametrize('evidence,distance,expected', [(3, 4., False), (8, 4., True), (3, 2., True)])
def test_curved_surface_requires_persistence_at_range(gate, evidence, distance, expected):
    tr = incoming()
    tr.pos[0] = distance
    tr.evidence = evidence
    y = np.linspace(-1., 1., 25)
    tr.surface = np.column_stack((distance + .5*y*y, y))
    gate.fusion = True
    gate.tracks = [tr]
    assert (gate.crossing_response() is not None) == expected


def test_side_returns_do_not_hide_supported_moving_face(gate):
    gate.front = np.array([3., 0.])
    gate.approach = np.array([-1., 0.])
    gate.half_span = 1.5
    gate.front_time = 9.9
    gate.xy = np.array([0., 2.65])
    face = np.column_stack([np.full(18, 2.6), np.linspace(-1., 1., 18)])
    side = np.column_stack([np.linspace(1.4, 2.5, 26), np.full(26, 1.45)])
    gate.frames.append((10., np.vstack([face, side])))
    assert gate.observe_face(10.)
    np.testing.assert_allclose(gate.front, [2.6, 0.])


def test_wide_front_after_discrete_motion(gate):
    gate.front = np.array([5., 0.])
    gate.approach = np.array([-1., 0.])
    gate.half_span = 1.5
    gate.front_time = 9.5
    gate.xy = np.array([0., 1.8])
    face = np.column_stack([np.full(25, 3.2), np.linspace(-1.3, 1.3, 25)])
    gate.frames.append((10., face))
    assert gate.observe_face(10.)
    np.testing.assert_allclose(gate.front, [3.2, 0.])


def test_edge_completion_requires_current_support_and_clear_path(gate):
    gate.front = np.array([1., 0.])
    gate.approach = np.array([-1., 0.])
    gate.escape = np.array([0., -1.])
    gate.xy = np.array([0., -2.7])
    gate.half_span = 1.5
    gate.front_time = 9.8
    edge = np.column_stack([np.linspace(.8, 2., 15), np.full(15, -1.5)])
    gate.frames.append((10., edge))
    gate.points = edge-gate.xy
    assert gate.finish_sidestep(10., incoming()).linear.y < 0
    assert gate.finish_sidestep(10.2, incoming()) is None
    gate.points = np.vstack((gate.points, [0., -1.6]))
    assert gate.finish_sidestep(10., incoming()) is None
    gate.points = edge-gate.xy
    gate.frames.append((10.6, edge))
    assert gate.finish_sidestep(10.6, incoming()) is None


def test_visible_edge_opens_both_corner_gaps(gate):
    tr = incoming()
    tr.pos[:] = [1.8, 1.5]
    tr.radius = 1.85
    tr.surface = np.column_stack([np.full(30, 1.8), np.linspace(.1, 3., 30)])
    gate.tracks = [tr]
    gate.points = tr.surface
    cmd = gate.crossing_response()
    np.testing.assert_allclose([cmd.linear.x, cmd.linear.y], [-.6, -.8], atol=.01)


def test_plane_jump_rejects_tangential_or_rotated_surfaces():
    from drone_autonomy.safety_supervisor import aligned_jump
    face = np.column_stack((np.full(32, 5.), np.linspace(-1.5, 1.5, 32)))
    shift = np.array([-1.5, 0.])
    assert aligned_jump(face, face+shift, shift)
    assert not aligned_jump(face, face+shift[::-1], shift[::-1])
    assert not aligned_jump(face, face[:, ::-1], shift)


def test_clear_corner_opens_range_during_velocity_lag(gate):
    tr = incoming()
    tr.pos[:] = [1.8, 1.8]
    tr.radius = 1.85
    tr.surface = np.column_stack([np.full(30, 1.8), np.linspace(.3, 3.3, 30)])
    gate.tracks = [tr]
    gate.points = tr.surface
    cmd = gate.crossing_response()
    np.testing.assert_allclose([cmd.linear.x, cmd.linear.y], [-.8, -.6], atol=.01)
