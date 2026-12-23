"""Deterministic faults against the supervisor callbacks, without a simulator."""
import asyncio
import math
from unittest.mock import AsyncMock, Mock

import pytest
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from drone_autonomy.safety_supervisor import SafetySupervisor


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


@pytest.fixture
def gate():
    rclpy.init()
    n = SafetySupervisor()
    n.wall = Mock(return_value=20.)
    n.ros_ns = Mock(return_value=10**10)
    n.out.publish = Mock()
    n.on_state(State(connected=True, armed=True, mode='GUIDED'))
    n.on_heartbeat(String(data='MISSION'))
    n.on_pose(PoseStamped())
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
    yield n
    n.destroy_node()
    rclpy.shutdown()


@pytest.mark.parametrize('key', ['scan', 'pose', 'costmap', 'heartbeat', 'command', 'clock'])
def test_deadlines_are_latched(gate, key):
    gate.on_command(proposal())
    gate.out.publish.assert_called_with(proposal().twist)
    gate.receipts[key] -= gate.deadlines[key] + 0.001
    gate.tick()
    assert gate.status == 'FAULT stale ' + key
    gate.touch(key)
    gate.on_command(proposal())
    gate.tick()
    gate.out.publish.assert_called_with(Twist())
    assert gate.forwarded == 1


@pytest.mark.parametrize('fault', ['mode', 'disarm', 'disconnect', 'stale'])
def test_no_setpoints_after_authority_loss(gate, fault):
    if fault == 'stale':
        gate.receipts['state'] -= 4.
    else:
        gate.on_state(State(connected=fault != 'disconnect', armed=fault != 'disarm',
                            mode='LOITER' if fault == 'mode' else 'GUIDED'))
    gate.tick()
    gate.on_state(State(connected=True, armed=True, mode='GUIDED'))
    gate.on_command(proposal())
    gate.tick()
    assert gate.status.startswith('RELEASED')
    gate.out.publish.assert_not_called()


@pytest.mark.parametrize('fault', ['nan', 'speed', 'yaw', 'vertical', 'angular', 'past',
                                   'future', 'body'])
def test_invalid_proposal(gate, fault):
    msg = proposal()
    if fault == 'nan':
        msg.twist.linear.x = math.nan
    if fault == 'speed':
        msg.twist.linear.y = 0.9
    if fault == 'yaw':
        msg.twist.angular.z = 2.
    if fault == 'vertical':
        msg.twist.linear.z = -2.
    if fault == 'angular':
        msg.twist.angular.x = 0.5
    if fault == 'past':
        msg.header.stamp.sec -= 1
    if fault == 'future':
        msg.header.stamp.sec += 1
    if fault == 'body':
        msg.header.frame_id = 'base_link'
    gate.on_command(msg)
    assert gate.status == 'FAULT invalid command'
    gate.out.publish.assert_called_once_with(Twist())


def test_projected_collision_and_retreat(gate):
    scan = observation(1.2)
    scan.header.stamp.nanosec = 1
    gate.on_scan(scan)
    gate.on_command(proposal())
    gate.out.publish.assert_called_with(Twist())
    assert gate.rejected == 1
    gate.on_command(proposal(-0.6))
    gate.out.publish.assert_called_with(proposal(-0.6).twist)


def test_yaw_transform(gate):
    gate.yaw = math.pi/2
    scan = observation(0.95)
    scan.header.stamp.nanosec = 1
    gate.on_scan(scan)
    assert gate.conflict(0., .5)
    assert not gate.conflict(0., -.5)


def test_ceiling_keeps_lateral_escape(gate):
    gate.z = gate.ceiling
    msg = proposal()
    msg.twist.linear.z = 1.
    gate.on_command(msg)
    gate.out.publish.assert_called_with(proposal().twist)


def test_frozen_scan(gate):
    gate.wall.return_value += 0.31
    gate.on_scan(observation())
    gate.tick()
    assert gate.status == 'FAULT stale scan'


def test_corrupt_scan(gate):
    msg = observation()
    msg.ranges = [math.nan]*360
    gate.on_scan(msg)
    gate.tick()
    assert gate.status == 'FAULT stale scan'


def test_no_climb_setpoints(gate):
    gate.phase = 'CLIMB'
    gate.on_command(proposal())
    gate.out.publish.assert_not_called()


@pytest.mark.parametrize('path,phase,request_type', [
    ('cmd/takeoff', 'TAKEOFF', CommandTOL),
    ('cmd/land', 'LAND', CommandTOL),
    ('set_mode', 'SET_GUIDED', SetMode),
    ('cmd/arming', 'ARM', CommandBool)])
def test_unauthorized_service_requests(gate, path, phase, request_type):
    gate.phase = phase
    client = gate.clients_by_path[path] = Mock()
    client.service_is_ready.return_value = True
    req = request_type.Request()
    if path == 'cmd/land':
        req.latitude = 3.
    if path == 'cmd/takeoff':
        gate.sent.add('cmd/arming')
        req.altitude = 40.
    asyncio.run(gate.proxy(path)(req, request_type.Response()))
    client.call_async.assert_not_called()


def test_takeoff_proxy_once(gate):
    gate.airborne = False
    gate.sent.add('cmd/arming')
    gate.phase = 'TAKEOFF'
    client = gate.clients_by_path['cmd/takeoff'] = Mock()
    client.service_is_ready.return_value = True
    client.call_async = AsyncMock(return_value=CommandTOL.Response(success=True))
    req = CommandTOL.Request(altitude=4.)
    service = gate.proxy('cmd/takeoff')
    assert asyncio.run(service(req, CommandTOL.Response())).success
    assert not asyncio.run(service(req, CommandTOL.Response())).success
    client.call_async.assert_awaited_once()


def test_frozen_clock_despite_live_topics(gate):
    gate.wall.return_value += 1.
    for key in gate.deadlines:
        if key != 'clock':
            gate.touch(key)
    gate.tick()
    assert gate.status == 'FAULT stale clock'
    gate.out.publish.assert_called_once_with(Twist())


def test_clock_reset(gate):
    gate.ros_ns.return_value -= 10**9
    gate.tick()
    assert gate.status == 'FAULT clock reset'


def test_landing_service_timeout(gate):
    gate.landing = True
    future = Mock()
    gate.service_pending['cmd/land'] = (gate.wall() - 5, future)
    gate.tick()
    assert gate.status == 'FAULT service timeout cmd/land'
    future.cancel.assert_called_once()
    gate.out.publish.assert_called_once_with(Twist())


def test_mission_cannot_go_back_to_takeoff(gate):
    gate.on_heartbeat(String(data='CLIMB'))
    gate.tick()
    assert gate.status == 'FAULT phase regression'


def test_supervisor_loss_stops_mission():
    from drone_autonomy.mission_avoidance_node import MissionAvoidanceNode
    rclpy.init()
    mission = MissionAvoidanceNode()
    try:
        mission.main_loop = Mock()
        mission.control_tick()
        mission.main_loop.assert_not_called()
        mission.supervisor_status(String(data='READY'))
        mission.control_tick()
        mission.main_loop.assert_called_once()
        mission.phase = 'MISSION'
        mission.supervisor_seen -= 1.
        mission.control_tick()
        assert mission.phase == 'ABORTED'
        mission.main_loop.assert_called_once()
    finally:
        mission.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('age_ns,expected', [
    (-100000001, True), (-100000000, False), (-10000000, False),
    (190000000, False), (190000001, True)])
def test_timestamp_boundary(gate, age_ns, expected):
    msg = observation()
    gate.ros_ns.return_value = 11_000_000_000
    msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(
        gate.ros_ns() - age_ns, 10**9)
    gate.on_scan(msg)
    assert (gate.health() == 'FAULT scan time') == expected
