"""Fusion timing, motion discrimination and fallback in the SITL gateway."""
import math
from unittest.mock import Mock

import numpy as np
import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan

from drone_autonomy.scan_fusion import ScanFusion
from drone_autonomy.safety_supervisor import SafetySupervisor


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-p', 'enable_scan_fusion:=true'])
    n = SafetySupervisor()
    n.wall = Mock(return_value=1.)
    n.ros_ns = Mock()
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def scan(n, i, distance, lateral=0., sensors=True, heading=0.):
    stamp = 10**10+i*50000000
    n.ros_ns.return_value = stamp
    n.wall.return_value = 1.+.05*i
    imu, odom, msg = Imu(), Odometry(), LaserScan()
    for m in (imu, odom, msg):
        m.header.stamp.sec, m.header.stamp.nanosec = divmod(stamp, 10**9)
    imu.header.frame_id = odom.child_frame_id = 'base_link'
    odom.header.frame_id = 'map'
    imu.orientation.w = math.cos(heading/2)
    imu.orientation.z = math.sin(heading/2)
    odom.pose.pose.orientation.w = 1.
    if sensors:
        n.on_imu(imu)
        n.on_odom(odom)
    msg.header.frame_id = 'laser_link'
    msg.angle_min = -math.pi
    msg.angle_increment = math.pi/180
    msg.range_min, msg.range_max = .3, 30.
    angles = np.arange(-180, 180)*math.pi/180
    valid = (np.cos(angles) > .1) & (abs(distance*np.tan(angles)-lateral) < 1.5)
    msg.ranges = np.where(valid, distance/np.cos(angles), np.inf).tolist()
    n.on_scan(msg)


def test_static_surface_partial_visibility(node):
    for i in range(32):
        scan(node, i, 4., 1.-.05*i)
        assert node.crossing_response() is None
    assert node.tracks and not node.tracks[0].confirmed


def test_crossing_retains_sidestep(node):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response().linear.y < 0


def test_loss_cancels_escape_and_expires(node):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response()
    for i in range(31, 46):
        scan(node, i, 1., sensors=False)
    assert node.expired('fusion')
    assert node.crossing_response() is None
    assert node.conflict(.5, 0.)


def test_disagreement(node):
    scan(node, 0, 3., heading=.5)
    assert not node.sensor_health['fusion']['ok']


def test_duplicate_and_regressed_samples():
    f = ScanFusion()
    for t in (1., 1., .9):
        f.add(f.imu, t, [0., .5])
    f.add(f.imu, 1.05, [float('nan'), .5])
    assert len(f.imu) == 1
    assert f.sample(f.imu, 1.1, 0)[0] == pytest.approx(.05)
    assert f.sample(f.imu, 1.3, 0) is None


def test_pose_interpolation_at_yaw_wrap():
    f = ScanFusion()
    for t, x, h in [(1., 0., 3.1), (1.1, .1, -3.1)]:
        f.add(f.imu, t, [h, 0., 0., 0.])
        f.add(f.odom, t, [x, 0., h, 0.])
    world = f.align(1.05, np.array([[2., 0.]]), np.array([.05, 0.]))
    np.testing.assert_allclose(world, [[-1.95, 0., .25]], atol=1e-6)


def test_canopy_cross_section_is_not_planar_motion():
    f = ScanFusion()
    surface = np.column_stack((np.full(20, 4.), np.linspace(-1, 1, 20), np.full(20, 4.)))
    f.reference = surface + [0.6, 0., .7]
    assert not f.moving(surface)
    f.reference = surface + [.6, 0., 0.]
    assert f.moving(surface)


def test_pitch_projects_laser_height():
    f = ScanFusion()
    f.add(f.imu, 1., [0., 0., 0., math.pi/6])
    f.add(f.odom, 1., [0., 0., 0., 4.])
    pt = f.align(1., np.array([[2., 0.]]), np.zeros(2))[0]
    np.testing.assert_allclose(pt, [math.sqrt(3)+.125, 0., 3.+.25*math.cos(math.pi/6)])


@pytest.mark.parametrize('reversing', [False, True])
def test_fresh_scans_cancel_after_stop_or_reversal(node, reversing):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response() is not None
    for i in range(31, 76):
        scan(node, i, 4.+.05*(i-30)*reversing, .5)
        response = node.crossing_response()
        if i >= 65:
            assert response is None


def test_empty_scan_cancels_face(node):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response()
    scan(node, 31, 40.)
    assert node.crossing_response() is None


def test_interrupted_face_requires_new_aligned_scan(node):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response()
    scan(node, 31, 3.95, .5, heading=.5)
    assert not node.sensor_health['fusion']['ok']
    assert node.crossing_response() is None
    scan(node, 32, 3.90, .5)
    assert node.sensor_health['fusion']['ok']
    assert node.crossing_response()


def test_reassociate_after_short_fusion_gap(node):
    for i in range(31):
        scan(node, i, 5.5-.05*i, .5)
    assert node.crossing_response()
    for i in range(31, 35):
        scan(node, i, 3.95, .5, heading=.5)
        assert node.crossing_response() is None
    scan(node, 35, 3.75, .5)
    assert node.crossing_response()


def test_straight_retreat_requires_fresh_bounded_face(node):
    node.xy = np.zeros(2)
    node.front = np.array([-4., 0.])
    node.front_time = 10.
    node.half_span = 1.5
    node.approach = np.array([1., 0.])
    node.escape = node.approach
    cloud = np.column_stack((np.full(21, -4.), np.linspace(-1., 1., 21)))
    node.frames = [(12., cloud)]
    assert node.observe_face(12.)
    assert node.front_time == 10.
    node.xy[0] = 1.1
    assert not node.observe_face(12.)
    node.xy[0] = 0.
    assert not node.observe_face(12.21)
    node.escape = np.array([0., 1.])
    assert not node.observe_face(12.)
    node.escape = node.approach
    node.frames = [(12.9, cloud)]
    assert not node.observe_face(12.9)
    node.frames = [(12., cloud - [0.3, 0.])]
    assert not node.observe_face(12.)
