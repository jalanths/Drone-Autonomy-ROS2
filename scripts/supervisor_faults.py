#!/usr/bin/env python3
"""ROS 2 transport tests. Isolated domain and per-run remaps, no vehicle."""
import os
import signal
import subprocess
import sys
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String


OUTPUT = '/mavros/setpoint_velocity/cmd_vel_unstamped'
PATHS = ['/mavros/local_position/odom', '/mavros/imu/data', '/scan', '/clock', '/costmap/costmap', '/mavros/local_position/pose',
         '/mavros/state', '/mission/heartbeat', '/mission/cmd_vel_proposed',
         OUTPUT, '/safety/status', '/safety/events']
for suffix in ('set_mode', 'cmd/arming', 'cmd/takeoff', 'cmd/land'):
    PATHS.extend(['/mavros/' + suffix, '/safety/' + suffix])


class Fixture:
    def __init__(self, prefix):
        self.node = rclpy.create_node('simulated_fcu')
        n = self.node
        self.samples = []
        self.status = ''
        self.fault = ''
        self.phase = 'ARM'
        self.state = State(connected=True, mode='GUIDED')
        self.ns = 10**10
        self.last_send = 0.
        self.pubs = {}
        for msg, path in [(Imu, '/mavros/imu/data'), (Odometry, '/mavros/local_position/odom'),
                          (State, '/mavros/state'), (Clock, '/clock'),
                          (PoseStamped, '/mavros/local_position/pose'),
                          (LaserScan, '/scan'), (OccupancyGrid, '/costmap/costmap'),
                          (String, '/mission/heartbeat'),
                          (TwistStamped, '/mission/cmd_vel_proposed')]:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.pubs[path] = n.create_publisher(msg, prefix + path,
                                                 qos if msg == OccupancyGrid else 1)
        n.create_subscription(Twist, prefix + OUTPUT,
                              lambda m: self.samples.append((time.monotonic(), m)), 20)
        n.create_subscription(String, prefix + '/safety/status',
                              lambda m: setattr(self, 'status', m.data), 1)
        self.clients = {}
        for srv, path in [(CommandBool, '/cmd/arming'), (CommandTOL, '/cmd/takeoff')]:
            n.create_service(srv, prefix + '/mavros' + path, self.accept)
            self.clients[path] = n.create_client(srv, prefix + '/safety' + path)

    def accept(self, req, res):
        res.success = True
        return res

    def publish(self):
        # Freeze /clock alone with sensors still sequencing, or freeze
        # sensor stamps too to exercise the earlier scan deadline.
        if self.fault != 'freeze_all':
            self.ns += 1 if self.fault == 'clock' else 25000000
        if self.fault == 'clock_reset' and not getattr(self, 'reset_sent', False):
            self.ns -= 10**9
            self.reset_sent = True
        clock = Clock()
        clock.clock.sec, clock.clock.nanosec = divmod(self.ns, 10**9)
        if self.fault not in ('clock', 'freeze_all'):
            self.pubs['/clock'].publish(clock)
        pose, scan, grid = PoseStamped(), LaserScan(), OccupancyGrid()
        pose.header.stamp = grid.header.stamp = scan.header.stamp = clock.clock
        pose.pose.position.z = 4.
        imu, odom = Imu(), Odometry()
        imu.header.stamp = odom.header.stamp = clock.clock
        imu.header.frame_id = odom.child_frame_id = 'base_link'
        odom.header.frame_id = 'map'
        imu.orientation.w = odom.pose.pose.orientation.w = 1.
        if self.fault != 'imu':
            self.pubs['/mavros/imu/data'].publish(imu)
        if self.fault != 'odometry':
            self.pubs['/mavros/local_position/odom'].publish(odom)
        scan.header.frame_id = 'laser_link'
        scan.angle_increment = 0.017453293
        scan.range_min, scan.range_max = .3, 30.
        scan.ranges = [1.2 if self.fault == 'obstacle' else 5.] + [float('inf')]*359
        if self.fault in ('delay', 'future'):
            scan.header.stamp = Clock().clock
            scan.header.stamp.sec, scan.header.stamp.nanosec = divmod(
                self.ns + (-10**9 if self.fault == 'delay' else 10**9), 10**9)
        elif self.fault == 'occlusion':
            scan.ranges[:72] = type(scan.ranges)('f', [float('nan')] * 72)
        elif self.fault == 'invalid_pose':
            pose.pose.position.x = float('nan')
        elif self.fault == 'pose_jump':
            pose.pose.position.y = 12.
        elif self.fault == 'noise':
            scan.ranges = [5. + ((i + self.ns//25000000) % 21 - 10)*.01 for i in range(360)]
        grid.header.frame_id = 'odom'
        grid.info.width = grid.info.height = 1
        grid.info.resolution = .5
        grid.data = [0]
        if self.fault == 'mode':
            self.state.mode = 'LOITER'
        if self.fault != 'state':
            self.pubs['/mavros/state'].publish(self.state)
        if self.fault != 'scan':
            self.pubs['/scan'].publish(scan)
        if self.fault != 'pose':
            self.pubs['/mavros/local_position/pose'].publish(pose)
        if self.fault != 'costmap':
            self.pubs['/costmap/costmap'].publish(grid)
        if self.fault != 'heartbeat':
            self.pubs['/mission/heartbeat'].publish(String(data=self.phase))
        if self.phase == 'MISSION' and self.fault != 'command':
            cmd = TwistStamped()
            cmd.header.stamp = clock.clock
            cmd.header.frame_id = 'odom'
            cmd.twist.linear.x = 4. if self.fault == 'overspeed' else .8
            self.pubs['/mission/cmd_vel_proposed'].publish(cmd)

    def wait(self, predicate, timeout=5.):
        end = time.monotonic() + timeout
        while not predicate():
            assert time.monotonic() < end, (self.status, self.samples[-1:])
            if time.monotonic() - self.last_send >= .025:
                self.last_send = time.monotonic()
                self.publish()
            rclpy.spin_once(self.node, timeout_sec=.005)

    def run(self, fault):
        self.wait(lambda: self.status == 'READY' and all(
            c.service_is_ready() for c in self.clients.values()), 10.)
        arm = self.clients['/cmd/arming'].call_async(CommandBool.Request(value=True))
        self.wait(arm.done)
        assert arm.result().success
        self.state.armed = True
        self.phase = 'TAKEOFF'
        start = time.monotonic()
        self.wait(lambda: time.monotonic()-start > .15)
        launch = self.clients['/cmd/takeoff'].call_async(CommandTOL.Request(altitude=4.))
        self.wait(launch.done)
        assert launch.result().success
        self.phase = 'MISSION'
        self.wait(lambda: len(self.samples) >= 4)
        assert self.samples[-1][1].linear.x == .8
        start = time.monotonic()
        self.fault = fault
        if fault == 'noise':
            self.wait(lambda: time.monotonic() > start + 1.)
            observed = [v for t, v in self.samples if t > start + .08]
            assert len(observed) >= 12 and all(v.linear.x == .8 for v in observed)
            return
        expected = {'delay': 'FAULT scan time', 'future': 'FAULT scan time',
                    'occlusion': 'FAULT stale scan', 'invalid_pose': 'FAULT stale pose',
                    'clock_reset': 'FAULT clock reset', 'pose_jump': 'FAULT pose discontinuity',
                    'imu': 'FAULT stale fusion', 'odometry': 'FAULT stale fusion',
                    'mode': 'RELEASED', 'state': 'RELEASED', 'obstacle': 'VETO collision',
                    'freeze_all': 'FAULT stale scan', 'overspeed': 'FAULT invalid command'}.get(fault, 'FAULT stale ' + fault)
        self.wait(lambda: self.status.startswith(expected))
        delay = time.monotonic() - start
        print(f'{fault} status latency {delay:.3f} s, {self.status}', flush=True)
        deadline = {'imu': .55, 'odometry': .55, 'freeze_all': .19, 'state': 3., 'costmap': 2., 'pose': .5, 'clock': .5,
                    'scan': .19, 'command': .35, 'heartbeat': .35}.get(fault, 0.)
        if fault in ('scan', 'freeze_all'):
            assert delay <= .25
        else:
            assert delay < deadline + .25
        # Allow in-flight DDS messages to drain, then inspect actual output.
        check = time.monotonic() + .08
        self.wait(lambda: time.monotonic() > check + .2)
        after = [v for ts, v in self.samples if ts >= check]
        if expected == 'RELEASED':
            assert not after
        else:
            assert after and all(v == Twist() for v in after)
        self.fault = ''
        check = time.monotonic() + .08
        self.wait(lambda: time.monotonic() > check + .2)
        after = [v for ts, v in self.samples if ts >= check]
        if fault == 'obstacle':
            assert after and after[-1].linear.x == .8
        else:
            assert self.status.startswith(('FAULT', 'RELEASED'))
            assert all(v == Twist() for v in after)


@pytest.mark.parametrize('fault', ['delay', 'future', 'occlusion', 'noise',
                                   'invalid_pose', 'pose_jump', 'clock_reset', 'obstacle', 'overspeed', 'heartbeat', 'command', 'scan',
                                   'pose', 'costmap', 'clock', 'freeze_all', 'mode', 'state', 'imu', 'odometry'])
def test_transport(fault):
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert os.environ.get('ROS_DOMAIN_ID') == '85'
    prefix = '/fixture_' + str(os.getpid()) + '_' + fault
    args = ['--ros-args', '-p', 'use_sim_time:=true', '-p', 'enable_scan_fusion:=true']
    for path in PATHS:
        args.extend(['-r', path + ':=' + prefix + path])
    rclpy.init(args=[])
    fixture = Fixture(prefix)
    child = subprocess.Popen([sys.executable, '-c',
                              'from drone_autonomy.safety_supervisor import main; main()', *args])
    try:
        fixture.run(fault)
    finally:
        child.send_signal(signal.SIGINT)
        child.wait(timeout=5)
        fixture.node.destroy_node()
        rclpy.shutdown()
