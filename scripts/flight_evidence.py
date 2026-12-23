"""Passive observer. Receipt times are not command acknowledgements."""
import csv
import signal
import sys
import time
from pathlib import Path

import rclpy
from gazebo_msgs.msg import ContactsState
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from mavros_msgs.msg import State
from rclpy.qos import qos_profile_sensor_data as qos
from std_msgs.msg import String


def main():
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('flight_evidence')
    output = '/mavros/setpoint_velocity/cmd_vel_unstamped'
    # SIGTERM may interrupt DDS while it owns a lock. Defer ROS teardown
    # until the executor has returned and the writer can close normally.
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, request_stop)
    with Path(sys.argv[1]).open('x', buffering=1) as file:
        writer = csv.writer(file)
        writer.writerow(['sim_ns', 'wall_s', 'event', 'x_or_data', 'y', 'z'])

        def emit(event, *v):
            writer.writerow([node.get_clock().now().nanoseconds, time.monotonic(), event, *v])

        def vector(event, v):
            emit(event, v.x, v.y, v.z)

        def contacts(msg):
            names = [c.collision1_name+' '+c.collision2_name for c in msg.states]
            emit('bumper', msg.header.frame_id, '|'.join(n for n in names if 'iris' in n))

        for kind, topic, callback in [
            (PoseStamped, '/mavros/local_position/pose', lambda m: vector('pose', m.pose.position)),
            (TwistStamped, '/mavros/local_position/velocity_local', lambda m: vector('measured', m.twist.linear)),
            (TwistStamped, '/mission/cmd_vel_proposed', lambda m: vector('proposal', m.twist.linear)),
            (Twist, output, lambda m: vector('published', m.linear)),
            (State, '/mavros/state', lambda m: emit('fcu', m.mode, m.armed, m.connected)),
            (String, '/mission/heartbeat', lambda m: emit('phase', m.data)),
            (String, '/safety/status', lambda m: emit('status', m.data)),
            (ContactsState, '/experiment/city_contacts', contacts),
        ]:
            node.create_subscription(kind, topic, callback, qos)
        node.create_timer(2., lambda: emit('publishers', *[
            p.node_name for p in node.get_publishers_info_by_topic(output)]))
        try:
            while not stopping and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
        except rclpy.executors.ExternalShutdownException:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
