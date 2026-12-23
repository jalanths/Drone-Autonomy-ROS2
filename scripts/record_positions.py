#!/usr/bin/env python3
"""Read-only Gazebo ground truth for compare_flights.py. Use an isolated ROS domain."""
import argparse
import csv
import time

from gazebo_msgs.msg import ModelStates
import rclpy
from rclpy.qos import qos_profile_sensor_data


MODELS = ('iris_demo', 'dyn_block_0', 'dyn_block_1', 'dyn_block_2', 'dyn_block_3')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', help='New positions.csv path')
    args = parser.parse_args()
    with open(args.output, 'x', buffering=1, newline='') as handle:
        rows = csv.writer(handle, lineterminator='\n')
        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
        observer = rclpy.create_node('baseline_observer')
        deadline = time.monotonic() + 60
        count = 0

        def record(msg):
            nonlocal count, deadline
            if not set(MODELS).issubset(msg.name):
                return
            row = [observer.get_clock().now().nanoseconds / 1e9]
            for name in MODELS:
                p = msg.pose[msg.name.index(name)].position
                row.extend((p.x, p.y, p.z))
            rows.writerow(row)
            count += 1
            deadline = time.monotonic() + 8

        observer.create_subscription(ModelStates, '/gazebo/model_states', record,
                                     qos_profile_sensor_data)
        try:
            while rclpy.ok() and time.monotonic() < deadline:
                rclpy.spin_once(observer, timeout_sec=1)
        except KeyboardInterrupt:
            pass
        finally:
            observer.destroy_node()
            rclpy.try_shutdown()
        if not count:
            raise SystemExit('No complete Gazebo model samples received')
        print(f'Saved {count} samples')


if __name__ == '__main__':
    main()
