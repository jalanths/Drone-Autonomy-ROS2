#!/usr/bin/env python3
"""Start a dedicated headless SITL flight and interrupt only its own mission node."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import tempfile
import time

from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan


ROOT = Path(__file__).resolve().parents[1]
OUTPUT = '/mavros/setpoint_velocity/cmd_vel_unstamped'


def interrupt(directory, driver, target):
    log = (directory / 'autonomy.log').read_text()
    match = re.search(rf'\[{target}-\d+\]: process started with pid \[(\d+)\]', log)
    if not match or 'MISSION START' not in log:
        raise RuntimeError('No running mission found in this trial')
    pid = int(match[1])
    fd = os.pidfd_open(pid)
    try:
        proc = Path('/proc') / str(pid)
        parent = int((proc / 'stat').read_text().split()[3])
        grandparent = int(Path(f'/proc/{parent}/stat').read_text().split()[3])
        executable = ROOT / 'install/drone_autonomy/lib/drone_autonomy' / target
        if (driver.poll() is not None or grandparent != driver.pid
                or bytes(executable) not in (proc / 'cmdline').read_bytes().split(b'\0')):
            raise RuntimeError('Refusing to interrupt a process outside this launch')
        when = time.monotonic()
        signal.pidfd_send_signal(fd, signal.SIGTERM)
        return when
    finally:
        os.close(fd)


def observe(node, directory, driver, target):
    from handover_trial import Pilot
    exercise = target in ('keyboard','recovery')
    if exercise:
        from operator_recovery import Recovery as Pilot
    pilot = Pilot(node, target) if target in ('pilot', 'silent', 'ack_only', 'keyboard', 'recovery') else None
    poses, commands, statuses = [], [], []
    sim_ns = lambda: node.get_clock().now().nanoseconds

    def models(msg):
        if 'iris_demo' in msg.name:
            i = msg.name.index('iris_demo')
            p = msg.pose[i].position
            v = msg.twist[i].linear
            poses.append((time.monotonic(), sim_ns(), p.x, p.y, p.z, math.hypot(v.x, v.y)))

    def command(m):
        commands.append((time.monotonic(), sim_ns(), m.linear.x, m.linear.y, m.linear.z,
                         m.angular.z))

    node.create_subscription(ModelStates, '/gazebo/model_states', models, qos_profile_sensor_data)
    node.create_subscription(Twist, OUTPUT, command, 20)
    node.create_subscription(String, '/safety/status',
                             lambda m: statuses.append((time.monotonic(), sim_ns(), m.data)), 10)
    from nav2_msgs.srv import ManageLifecycleNodes
    lifecycle = node.create_client(ManageLifecycleNodes, '/lifecycle_manager_costmap/manage_nodes')
    discovered = None
    startup = None
    start = time.monotonic()
    fired = None
    countdown_start = None
    countdown_value = None
    if target in ('scan', 'pilot', 'silent', 'ack_only', 'keyboard', 'recovery'):
        relay = node.create_publisher(LaserScan, '/phase22/relay_scan', qos_profile_sensor_data)
        node.create_subscription(LaserScan, '/scan',
                                 lambda m: relay.publish(m) if fired is None else None,
                                 qos_profile_sensor_data)
    while driver.poll() is None and time.monotonic()-start < (260 if exercise else 165):
        rclpy.spin_once(node, timeout_sec=.05)
        if startup is None and lifecycle.service_is_ready():
            if discovered is None:
                discovered = time.monotonic()
            elif time.monotonic() - discovered > 3:
                startup = lifecycle.call_async(ManageLifecycleNodes.Request(command=0))
        if fired is not None:
            if pilot:
                pilot.step()
            if (exercise and pilot.done) or time.monotonic()-fired >= (100 if exercise else 8 if pilot else 12):
                break
        elif (poses and commands and statuses and statuses[-1][-1] == 'ACTIVE'
              and 4 < poses[-1][2] < 10 and poses[-1][4] > 3.6 and poses[-1][-1] > .55
              and math.hypot(*commands[-1][2:4]) > .55):
            if [x.node_name for x in node.get_publishers_info_by_topic(OUTPUT)] != ['safety_supervisor']:
                raise RuntimeError('Unexpected command publishers')
            if target == 'keyboard':
                if countdown_start is None:
                    countdown_start = time.monotonic()
                left = 5 - int(time.monotonic()-countdown_start)
                if left > 0:
                    if left != countdown_value:
                        print(f"\a\033[1;33m  PREPARE  {left}  ...  wait for RED before SPACE\033[0m", flush=True)
                        countdown_value = left
                    continue
            fired = time.monotonic() if target in ('scan', 'pilot', 'silent', 'ack_only', 'keyboard', 'recovery') else interrupt(directory, driver, target)
    for name, data in [('motion', poses), ('outputs', commands), ('statuses', statuses)]:
        with (directory / (name + '.csv')).open('w') as f:
            csv.writer(f).writerows(data)
    if fired is None:
        raise RuntimeError('No qualifying cruise window')
    before = [p for p in poses if p[0] <= fired][-1]
    after = [p for p in poses if p[0] > fired]
    if pilot:
        return pilot.verify(directory, fired, poses, commands)
    if target == 'safety_supervisor':
        post = [c for c in commands if c[0] > fired+.1]
        result = dict(target=target, initial_speed_mps=before[-1],
                      late_commands=len(post), final_speed_mps=after[-1][-1],
                      final_z_m=after[-1][4], settled_wall_s=None,
                      peak_displacement_m=max(math.dist(p[2:4], before[2:4]) for p in after))
        moving = [i for i, row in enumerate(after) if row[-1] >= .1]
        idx = max(moving, default=-1)+1
        if idx < len(after):
            result['settled_wall_s'] = after[idx][0]-fired
            result['settled_sim_s'] = (after[idx][1]-before[1])*1e-9
        (directory / 'outcome.json').write_text(json.dumps(result, indent=2))
        print(result)
        if (result['peak_displacement_m'] > 1.2 or post or idx == len(after) or after[-1][0]-after[idx][0] < 1.
                or not 3.5 < after[-1][4] < 4.5):
            raise RuntimeError('Supervisor loss did not produce a verified stop')
        return
    if target in ('scan', 'pilot', 'silent', 'ack_only', 'keyboard', 'recovery') and not any(t >= fired and s.startswith('FAULT stale scan')
                                    for t, _, s in statuses):
        raise RuntimeError('Missing scan loss fault')
    fault = next(t for t, _, s in statuses if t >= fired and s.startswith('FAULT'))
    zero = next(row[0] for row in commands if row[0] >= fired and not any(row[2:]))
    held = [row for row in commands if row[0] >= zero]
    # Earliest sample after which measured XY speed stays below 0.1 m/s.
    moving = [i for i, p in enumerate(after) if p[-1] >= .1]
    if moving and moving[-1] == len(after)-1:
        failure = dict(target=target, settled_wall_s=None, final_speed_mps=after[-1][-1],
                       peak_displacement_m=max(math.dist(p[2:4], before[2:4]) for p in after))
        (directory / "outcome.json").write_text(json.dumps(failure, indent=2))
        raise RuntimeError("Still moving at the end of the observation window")
    stop = after[max(moving, default=-1)+1]
    tail = [p for p in after if p[0]-fired >= 4]
    result = dict(tail_peak_mps=max(p[-1] for p in tail),
                  tail_excursion_m=max(math.dist(p[2:4], tail[0][2:4]) for p in tail),
                  injected_wall_s=fired, initial_speed_mps=before[-1],
                  status_delay_ms=1000*(fault-fired), zero_delay_ms=1000*(zero-fired),
                  settled_wall_s=stop[0]-fired, settled_sim_s=(stop[1]-before[1])*1e-9,
                  peak_displacement_m=max(math.dist(p[2:4], before[2:4]) for p in after),
                  final_speed_mps=after[-1][-1], final_z_m=after[-1][4],
                  zero_stream_samples=len(held), nonzero_after_stop=sum(bool(any(c[2:])) for c in held))
    (directory / 'outcome.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))
    if (result['tail_peak_mps'] >= .1 or result['peak_displacement_m'] > 1.2 or not 0 <= zero-fired < .6 or held[-1][0]-zero < 4 or after[-1][0]-stop[0] < 2
            or result['nonzero_after_stop'] or not 3.5 < after[-1][4] < 4.5):
        raise RuntimeError('SITL mission-loss acceptance criteria failed')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--target', choices=['mission_avoidance_node', 'safety_supervisor', 'scan', 'pilot', 'silent', 'ack_only', 'keyboard', 'recovery'],
                        default='mission_avoidance_node')
    target = parser.parse_args().target
    if target == 'keyboard':
        import sys
        import tty
        import termios
        import atexit
        input('SITL ONLY. SPACE takeover, A/D steer, L land, R recovery. ENTER to start: ')
        old = termios.tcgetattr(sys.stdin)
        atexit.register(termios.tcsetattr, sys.stdin, termios.TCSADRAIN, old)
        tty.setcbreak(sys.stdin.fileno())
        print('Keyboard check only. Tap SPACE once to confirm input.', flush=True)
        while os.read(sys.stdin.fileno(), 1) != b' ':
            pass
        print('SPACE detected. Starting simulator. Next SPACE on red only.', flush=True)
    if os.getenv('ROS_DOMAIN_ID') != '86' or os.getenv('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('Use an unused domain 86 with ROS_LOCALHOST_ONLY=1')
    if subprocess.run(['pgrep', '-x', 'arducopter|gzserver|gzclient|mavros_node|mission_avoidan|safety_supervis'],
                      stdout=subprocess.DEVNULL).returncode != 1:
        raise SystemExit('Existing simulator or MAVROS process detected')
    base = ROOT / '.run_logs'
    base.mkdir(exist_ok=True)
    directory = Path(tempfile.mkdtemp(prefix='phase2-loss-'+target+'-', dir=base))
    print(directory, flush=True)
    os.environ.update(P31_MANAGED_START='1', DRONE_RUN_DIR=str(directory), ROS_LOG_DIR=str(directory / 'ros'),
                      GAZEBO_MASTER_URI='http://127.0.0.1:11386', GAZEBO_IP='127.0.0.1')
    if target in ('scan', 'pilot', 'silent', 'ack_only', 'keyboard', 'recovery'):
        os.environ['P22_SCAN_TEST'] = '1'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('loss_observer')
    with (directory / 'driver.log').open('w') as log:
        driver = subprocess.Popen([str(ROOT / 'scripts/run_mission.sh'), '--no-rviz'],
                                  stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)
        try:
            observe(node, directory, driver, target)
        finally:
            driver.terminate()
            driver.wait(timeout=35)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
