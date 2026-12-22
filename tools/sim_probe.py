"""Observe closed-loop Gazebo traffic in an isolated Docker network."""
import argparse
import csv
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path
from threading import Event, Thread

import rclpy
from control_msgs.msg import Control
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, JointState
from std_msgs.msg import String


if __package__:
    from .route_check import RouteCheck
    from .course_check import CourseCheck
else:
    from route_check import RouteCheck
    from course_check import CourseCheck


def stop_server(launch):
    """Stop our private Gazebo server on its main loop before ROS launch exits."""
    # Sending SIGINT to every process at once intermittently aborts gzserver
    # with boost::thread_resource_error during teardown. The server is marked
    # required, so its normal exit also stops all nodes in this launch.
    if launch.poll() is not None:
        return False
    try:
        # Under WSL memory pressure even the local gz client can take
        # over five seconds. Bound both publication and teardown separately.
        subprocess.run(['gz', 'topic', '-p', '/gazebo/server/control', '-m', 'stop: true'],
                       check=True, timeout=15, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        launch.wait(timeout=15)
        return True
    except (OSError, subprocess.SubprocessError) as exc:
        print(f'Gazebo stop failed: {exc}', file=sys.stderr)
        return False


def verify(timeout=100, seconds=0, failed=None, judge=None, capture=None):
    rclpy.init(args=[])
    node = rclpy.create_node('sim_probe')
    counts = Counter()
    poses = []
    steering = []
    elapsed = 0.0
    start = None
    travelled = 0.0
    peak_distance = 0.0

    states = []
    last_capture = -1.0
    command = (0., 0.)

    def observe(msg):
        nonlocal command, last_capture, start, elapsed, travelled, peak_distance
        if isinstance(msg, JointState) and start is not None:
            angles = dict(zip(msg.name, msg.position))
            keys = ('front_left_steer_joint', 'front_right_steer_joint')
            if all(k in angles and math.isfinite(angles[k]) for k in keys):
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
                judge.joints.append((stamp-start, *(angles[k] for k in keys)))
        if isinstance(msg, Control):
            command = (msg.steering, msg.throttle)
        if isinstance(msg, CompressedImage) and len(msg.data):
            counts['camera'] += 1
            if capture and elapsed - last_capture >= 0.20:
                (capture/f'{elapsed:07.3f}.jpg').write_bytes(bytes(msg.data))
                last_capture = elapsed
        elif isinstance(msg, Control) and msg.throttle > 0:
            counts['forward_control'] += 1
            steering.append(float(msg.steering))
        elif isinstance(msg, Control):
            counts['neutral_control'] += 1
        elif isinstance(msg, Twist) and msg.linear.x > 0:
            counts['forward_cmd_vel'] += 1
        elif isinstance(msg, Odometry):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            # Gazebo can publish odometry for many seconds before the camera
            # first renders. Measure driving from the first forward command.
            if start is None and steering:
                start = stamp
            if start is not None:
                elapsed = stamp - start
            pos = msg.pose.pose.position
            if judge:
                q = msg.pose.pose.orientation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                judge.check_start(pos.x, pos.y, yaw)
                if start is not None and elapsed <= seconds + 1e-9:
                    judge.observe(elapsed, pos.x, pos.y, yaw, *command)
            if not poses or math.dist(poses[-1], (pos.x, pos.y)) > 0.005:
                if poses:
                    travelled += math.dist(poses[-1], (pos.x, pos.y))
                    peak_distance = max(peak_distance, math.dist(poses[0], (pos.x, pos.y)))
                poses.append((pos.x, pos.y))
        elif isinstance(msg, String):
            fields = dict(item.split('=', 1) for item in msg.data.split() if '=' in item)
            if fields.get('path') not in (None, 'hold_previous', 'none', 'stop'):
                counts['planner_path'] += 1
            state = fields.get('state')
            if state and (not states or states[-1]['state'] != state):
                states.append(dict(time=round(elapsed, 3), state=state))

    def motion_ok():
        return (peak_distance > 1.0 and counts['planner_path'] >= 2
                and counts['camera'] >= 10 and counts['forward_control'] >= 10
                and counts['forward_cmd_vel'] >= 10 and node.count_publishers('/control') == 1)

    for topic, typ in [('/camera/image/compressed', CompressedImage), ('/control', Control),
                       ('/cmd_vel', Twist), ('/odom', Odometry), ('/debug/planner', String)]:
        node.create_subscription(typ, topic, observe, qos_profile_sensor_data)
    if judge and judge.lap:
        judge.joints = []
        node.create_subscription(JointState, '/joint_states', observe, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    passed = False
    try:
        while time.monotonic() < deadline and (failed is None or not failed.is_set()):
            rclpy.spin_once(node, timeout_sec=0.3)
            if judge:
                if judge.done or elapsed >= seconds:
                    passed = motion_ok()
                    break
            elif elapsed >= seconds and motion_ok():
                passed = True
                break
        report = dict(counts=dict(counts), states=list(states), motion_ok=passed,
                    start=poses[:1], end=poses[-1:],
                    sim_seconds=round(elapsed, 3), odom_m=round(travelled, 3),
                    saturated=sum(abs(s) >= 0.99 for s in steering),
                    steering_range=[min(steering), max(steering)] if steering else [],
                    control_publishers=node.count_publishers('/control'))
        return report
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def complete_report(report, judge, launch_exit, launch_error):
    """A geometric pass alone must not hide a crashed Gazebo child."""
    if judge:
        report.update(judge.report())
    report['launch_exit'] = launch_exit
    report['shutdown_ok'] = report['server_stop_ok'] and not launch_error and launch_exit == 0
    report['passed'] = report['motion_ok'] and report.get('route_ok', True) and report['shutdown_ok']
    if launch_error or launch_exit:
        report['reason'] = 'launch_error'
    elif not report['server_stop_ok']:
        report['reason'] = 'server_stop_failed'
    elif report.get('route_ok', True):
        report['reason'] = 'passed' if report['motion_ok'] else 'motion_failed'
    return report


def forward_launch_log(stream, failed):
    # ros2 launch may return success even if an individual node exited 1.
    for line in stream:
        if '[ERROR]' in line or 'Traceback (most recent call last):' in line:
            failed.set()
        print(line, end='', flush=True)


if __name__ == '__main__':
    if sys.argv[1:2] == ['--observe']:
        report = verify(45)
        print(json.dumps(report), flush=True)
        sys.exit(0 if report['motion_ok'] else 1)
    parser = argparse.ArgumentParser()
    mission = parser.add_mutually_exclusive_group()
    mission.add_argument('--verify-course', action='store_true')
    mission.add_argument('--verify-route', action='store_true')
    mission.add_argument('--verify-roundabout', action='store_true')
    parser.add_argument('--capture', action='store_true', help='save sampled simulator camera images')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--lateral-cm', type=float, default=0.,
                        help='positive is left of spawn heading')
    parser.add_argument('--heading-deg', type=float, default=0.,
                        help='positive is counterclockwise')
    parser.add_argument('--seconds', type=int, default=0,
                        help='minimum motion observation or route deadline in simulation seconds')
    parser.add_argument('launch_args', nargs='*')
    args = parser.parse_args()
    if args.seconds < 0:
        parser.error('--seconds must be non-negative')
    judge = capture = None
    if args.verify_route or args.verify_roundabout or args.verify_course:
        args.seconds = args.seconds or (240 if args.verify_course else 150 if args.verify_roundabout else 45)
        try:
            overrides = dict(item.split(':=', 1) for item in args.launch_args)
            if len(overrides) != len(args.launch_args) or set(overrides) - {'route_mode', 'spawn_pose'}:
                raise ValueError('Route verification accepts route_mode and spawn_pose only, once each')
            route = overrides.get('route_mode', 'in')
            spawn = overrides.get('spawn_pose', 'start')
            offsets = dict(lateral_cm=args.lateral_cm, heading_deg=args.heading_deg)
            if args.verify_course:
                judge = CourseCheck(route, spawn, **offsets)
            else:
                judge = RouteCheck(route, spawn, roundabout=args.verify_roundabout, **offsets)
        except ValueError as exc:
            parser.error(str(exc))
        args.launch_args = judge.launch_args()
        dest = Path(os.environ['SMH_ROUTE_RESULT'])
        if args.capture:
            capture = dest/'camera'
            capture.mkdir()
            capture.chmod(0o2770)
    elif args.capture or args.lateral_cm or args.heading_deg:
        parser.error('Capture and pose offsets require a route verification mode')
    options = (['view:=none', 'viz:=lane'] if args.gui else
               ['headless:=true', 'view:=none', 'viz:=off', 'use_lane_view:=false'])
    options.extend(args.launch_args)
    gazebo = subprocess.Popen(['ros2', 'launch', 'dracer_sim', 'sim_auto_driving.launch.py',
                               *options], start_new_session=True, stdout=subprocess.PIPE,
                              stderr=subprocess.STDOUT, text=True, errors='replace')
    failed = Event()
    reader = Thread(target=forward_launch_log, args=(gazebo.stdout, failed), daemon=True)
    reader.start()
    try:
        report = verify(timeout=100 + 8*args.seconds, seconds=args.seconds, failed=failed,
                        judge=judge, capture=capture)
        report['server_stop_ok'] = not failed.is_set() and stop_server(gazebo)
    finally:
        if gazebo.poll() is None:
            gazebo.send_signal(signal.SIGINT)
            try:
                gazebo.wait(timeout=12)
            except subprocess.TimeoutExpired:
                failed.set()
                os.killpg(gazebo.pid, signal.SIGKILL)
                gazebo.wait()
        reader.join(timeout=3)
    complete_report(report, judge, gazebo.returncode, failed.is_set() or reader.is_alive())
    if judge:
        if judge.lap:
            report['joint_samples'] = len(judge.joints)
            with (dest/'joints.csv').open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(['sim_s', 'left_rad', 'right_rad'])
                writer.writerows(judge.joints)
        judge.save(dest, report)
    print(json.dumps(report), flush=True)
    sys.exit(0 if report['passed'] else 1)
