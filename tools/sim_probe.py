"""Observe closed-loop Gazebo traffic in an isolated Docker network."""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time
from collections import Counter

import rclpy
from control_msgs.msg import Control
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


def verify(timeout=100, seconds=0):
    rclpy.init(args=[])
    node = rclpy.create_node('sim_probe')
    counts = Counter()
    poses = []
    steering = []
    elapsed = 0.0
    start = None
    travelled = 0.0
    peak_distance = 0.0

    def observe(msg):
        nonlocal start, elapsed, travelled, peak_distance
        if isinstance(msg, CompressedImage) and len(msg.data):
            counts['camera'] += 1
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
            if not poses or math.dist(poses[-1], (pos.x, pos.y)) > 0.005:
                if poses:
                    travelled += math.dist(poses[-1], (pos.x, pos.y))
                    peak_distance = max(peak_distance, math.dist(poses[0], (pos.x, pos.y)))
                poses.append((pos.x, pos.y))
        elif (isinstance(msg, String) and 'path=' in msg.data and
              not any('path=' + key in msg.data for key in ('hold_previous', 'none', 'stop'))):
            counts['planner_path'] += 1

    for topic, typ in [('/camera/image/compressed', CompressedImage), ('/control', Control),
                       ('/cmd_vel', Twist), ('/odom', Odometry), ('/debug/planner', String)]:
        node.create_subscription(typ, topic, observe, qos_profile_sensor_data)
    deadline = time.monotonic() + timeout
    passed = False
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.3)
            if (elapsed >= seconds and peak_distance > 1.0
                    and counts['planner_path'] >= 2 and counts['camera'] >= 10
                    and counts['forward_control'] >= 10 and counts['forward_cmd_vel'] >= 10
                    and node.count_publishers('/control') == 1):
                passed = True
                break
        print(json.dumps(dict(counts=counts, passed=passed, start=poses[:1], end=poses[-1:],
                              sim_seconds=round(elapsed, 3), odom_m=round(travelled, 3),
                              saturated=sum(abs(s) >= 0.99 for s in steering),
                              steering_range=[min(steering), max(steering)] if steering else [],
                              control_publishers=node.count_publishers('/control'))), flush=True)
        return passed
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:2] == ['--observe']:
        sys.exit(0 if verify(45) else 1)
    parser = argparse.ArgumentParser()
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--seconds', type=int, default=0, help='minimum simulated odometry duration')
    parser.add_argument('launch_args', nargs='*')
    args = parser.parse_args()
    if args.seconds < 0:
        parser.error('--seconds must be non-negative')
    options = (['view:=none', 'viz:=lane'] if args.gui else
               ['headless:=true', 'view:=none', 'viz:=off', 'use_lane_view:=false'])
    options.extend(args.launch_args)
    gazebo = subprocess.Popen(['ros2', 'launch', 'dracer_sim', 'sim_auto_driving.launch.py',
                               *options], start_new_session=True)
    try:
        sys.exit(0 if verify(timeout=100 + 8*args.seconds, seconds=args.seconds) else 1)
    finally:
        if gazebo.poll() is None:
            gazebo.send_signal(signal.SIGINT)
            try:
                gazebo.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(gazebo.pid, signal.SIGKILL)
                gazebo.wait()
