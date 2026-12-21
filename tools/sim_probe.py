"""Observe closed-loop Gazebo traffic in an isolated Docker network."""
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


def verify(timeout=100):
    rclpy.init(args=[])
    node = rclpy.create_node('sim_probe')
    counts = Counter()
    poses = []
    steering = []

    def observe(msg):
        if isinstance(msg, CompressedImage) and len(msg.data):
            counts['camera'] += 1
        elif isinstance(msg, Control) and msg.throttle > 0:
            counts['forward_control'] += 1
            steering.append(float(msg.steering))
        elif isinstance(msg, Twist) and msg.linear.x > 0:
            counts['forward_cmd_vel'] += 1
        elif isinstance(msg, Odometry):
            pos = msg.pose.pose.position
            if not poses or math.dist(poses[-1], (pos.x, pos.y)) > 0.005:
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
            if (len(poses) > 1 and math.dist(poses[0], poses[-1]) > 1.0
                    and counts['planner_path'] >= 2 and counts['camera'] >= 10
                    and counts['forward_control'] >= 10 and counts['forward_cmd_vel'] >= 10
                    and node.count_publishers('/control') == 1):
                passed = True
                break
        print(json.dumps(dict(counts=counts, passed=passed, start=poses[:1], end=poses[-1:],
                              steering_range=[min(steering), max(steering)] if steering else [],
                              control_publishers=node.count_publishers('/control'))), flush=True)
        return passed
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    if sys.argv[1:2] == ['--observe']:
        sys.exit(0 if verify(45) else 1)
    gui = sys.argv[1:2] == ['--gui']
    options = (['view:=none', 'viz:=lane', *sys.argv[2:]] if gui else
               ['headless:=true', 'view:=none', 'viz:=off', 'use_lane_view:=false', *sys.argv[1:]])
    gazebo = subprocess.Popen(['ros2', 'launch', 'dracer_sim', 'sim_auto_driving.launch.py',
                               *options], start_new_session=True)
    try:
        sys.exit(0 if verify() else 1)
    finally:
        if gazebo.poll() is None:
            gazebo.send_signal(signal.SIGINT)
            try:
                gazebo.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(gazebo.pid, signal.SIGKILL)
                gazebo.wait()
