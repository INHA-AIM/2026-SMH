"""Exercise the actual ROS callbacks, with no camera or PWM device."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import cv2
import numpy as np
import pytest
import rclpy
from control_msgs.msg import Control
from sensor_msgs.msg import CompressedImage

from inference.inference_node import InferenceNode
from inference.pipeline import MainPlanner, load_planner_config
from inference.types import ControlCommand, DrivingState, TrafficResult, TrafficSignal


@pytest.fixture
def ros():
    rclpy.init(args=[])
    yield
    rclpy.try_shutdown()


def test_profiles_and_real_start():
    real = load_planner_config(route_mode='out', profile='real')
    sim = load_planner_config(route_mode='out', profile='sim')
    assert (real.wheelbase_m, sim.wheelbase_m) == (0.175, 0.24)
    assert (real.normal_tracker, sim.normal_tracker) == ('hybrid', 'pp')
    assert load_planner_config(route_mode='in', profile='sim').normal_tracker == 'mask_p'
    assert real.path_lost_stop_frames == 1
    assert real.fork_path_hold_frames == real.mask_occlusion_hold_frames == 0
    planner = MainPlanner(real, steer_trim=0.1)
    frame = np.zeros((180, 320, 3), np.uint8)
    with patch('inference.pipeline.traffic_sign.detect', return_value=TrafficResult()) as detector:
        for t in (0, 16, 300):
            result = planner.step(frame, now_sec=t)
            assert result.state == DrivingState.WAIT_GREEN
            assert result.command == ControlCommand(0.1, 0.0)
        detector.return_value = TrafficResult(signal=TrafficSignal.GREEN)
        for t in (301, 301.1):
            assert planner.step(frame, now_sec=t).state == DrivingState.WAIT_GREEN
        result = planner.step(frame, now_sec=301.2)
        assert result.state == DrivingState.NORMAL
        assert result.command == ControlCommand(0.1, 0.0)  # no path on a black frame
        detector.return_value = TrafficResult(signal=TrafficSignal.RED)
        assert planner.step(frame, now_sec=301.3).command == ControlCommand(0.1, 0.0)
        detector.return_value = TrafficResult()
        assert planner.step(frame, now_sec=302).state == DrivingState.WAIT_GREEN


def test_aruco_uses_frame_time_and_per_planner_state():
    a, b = MainPlanner(), MainPlanner()
    frame = np.zeros((180, 320, 3), np.uint8)
    with patch('inference.modules.aruco_detection.detect_markers', return_value=[3]):
        assert not a.step(frame, now_sec=100).aruco.should_stop
        assert a.step(frame, now_sec=100.2).aruco.should_stop
        assert not b.step(frame, now_sec=100.3).aruco.should_stop


def test_default_has_no_control_publisher(ros):
    node = InferenceNode()
    try:
        assert node.control_pub is None
        node.publish_control()
        assert node.count_publishers('/control') == 0
    finally:
        node.destroy_node()


def test_camera_age_errors_and_shutdown(ros):
    node = InferenceNode()
    pub = node.control_pub = Mock()
    frame = CompressedImage()
    moving = ControlCommand(0.4, 0.1)
    def assert_stop():
        msg = pub.publish.call_args.args[0]
        assert msg.throttle == 0 and msg.steering == pytest.approx(node.steer_trim)
        assert node.latest_command.throttle == 0
    try:
        node.publish_control()
        assert_stop()
        node.latest_command = moving
        node._last_frame_time_sec = node.get_clock().now().nanoseconds * 1e-9 - 3
        node.publish_control()
        assert_stop()
        node.latest_command = moving
        node.image_callback(frame)  # no stamp
        assert_stop()
        frame.header.stamp = node.get_clock().now().to_msg()
        frame.data = b'broken'
        node.latest_command = moving
        node.image_callback(frame)
        assert_stop()
        frame.data = cv2.imencode('.jpg', np.zeros((180, 320, 3), np.uint8))[1].tobytes()
        for effect in [RuntimeError('error'), SimpleNamespace(command=ControlCommand(float('nan'), 0.2))]:
            node.latest_command = moving
            frame.header.stamp = node.get_clock().now().to_msg()
            with patch.object(MainPlanner, 'step', side_effect=[effect]) as step:
                node.image_callback(frame)
            step.assert_called_once()
            assert_stop()
        frame.header.stamp = node.get_clock().now().to_msg()
        with patch.object(node, 'frame_fresh', side_effect=[True, False]), \
             patch.object(MainPlanner, 'step', return_value=SimpleNamespace(command=moving)):
            node.image_callback(frame)  # inference exceeded deadline
            assert_stop()
        node.latest_command = moving
        node._last_frame_time_sec = node.get_clock().now().nanoseconds * 1e-9
        node.publish_control()
        assert pub.publish.call_args.args[0].throttle == pytest.approx(0.1)
    finally:
        node.destroy_node()
    assert_stop()


def test_actuator_watchdog_trim_and_limit(ros):
    from control import control_node
    # Match the team launch. The standalone organizer config has no inversion.
    config = Path(__file__).resolve().parents[3] / 'config/vehicle_config.yaml'
    with patch.object(control_node, 'get_default_vehicle_config_path', return_value=str(config)), \
         patch.object(control_node, 'D3Racer') as driver:
        node = control_node.ControlNode()
    pwm = driver.return_value
    node.count_publishers = Mock(return_value=1)
    msg = Control()
    msg.steering = 0.3
    msg.throttle = 0.2
    def receive():
        msg.header.stamp = node.get_clock().now().to_msg()
        node.control_callback(msg)
        node.timer_callback()
    def stopped():
        pwm.set_throttle_percent.assert_called_with(0.0)
        pwm.set_steering_percent.assert_called_with(pytest.approx(0.1))
    try:
        receive()
        stopped()
        node.enable_motion = True
        receive()
        pwm.set_steering_percent.assert_called_with(pytest.approx(-0.1))
        pwm.set_throttle_percent.assert_called_with(0.12)
        node.last_command -= 0.31
        node.timer_callback()
        stopped()
        receive()
        node.control_callback(msg)  # duplicate
        stopped()
        msg.throttle = float('nan')
        receive()
        stopped()
        msg.throttle = 0.1
        node.count_publishers.return_value = 2
        receive()
        stopped()
        node.count_publishers.return_value = 1
        node.motion_start -= 3.1
        receive()
        stopped()
        node.engage_e_stop()
        receive()
        stopped()
    finally:
        node.destroy_node()
    stopped()


def test_real_in_arms_legacy_geometry_after_moment():
    from inference.types import TurnSign
    planner = MainPlanner(load_planner_config(route_mode='in', profile='real'))
    planner.state = DrivingState.ROUNDABOUT_CIRCLE
    assert not planner._fork_perception_allowed(now_sec=0.5, observed_sign=TurnSign.UNKNOWN)
    planner._apply_in_moment_pass(True)
    assert planner._fork_perception_allowed(now_sec=0.6, observed_sign=TurnSign.UNKNOWN)


def test_moving_average_matches_truncated_windows():
    from inference.modules.perception.legacy.lane_detection import _nan_moving_average
    series = np.array([np.nan, np.nan, np.nan, 2, np.nan, 4, 6, np.nan], dtype=np.float32)
    for width in (3, 5, 25):
        half = width // 2
        expected = []
        for index in range(len(series)):
            region = series[max(0, index-half):index+half+1]
            expected.append(np.nanmean(region) if not np.isnan(region).all() else np.nan)
        np.testing.assert_allclose(_nan_moving_average(series, width), expected, equal_nan=True)


def test_new_green_required_after_camera_fault(ros):
    node = InferenceNode()
    frame = CompressedImage()
    frame.data = cv2.imencode('.jpg', np.zeros((180, 320, 3), np.uint8))[1].tobytes()
    try:
        with patch('inference.pipeline.traffic_sign.detect',
                   return_value=TrafficResult(signal=TrafficSignal.GREEN)):
            for _ in range(3):
                frame.header.stamp = node.get_clock().now().to_msg()
                node.image_callback(frame)
            assert node.planner.state == DrivingState.NORMAL
            node.image_callback(frame)  # duplicate stamp
            assert node.latest_command.throttle == 0
            node.image_callback(frame)  # the fault must not clear the high-water mark
            assert node._last_frame_time_sec is None
            frame.header.stamp = node.get_clock().now().to_msg()
            node.image_callback(frame)
            assert node.planner.state == DrivingState.WAIT_GREEN
            assert node.planner._green_frames == 1
    finally:
        node.destroy_node()


def test_real_motion_rejects_old_stop_policy():
    from dataclasses import replace
    from inference.inference_node import validate_motion_config
    real = load_planner_config(profile='real')
    validate_motion_config(real)
    for change in (dict(require_green_to_start=False), dict(green_confirm_frames=1),
                   dict(stop_on_aruco=False), dict(stop_on_red=False),
                   dict(command_watchdog_sec=float('nan')), dict(command_watchdog_sec=15),
                   dict(fork_path_hold_frames=1), dict(path_lost_stop_frames=3)):
        with pytest.raises(ValueError):
            validate_motion_config(replace(real, **change))
