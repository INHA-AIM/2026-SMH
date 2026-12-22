"""
Autonomous driving inference node.

Subscribes to camera images, runs perception/planning pipeline, publishes /control.

Integration is handled in pipeline.py — assignees edit modules/ only.
See docs/collaboration.md for branch and PR rules.

ArUco 보드 확인:
  ros2 topic echo /debug/aruco
  # 또는 launch 로그에서 [aruco] 상태 변경만 출력
"""

from __future__ import annotations

import os
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Point32
from control_msgs.msg import Control
from lane_msgs.msg import LaneDetections as LaneDetectionsMsg
from lane_msgs.msg import LaneMarking as LaneMarkingMsg
from lane_msgs.msg import RoadBranch as RoadBranchMsg
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from inference import pipeline
from inference.pipeline import MainPlanner, load_planner_config
from inference.types import ArucoResult


def _to_point32_list(points: np.ndarray) -> list:
    """Nx2 또는 Nx3 base_link 배열을 geometry_msgs/Point32 리스트로 변환."""
    result = []
    for point in np.asarray(points, dtype=np.float32):
        z = float(point[2]) if point.shape[0] > 2 else 0.0
        result.append(Point32(x=float(point[0]), y=float(point[1]), z=z))
    return result


def get_default_vehicle_config_path() -> str:
    for base_path in Path(__file__).resolve().parents:
        candidate = base_path / 'src' / 'config' / 'vehicle_config.yaml'
        if candidate.exists():
            return str(candidate)
    raise FileNotFoundError('src/config/vehicle_config.yaml')


def validate_motion_config(config) -> None:
    """Refuse old competition profiles that can move through a missing path."""
    if not (config.require_green_to_start and config.green_confirm_frames >= 3
            and config.stop_on_red and config.stop_on_aruco
            and config.path_lost_stop_frames == 1 and config.fork_path_hold_frames == 0
            and config.mask_occlusion_hold_frames == 0 and 0 < config.command_watchdog_sec <= 0.65):
        raise ValueError('Real motion requires the bench stop conditions in profiles.real')


class InferenceNode(Node):
    def __init__(self):
        super().__init__('inference_node')

        self.declare_parameter('vehicle_config_file', get_default_vehicle_config_path())
        self.declare_parameter('image_topic', '/camera/image/compressed')
        self.declare_parameter('control_topic', '/control')
        self.declare_parameter('lane_topic', '/perception/lane')
        self.declare_parameter('aruco_debug_topic', '/debug/aruco')
        self.declare_parameter('planner_debug_topic', '/debug/planner')
        self.declare_parameter(
            'planner_config_file', str(pipeline.default_planner_config_path())
        )
        self.declare_parameter('route_mode', '')
        self.declare_parameter(
            'forced_turn',
            '',
        )  # left|right|'' — sim test override (IN: left=exit, right=stay)
        # Only sim and real are valid live profiles.
        self.declare_parameter('planner_profile', 'real')
        self.declare_parameter('enable_motion', False)
        self.declare_parameter('aruco_debug_log', True)
        self.declare_parameter('publish_hz', 10.0)
        self.declare_parameter('steer_trim', 0.0)
        self.declare_parameter('use_vehicle_steer_trim', True)

        self.vehicle_config_file = os.path.expanduser(
            str(self.get_parameter('vehicle_config_file').value)
        )
        image_topic = str(self.get_parameter('image_topic').value)
        control_topic = str(self.get_parameter('control_topic').value)
        lane_topic = str(self.get_parameter('lane_topic').value)
        aruco_debug_topic = str(self.get_parameter('aruco_debug_topic').value)
        planner_debug_topic = str(self.get_parameter('planner_debug_topic').value)
        planner_config_file = str(self.get_parameter('planner_config_file').value)
        route_mode = str(self.get_parameter('route_mode').value).strip() or None
        forced_turn_raw = str(self.get_parameter('forced_turn').value).strip().lower()
        planner_profile = (
            str(self.get_parameter('planner_profile').value).strip() or None
        )
        enabled = self.get_parameter('enable_motion').value
        if planner_profile not in ('sim', 'real'):
            raise ValueError('planner_profile must be sim or real')
        # Gazebo image stamps can lead the latest /clock tick by one 10 Hz interval.
        self.real = planner_profile == 'real'
        self.clock_skew = 0.1 if planner_profile == 'sim' else 0.0
        if enabled and (planner_profile == 'sim') != self.get_parameter('use_sim_time').value:
            raise ValueError('motion requires a matching profile and clock')
        if planner_profile == 'real' and forced_turn_raw:
            raise ValueError('forced_turn is simulation-only')
        self.aruco_debug_log = bool(self.get_parameter('aruco_debug_log').value)
        publish_hz = float(self.get_parameter('publish_hz').value)
        self.steer_trim = float(self.load_steer_trim())

        if publish_hz <= 0.0:
            raise ValueError('publish_hz must be greater than 0')

        image_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            # Control must consume the newest camera frame. Queuing old frames
            # creates apparent steering lag when perception is slower than FPS.
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        planner_config = load_planner_config(
            planner_config_file,
            route_mode=route_mode,
            profile=planner_profile,
        )
        if self.real and enabled:
            validate_motion_config(planner_config)
        self.latest_command = pipeline.ControlCommand(
            steering=self.steer_trim,
            throttle=0.0,
        )
        self._last_frame_time_sec: float | None = None
        self._last_input_stamp: float | None = None
        self._reset_pending = False
        self._last_aruco_log_key: tuple[bool, bool, int | None] | None = None
        self._last_planner_log_key: tuple | None = None
        self._last_planner_debug_publish_sec: float | None = None
        self.planner = MainPlanner(planner_config, steer_trim=self.steer_trim)
        if forced_turn_raw in ('left', 'right'):
            from inference.types import TurnSign

            forced = (
                TurnSign.LEFT if forced_turn_raw == 'left' else TurnSign.RIGHT
            )
            self.planner.apply_forced_turn(forced)
            self.get_logger().info(
                f'forced_turn={forced.value} '
                f'(IN: left=roundabout exit, right=stay circulating)'
            )
        elif forced_turn_raw not in ('', 'none', 'auto'):
            self.get_logger().warning(
                f'Ignoring unknown forced_turn={forced_turn_raw!r}; '
                f'use left|right|empty'
            )

        self.create_subscription(
            CompressedImage,
            image_topic,
            self.image_callback,
            image_qos,
        )
        self.lane_pub = self.create_publisher(LaneDetectionsMsg, lane_topic, 10)
        self.aruco_debug_pub = self.create_publisher(String, aruco_debug_topic, 10)
        self.planner_debug_pub = self.create_publisher(String, planner_debug_topic, 10)
        # In observation mode there is no control publisher, even on shutdown.
        self.control_pub = self.create_publisher(Control, control_topic, 1) if enabled else None
        self.get_logger().info(f'enable_motion={enabled}')
        self.create_timer(1.0 / publish_hz, self.publish_control)

        self.get_logger().info(
            f'inference_node started: '
            f'image_topic={image_topic}, lane_topic={lane_topic}, '
            f'control_topic={control_topic}, route={planner_config.route_mode.value}, '
            f'forced_turn={forced_turn_raw or "-"}, '
            f'planner_config={planner_config_file}'
        )
        # Which plant are we driving? Getting this wrong is silent and costly,
        # so print the values the profile actually resolved to.
        self.get_logger().info(
            f'planner_profile={planner_profile or "(base/sim)"}: '
            f'wheelbase={planner_config.wheelbase_m:.3f}m, '
            f'max_steer={planner_config.max_steer_angle_rad:.4f}rad, '
            f'rear_axle_offset={planner_config.perception_to_rear_axle_x_m:.3f}m, '
            f'watchdog={planner_config.command_watchdog_sec:.2f}s, '
            f'max_step_dt={planner_config.max_step_dt_sec:.2f}s'
        )
        if forced_turn_raw in ('left', 'right'):
            # One more loud line so experimental runs are easy to confirm.
            self.get_logger().warn(
                f'*** FORCED_TURN={forced_turn_raw.upper()} active '
                f'(IN: LEFT=exit / RIGHT=stay circle) ***'
            )

    def publish_stop(self, *, bursts: int = 5) -> None:
        """Clear actuation and require fresh green confirmation after a camera fault."""
        self._reset_pending = self.real
        self._last_frame_time_sec = None
        stop = pipeline.ControlCommand(steering=self.steer_trim, throttle=0.0)
        self.latest_command = stop
        self.planner.neutralize_steering()
        for _ in range(max(1, int(bursts))):
            self._publish_control_command(stop)

    def destroy_node(self) -> None:
        try:
            self.publish_stop()
            if self.control_pub is not None:
                self.get_logger().info('Published stop /control on shutdown')
        except Exception as exc:  # noqa: BLE001 — best-effort stop
            try:
                self.get_logger().warning(f'stop publish failed: {exc}')
            except Exception:  # noqa: BLE001
                pass
        super().destroy_node()

    def frame_fresh(self, stamp: float | None) -> bool:
        now = self.get_clock().now().nanoseconds * 1e-9
        return (stamp is not None and stamp > 0 and
                -self.clock_skew <= now - stamp <= self.planner.config.command_watchdog_sec)

    def image_callback(self, msg: CompressedImage):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        try:
            if (not self.frame_fresh(stamp) or
                    (self._last_input_stamp is not None and stamp <= self._last_input_stamp)):
                self.publish_stop(bursts=1)
                return
            self._last_input_stamp = stamp
            if self._reset_pending:
                self.planner = MainPlanner(self.planner.config, steer_trim=self.steer_trim)
                self._reset_pending = False
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            frame = cv2.imdecode(raw, cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError('invalid JPEG')
            output = self.planner.step(frame, now_sec=stamp)
            command = output.command
            if not (-1 <= command.steering <= 1 and 0 <= command.throttle <= 1):
                raise ValueError('non-finite or out-of-range command')
            if not self.frame_fresh(stamp):
                self.publish_stop(bursts=1)
                return
            self._last_frame_time_sec = stamp
            self.latest_command = command
            self.publish_control()
            self.publish_aruco_debug(output.aruco)
            self.publish_lane_detections(output.lane)
            self.publish_planner_debug(output)
        except Exception as exc:
            self.publish_stop(bursts=1)
            self.get_logger().error(f'Camera processing failed, stopping: {exc}')

    def publish_planner_debug(self, output) -> None:
        """Publish sign/fork decisions immediately and periodic snapshots."""
        debug = output.debug
        key = (
            output.state.value,
            output.path_source.value,
            output.decision,
            debug['turn_sign'],
            debug['desired_turn'],
            debug['sign_candidate'],
            debug['sign_candidate_frames'],
            debug['fork_locked_turn'],
            debug['fork_active'],
            debug['branch_count'],
            debug['selected_branch_rank'],
            debug['branch_selection_reason'],
        )
        config = self.planner.config
        state_changed = (
            self._last_planner_log_key is None
            or key[0] != self._last_planner_log_key[0]
        )
        decision_changed = (
            self._last_planner_log_key is None
            or key[1:3] != self._last_planner_log_key[1:3]
        )
        sign_changed = (
            self._last_planner_log_key is None
            or key[3:8] != self._last_planner_log_key[3:8]
        )
        fork_changed = (
            self._last_planner_log_key is None
            or key[8:] != self._last_planner_log_key[8:]
        )
        now_sec = self.get_clock().now().nanoseconds / 1_000_000_000.0
        publish_period = 1.0 / config.debug_publish_hz
        periodic_due = (
            self._last_planner_debug_publish_sec is None
            or now_sec < self._last_planner_debug_publish_sec
            or now_sec - self._last_planner_debug_publish_sec >= publish_period
        )
        if not (
            state_changed
            or decision_changed
            or sign_changed
            or fork_changed
            or periodic_due
        ):
            self._last_planner_log_key = key
            return

        msg = String()
        selected_rank = debug['selected_branch_rank']
        selected_rank_text = '-' if selected_rank is None else str(selected_rank)
        msg.data = (
            f"sign_seen={debug['turn_sign']} "
            f"candidate={debug['sign_candidate']}/{debug['sign_candidate_frames']} "
            f"latched={debug['desired_turn']} locked={debug['fork_locked_turn']} "
            f"forced={debug.get('forced_turn', 'unknown')} | "
            f"state={debug['state']} fork={int(debug['fork_active'])}/"
            f"{debug['branch_count']} fork_on={int(bool(debug.get('fork_perception', True)))} "
            f"event={int(debug['branch_event'])} "
            f"events={debug['branch_events']} | "
            f"choice={debug['branch_selection_reason']} rank={selected_rank_text} "
            f"path={debug['path_source']} decision={debug['decision']} | "
            f"steer={debug['steering']:+.3f} throttle={debug['throttle']:+.3f}"
        )
        if str(debug.get('forced_turn', 'unknown')) in ('left', 'right'):
            # 카메라 표지는 무시 중임이 로그에서 바로 보이게.
            msg.data = (
                f"sign_ignored(forced={debug['forced_turn']}) "
                f"latched={debug['desired_turn']} locked={debug['fork_locked_turn']} | "
                f"state={debug['state']} fork={int(debug['fork_active'])}/"
                f"{debug['branch_count']} fork_on={int(bool(debug.get('fork_perception', True)))} "
                f"event={int(debug['branch_event'])} "
                f"events={debug['branch_events']} | "
                f"choice={debug['branch_selection_reason']} rank={selected_rank_text} "
                f"path={debug['path_source']} decision={debug['decision']} | "
                f"steer={debug['steering']:+.3f} throttle={debug['throttle']:+.3f}"
            )
        if debug.get('route', '').lower() == 'in':
            msg.data += f" passes={debug.get('in_fork_pass_count', 0)} arc_rows={debug.get('ring_rows', 0)}"
        self.planner_debug_pub.publish(msg)
        self._last_planner_debug_publish_sec = now_sec

        if (config.log_state_changes and state_changed) or (
            config.log_decision_changes and decision_changed
        ) or sign_changed or fork_changed:
            self.get_logger().info(f'[sign] {msg.data}')
        self._last_planner_log_key = key

    def _publish_control_command(self, command: pipeline.ControlCommand) -> None:
        """Publish one already validated planner command immediately."""
        if self.control_pub is None:
            return
        msg = Control()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.steering = float(command.steering)
        msg.throttle = float(command.throttle)
        self.control_pub.publish(msg)

    def publish_control(self) -> None:
        """Publish a command heartbeat and force neutral on stale camera."""
        if not self.frame_fresh(self._last_frame_time_sec):
            self.publish_stop(bursts=1)
        else:
            self._publish_control_command(self.latest_command)

    def publish_lane_detections(self, lane) -> None:
        """인지 LaneDetections(dataclass)를 단일 토픽 msg로 변환·발행한다."""
        msg = LaneDetectionsMsg()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        for marking in lane.lanes:
            lane_marking = LaneMarkingMsg()
            lane_marking.id = int(marking.id)
            lane_marking.color = int(marking.color)
            lane_marking.side_hint = int(marking.side_hint)
            lane_marking.confidence = float(marking.confidence)
            lane_marking.length = float(marking.length)
            lane_marking.heading = float(marking.heading)
            lane_marking.curvature = float(marking.curvature)
            lane_marking.points = _to_point32_list(marking.points)
            msg.lanes.append(lane_marking)

        msg.white_visible = bool(lane.white_visible)
        msg.yellow_visible = bool(lane.yellow_visible)
        msg.left_visible = bool(lane.left_visible)
        msg.right_visible = bool(lane.right_visible)
        msg.white_confidence = float(lane.white_confidence)
        msg.yellow_confidence = float(lane.yellow_confidence)
        msg.left_confidence = float(lane.left_confidence)
        msg.right_confidence = float(lane.right_confidence)

        msg.white_centerline = _to_point32_list(lane.white_centerline)
        msg.yellow_centerline = _to_point32_list(lane.yellow_centerline)
        msg.yellow_crossing_line = bool(lane.yellow_crossing_line)

        msg.fork_active = bool(lane.fork_active)
        for branch in lane.branches:
            road_branch = RoadBranchMsg()
            road_branch.branch_id = int(branch.lateral_rank)
            road_branch.confidence = float(branch.confidence)
            road_branch.width = float(branch.width)
            road_branch.centerline = _to_point32_list(branch.points)
            msg.branches.append(road_branch)

        grid = np.ascontiguousarray(lane.drivable_area, dtype=np.uint8)
        drivable = Image()
        drivable.header = msg.header
        drivable.height = int(grid.shape[0]) if grid.ndim == 2 else 0
        drivable.width = int(grid.shape[1]) if grid.ndim == 2 else 0
        drivable.encoding = 'mono8'
        drivable.is_bigendian = 0
        drivable.step = drivable.width
        drivable.data = grid.tobytes()
        msg.drivable_area = drivable

        from inference.modules import lane_detection

        msg.meters_per_pixel = float(
            getattr(lane, 'meters_per_pixel', 0.0) or lane_detection.METERS_PER_PIXEL
        )
        msg.x_forward_max = float(
            getattr(lane, 'x_forward_max', 0.0) or lane_detection.X_MAX_M
        )

        self.lane_pub.publish(msg)

    def publish_aruco_debug(self, aruco: ArucoResult) -> None:
        """매 프레임 /debug/aruco 발행 + 상태 변경 시에만 로그."""
        line = (
            f'detected={int(aruco.detected)} '
            f'should_stop={int(aruco.should_stop)} '
            f'marker_id={aruco.marker_id}'
        )
        msg = String()
        msg.data = line
        self.aruco_debug_pub.publish(msg)

        key = (aruco.detected, aruco.should_stop, aruco.marker_id)
        if self.aruco_debug_log and key != self._last_aruco_log_key:
            self.get_logger().info(f'[aruco] {line}')
            self._last_aruco_log_key = key

    def load_steer_trim(self) -> float:
        param_trim = float(self.get_parameter('steer_trim').value)
        use_vehicle_trim = bool(
            self.get_parameter('use_vehicle_steer_trim').value
        )
        if not use_vehicle_trim:
            return param_trim
        if param_trim != 0.0:
            return param_trim

        with open(self.vehicle_config_file, encoding='utf-8') as stream:
            trim = float(yaml.safe_load(stream)['STEER_TRIM'])
        if not -1 <= trim <= 1:
            raise ValueError('invalid STEER_TRIM')
        return trim


def main(args=None):
    # Keep DDS alive until the final stop has been sent.
    import signal
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    node = InferenceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down inference_node')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
