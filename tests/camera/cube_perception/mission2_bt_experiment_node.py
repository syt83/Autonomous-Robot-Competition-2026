"""Opt-in ROS runtime adapter for the isolated Mission 2 BT/Kalman/MPPI experiment.

This executable is disabled by default and requires the launch argument
allow_motion:=true plus an explicit /mission2_bt_experiment_node/enable request.
Compact LiDAR clusters are treated as experimental opponent candidates. They are
not semantically reliable robot detections; ownership remains uncertain unless
the cube and a track show repeated co-motion.
"""
import math
from dataclasses import fields

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import Cube
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from robot_navigation.mission2 import Mission2Config, sector_clearances
from robot_navigation.mission2_bt_experiment import (
    BehaviorTreeConfig,
    ExperimentObservation,
    Mission2BTExperiment,
    MPPIConfig,
    OpponentFilterConfig,
)
from robot_navigation.mission2_lidar_opponents import LidarOpponentConfig, LidarOpponentTracker


class Mission2BTExperimentNode(Node):
    def __init__(self):
        super().__init__('mission2_bt_experiment_node')
        defaults = Mission2Config()
        for field in defaults.__dataclass_fields__.values():
            self.declare_parameter(field.name, getattr(defaults, field.name))
        tree_defaults = BehaviorTreeConfig()
        for name, value in tree_defaults.__dict__.items():
            self.declare_parameter(f'bt_{name}', value)
        tracker_defaults = OpponentFilterConfig()
        for name, value in tracker_defaults.__dict__.items():
            self.declare_parameter(f'kalman_{name}', value)
        mppi_defaults = MPPIConfig()
        for name, value in mppi_defaults.__dict__.items():
            self.declare_parameter(f'mppi_{name}', value)
        lidar_opponent_defaults = LidarOpponentConfig()
        for field in fields(LidarOpponentConfig):
            self.declare_parameter(f'lidar_opp_{field.name}', getattr(lidar_opponent_defaults, field.name))

        self.declare_parameter('allow_motion', False)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cube_topic', '/perception/cube')
        self.declare_parameter('boundary_topic', '/perception/boundary')
        self.declare_parameter('self_filter_range_m', 0.12)
        self.declare_parameter('scan_yaw_deg', 180.0)
        self.declare_parameter('scan_direction', -1.0)
        self.declare_parameter('odom_timeout_s', 0.5)
        self.declare_parameter('boundary_stop_timeout_s', 0.25)
        self.declare_parameter('gripper_open_service', '/gripper_node/open')
        self.declare_parameter('gripper_close_service', '/gripper_node/close')
        self.declare_parameter('gripper_timeout_s', 5.0)

        mission_cfg = Mission2Config(**{
            name: self.get_parameter(name).value
            for name in Mission2Config.__dataclass_fields__
        })
        tree_cfg = BehaviorTreeConfig(**{
            name: self.get_parameter(f'bt_{name}').value
            for name in tree_defaults.__dict__
        })
        tracker_cfg = OpponentFilterConfig(**{
            name: self.get_parameter(f'kalman_{name}').value
            for name in tracker_defaults.__dict__
        })
        mppi_cfg = MPPIConfig(**{
            name: self.get_parameter(f'mppi_{name}').value
            for name in mppi_defaults.__dict__
        })
        lidar_opponent_cfg = LidarOpponentConfig(**{
            field.name: self.get_parameter(f'lidar_opp_{field.name}').value
            for field in fields(LidarOpponentConfig)
        })
        self.controller = Mission2BTExperiment(mission_cfg, tree_cfg, tracker_cfg, mppi_cfg)
        self.lidar_opponent_tracker = LidarOpponentTracker(lidar_opponent_cfg)
        self.allow_motion = bool(self.get_parameter('allow_motion').value)
        self.enabled = False
        self.start_requested = False
        self.open_started_at = None
        self.fault = ''
        self.capture_pending = False
        self.capture_started_at = None
        self.capture_attempts = 0
        self.possession = None
        self.pose = None
        self.pose_received_at = None
        self.clearances = None
        self.scan_received_at = None
        self.boundary_xy = None
        self.boundary_received_at = None
        self.cube = None
        self.cube_received_at = None
        self.opponent_measurements = ()
        self.opponent_received_at = None
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.started_at = None
        self._last_warn = {}

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_approach', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.create_subscription(Cube, self.get_parameter('cube_topic').value, self.on_cube, 10)
        self.create_subscription(PointStamped, self.get_parameter('boundary_topic').value,
                                 self.on_boundary, 10)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.open_client = self.create_client(Trigger,
                                              self.get_parameter('gripper_open_service').value)
        self.close_client = self.create_client(Trigger,
                                               self.get_parameter('gripper_close_service').value)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.on_timer)
        self.get_logger().warn(
            '실험 노드: 기본 비활성화. LiDAR compact-cluster 상대 추적은 실험용이며 실제 대상 검증이 필요합니다.'
        )

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, msg):
        now = self.now()
        self.clearances = sector_clearances(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
            float(self.get_parameter('scan_yaw_deg').value),
            float(self.get_parameter('scan_direction').value),
            float(self.get_parameter('self_filter_range_m').value),
        )
        self.scan_received_at = now
        if self.pose is None:
            self.opponent_measurements = ()
            self.opponent_received_at = None
            return
        cube_world = None
        cube_visible = False
        if (self.cube is not None and self.cube_received_at is not None
                and now - self.cube_received_at <= self.controller.mission_cfg.cube_max_age_s
                and self.cube.state == Cube.TRACKING):
            c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
            cube_world = (self.pose[0] + c * float(self.cube.x) - s * float(self.cube.y),
                          self.pose[1] + s * float(self.cube.x) + c * float(self.cube.y))
            cube_visible = True
        try:
            self.opponent_measurements = self.lidar_opponent_tracker.update(
                msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max,
                now, self.pose, cube_xy_world=cube_world, cube_visible=cube_visible,
            )
            self.opponent_received_at = now
        except (ValueError, FloatingPointError, np.linalg.LinAlgError) as exc:
            self.lidar_opponent_tracker.reset()
            self.opponent_measurements = ()
            self.opponent_received_at = None
            self._warn('lidar-opponent', f'LiDAR rival cluster tracker reset: {exc}')

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw)
        self.pose_received_at = self.now()

    def on_cube(self, msg):
        self.cube = msg
        self.cube_received_at = self.now()

    def on_boundary(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.boundary_xy = None
            self.boundary_received_at = None
            self._warn('boundary_frame', '경계 입력 frame_id 불일치, 안전 정지')
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y) and x >= 0.0):
            self.boundary_xy = None
            self.boundary_received_at = None
            return
        self.boundary_xy = (x, y)
        self.boundary_received_at = self.now()

    def on_enable(self, request, response):
        if not request.data:
            self.enabled = False
            self.start_requested = False
            self.capture_pending = False
            self.capture_started_at = None
            self.possession = None
            self.fault = ''
            self.controller.tracker.reset()
            self.controller.ownership = 'UNKNOWN'
            self.lidar_opponent_tracker.reset()
            self.opponent_measurements = ()
            self.opponent_received_at = None
            self._publish_stop()
            response.success, response.message = True, 'disabled; zero command published'
            return response
        if self.fault:
            response.success = False
            response.message = f'fault is latched; send enable=false, inspect, then retry: {self.fault}'
            self._publish_stop()
            return response
        if not self.allow_motion:
            response.success = False
            response.message = '실험 안전잠금 상태: launch의 allow_motion:=true가 필요합니다'
            self._publish_stop()
            return response
        if self.enabled or self.start_requested:
            response.success, response.message = True, 'already enabled or gripper opening'
            return response
        if not self._required_inputs_fresh():
            response.success = False
            response.message = '신선한 /scan, /odom, /perception/boundary 입력이 필요합니다'
            self._publish_stop()
            return response
        if not self.open_client.service_is_ready():
            response.success = False
            response.message = '그리퍼 open 서비스가 준비되지 않았습니다'
            self._publish_stop()
            return response
        self.start_requested = True
        self.open_started_at = self.now()
        future = self.open_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_opened)
        response.success, response.message = True, '그리퍼 열림 확인 후 활성화'
        return response

    def _on_opened(self, future):
        if not self.start_requested:
            return
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            self.fault = f'그리퍼 초기화 서비스 실패: {exc}'
        if result is None or not result.success:
            self.start_requested = False
            self.enabled = False
            self.fault = self.fault or '그리퍼 열림 확인 실패'
            self._publish_stop()
            return
        self.possession = False
        self.capture_attempts = 0
        self.started_at = self.now()
        self.start_requested = False
        self.enabled = True
        self.get_logger().info('실험 주행 활성화; 즉시 정지하려면 /mission2_bt_experiment_node/enable false')

    def _required_inputs_fresh(self):
        now = self.now()
        scan_age = math.inf if self.scan_received_at is None else now - self.scan_received_at
        odom_age = math.inf if self.pose_received_at is None else now - self.pose_received_at
        boundary_age = math.inf if self.boundary_received_at is None else now - self.boundary_received_at
        return (self.clearances is not None
                and 0.0 <= scan_age <= self.controller.mission_cfg.scan_max_age_s
                and self.pose is not None
                and 0.0 <= odom_age <= float(self.get_parameter('odom_timeout_s').value)
                and self.boundary_xy is not None
                and 0.0 <= boundary_age <= float(self.get_parameter('boundary_stop_timeout_s').value))

    def _request_close(self):
        if self.capture_pending:
            return
        limit = int(self.get_parameter('capture_retry_limit').value) + 1
        if self.capture_attempts >= limit:
            self._latch_fault('파지 시도 제한 초과')
            return
        if not self.close_client.service_is_ready():
            self._latch_fault('그리퍼 close 서비스 없음')
            return
        self.capture_attempts += 1
        self.capture_pending = True
        self.capture_started_at = self.now()
        future = self.close_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_closed)

    def _on_closed(self, future):
        if not self.capture_pending:
            return
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            self.fault = f'그리퍼 close 실패: {exc}'
        if result is None:
            self._latch_fault(self.fault or '그리퍼 close 응답 없음')
            return
        if result.success:
            self.capture_pending = False
            self.capture_started_at = None
            self.possession = True
            self.get_logger().info('그리퍼가 큐브 확보를 보고함; 방어 상태 유지')
            return
        if not str(result.message).startswith('empty'):
            self._latch_fault(f'그리퍼 확보 결과 불명: {result.message}')
            return
        limit = int(self.get_parameter('capture_retry_limit').value) + 1
        if self.capture_attempts >= limit:
            self._latch_fault('빈손 파지 재시도 제한 초과')
            return
        if not self.open_client.service_is_ready():
            self._latch_fault('빈손 파지 뒤 그리퍼 open 서비스 없음')
            return
        future = self.open_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_reopened)

    def _on_reopened(self, future):
        if not self.capture_pending:
            return
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            self.fault = f'그리퍼 reopen 실패: {exc}'
        if result is None or not result.success:
            self._latch_fault(self.fault or '빈손 뒤 그리퍼 열림 확인 실패')
            return
        self.capture_pending = False
        self.capture_started_at = None
        self.possession = False
        self.get_logger().warn('빈손 파지; 큐브 재검출을 기다립니다')

    def on_timer(self):
        if (self.start_requested and self.open_started_at is not None
                and self.now() - self.open_started_at > float(self.get_parameter('gripper_timeout_s').value)):
            self._latch_fault('그리퍼 초기 열림 응답 시간 초과')
        if not self.enabled or self.fault:
            self._publish_stop()
            self._status('SAFE_STOP' if self.fault else 'IDLE', self.fault or 'disabled')
            return
        now = self.now()
        if self.capture_pending:
            if (self.capture_started_at is not None
                    and now - self.capture_started_at > float(self.get_parameter('gripper_timeout_s').value)):
                self._latch_fault('그리퍼 응답 시간 초과')
            self._publish_stop()
            self._status('CAPTURE_PENDING', 'waiting for gripper service')
            return
        if not self._required_inputs_fresh():
            self._latch_fault('scan/odom/boundary input stale; inspect before re-arming')
            self._status('SAFE_STOP', self.fault)
            return

        try:
            decision = self.controller.step(self._observation(now))
            self._apply_decision(decision)
            self._status(decision.action,
                         f'BT={decision.bt_node} owner={decision.ownership} {decision.reason}')
        except Exception as exc:  # noqa: BLE001 - controller fault must stop motors
            self._latch_fault(f'컨트롤러 예외: {exc}')

    def _observation(self, now_s):
        boundary_x, boundary_y = self.boundary_xy
        cube = self.cube
        tracked = cube is not None and cube.state == Cube.TRACKING
        cube_age = math.inf if self.cube_received_at is None else now_s - self.cube_received_at
        opponent_age = math.inf if self.opponent_received_at is None else now_s - self.opponent_received_at
        measurements = (self.opponent_measurements
                        if opponent_age <= self.controller.mission_cfg.opponent_max_age_s else ())
        # Consume scan-derived detections once. Repeating the same 10 Hz point
        # at every 20 Hz control tick would bias the Kalman velocity update.
        self.opponent_measurements = ()
        return ExperimentObservation(
            now_s=now_s,
            elapsed_s=now_s - (self.started_at if self.started_at is not None else now_s),
            enabled=self.enabled,
            scan_age_s=now_s - self.scan_received_at,
            clearances_m=self.clearances,
            boundary_valid=self.boundary_xy is not None,
            boundary_age_s=now_s - self.boundary_received_at,
            boundary_distance_m=math.hypot(boundary_x, boundary_y),
            boundary_bearing_rad=math.atan2(boundary_y, boundary_x),
            robot_pose_world=self.pose,
            possession=self.possession,
            cube_age_s=cube_age,
            cube_range_m=float(cube.distance) if tracked else None,
            cube_bearing_rad=float(cube.bearing) if tracked else None,
            cube_confidence=float(cube.confidence) if tracked else 0.0,
            opponent_measurements=measurements,
        )

    def _apply_decision(self, decision):
        if decision.action == 'CAPTURE_REQUEST':
            self._publish_stop()
            self._request_close()
            return
        if decision.action == 'FINISHED':
            self.enabled = False
            self._publish_stop()
            return
        if not all(math.isfinite(v) for v in (decision.linear_mps, decision.angular_rps)):
            self._latch_fault('비유한 속도 명령')
            return
        max_speed = min(self.controller.mission_cfg.max_speed_mps,
                        self.controller.mppi.cfg.max_speed_mps)
        max_turn = min(self.controller.mission_cfg.max_turn_rps,
                       self.controller.mppi.cfg.max_turn_rps)
        linear = max(0.0, min(max_speed, decision.linear_mps))
        angular = max(-max_turn, min(max_turn, decision.angular_rps))
        self._publish(linear, angular)

    def _latch_fault(self, message):
        self.fault = message
        self.enabled = False
        self.start_requested = False
        self.capture_pending = False
        self.capture_started_at = None
        self.possession = None
        self.controller.tracker.reset()
        self.lidar_opponent_tracker.reset()
        self.opponent_measurements = ()
        self.opponent_received_at = None
        self._publish_stop()
        self.get_logger().error(message)

    def _warn(self, key, message):
        now = self.now()
        if now - self._last_warn.get(key, -math.inf) >= 2.0:
            self.get_logger().warn(message)
            self._last_warn[key] = now

    def _status(self, action, reason):
        self.status_pub.publish(String(data=f'{action}: {reason}'))

    def _publish_stop(self):
        self._publish(0.0, 0.0)

    def _publish(self, linear, angular):
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.twist.linear.x = float(linear)
        message.twist.angular.z = float(angular)
        self.cmd_pub.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = Mission2BTExperimentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._publish_stop()
        node.destroy_node()
        rclpy.try_shutdown()
