"""ROS adapter for the reusable camera/gripper pipeline and Mission 2 strategy.

The elimination line comes from two sources, the camera's /perception/boundary
point and the LiDAR wall fit, and the nearer one is used so that one wrong source
cannot move the line farther away. Only when neither is fresh does
Mission2Controller return SAFE_STOP and this node publish zero velocity.
"""
import math
from dataclasses import fields
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import Cube
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger

from mission2.field import FieldConfig, estimate_field
from mission2.controller import (
    Mission2Config,
    Mission2Controller,
    Mission2Input,
    sector_clearances,
)
from cube_perception.approach import Approach, ApproachConfig, scan_points


class Mission2Node(Node):
    def __init__(self):
        super().__init__('mission2_node')
        defaults = Mission2Config()
        for field in fields(Mission2Config):
            self.declare_parameter(field.name, getattr(defaults, field.name))
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('use_stamped', True)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('cube_timeout', 0.5)
        self.declare_parameter('odom_max_age_s', 0.5)
        self.declare_parameter('cube_topic', '/perception/cube')
        self.declare_parameter('boundary_topic', '/perception/boundary')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('gripper_open_service', '/gripper_node/open')
        self.declare_parameter('gripper_close_service', '/gripper_node/close')
        self.declare_parameter('gripper_timeout_s', 5.0)
        camera_share = Path(get_package_share_directory('cube_perception'))
        share = Path(get_package_share_directory('mission2'))
        self.declare_parameter('approach_config', str(camera_share / 'config' / 'approach.yaml'))
        self.declare_parameter('approach_overrides', str(share / 'config' / 'mission2_approach.yaml'))
        self.declare_parameter('scan_yaw_deg', 180.0)
        self.declare_parameter('scan_direction', -1.0)
        self.declare_parameter('self_filter_range_m', 0.12)
        self.declare_parameter('avoid_cube_commit_m', 0.5)
        field_defaults = FieldConfig()
        for field in fields(FieldConfig):
            self.declare_parameter(f'field_{field.name}', getattr(field_defaults, field.name))
        self.field_cfg = FieldConfig(**{
            field.name: self.get_parameter(f'field_{field.name}').value for field in fields(FieldConfig)
        })

        cfg = Mission2Config(**{
            field.name: self.get_parameter(field.name).value for field in fields(Mission2Config)
        })
        self.controller = Mission2Controller(cfg)
        self.approach = Approach(self._load_approach_config())
        self.enabled = False
        self.start_requested = bool(self.get_parameter('start_enabled').value)
        self.gripper_ready = False
        self.possession = None
        self.capture_pending = False
        self.capture_started_at = None
        self.capture_attempts = 0
        self.fault = ''
        self.cube = None
        self.cube_received_at = None
        self.boundary = None
        self.boundary_received_at = None
        self.scan = None
        self.scan_received_at = None
        self.pose_xy = None
        self.pose = None
        self.pose_received_at = None
        self.lidar_points = []
        self.field = None
        self.use_stamped = bool(self.get_parameter('use_stamped').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.self_filter_range = float(self.get_parameter('self_filter_range_m').value)

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_approach', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(Cube, self.get_parameter('cube_topic').value, self.on_cube, 10)
        self.create_subscription(PointStamped, self.get_parameter('boundary_topic').value,
                                 self.on_boundary, 10)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.open_client = self.create_client(Trigger, self.get_parameter('gripper_open_service').value)
        self.close_client = self.create_client(Trigger, self.get_parameter('gripper_close_service').value)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.on_timer)

        if self.start_requested:
            self._open_for_start()
        self.get_logger().info('Mission 2 노드 준비 (카메라와 LiDAR 경계가 모두 없으면 안전 정지)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cube(self, msg):
        self.cube = msg
        self.cube_received_at = self.now()

    def on_boundary(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame_id:
            self.boundary = None
            self.boundary_received_at = None
            self.get_logger().warn('경계 좌표 frame_id 불일치, 입력 무효', throttle_duration_sec=2.0)
            return
        x, y = float(msg.point.x), float(msg.point.y)
        if not (math.isfinite(x) and math.isfinite(y) and x >= 0.0):
            self.boundary = None
            self.boundary_received_at = None
            return
        self.boundary = (x, y)
        self.boundary_received_at = self.now()

    def on_scan(self, msg):
        self.scan = sector_clearances(msg.ranges, msg.angle_min, msg.angle_increment,
                                      msg.range_min, msg.range_max,
                                      float(self.get_parameter('scan_yaw_deg').value),
                                      float(self.get_parameter('scan_direction').value),
                                      self.self_filter_range)
        self.lidar_points = scan_points(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min,
            float(self.get_parameter('scan_yaw_deg').value),
            float(self.get_parameter('scan_direction').value), self.self_filter_range,
        )
        self.field = estimate_field(self.lidar_points, self.field_cfg)
        self.scan_received_at = self.now()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw)
        self.pose_xy = self.pose[:2]
        self.pose_received_at = self.now()

    def on_enable(self, request, response):
        if not request.data:
            self.enabled = False
            self.start_requested = False
            self.capture_pending = False
            self.capture_started_at = None
            self.fault = ''
            self.controller.reset()
            self.approach.stop()
            self._publish(0.0, 0.0)
            response.success, response.message = True, 'disabled'
            return response
        if self.enabled or self.start_requested:
            response.success, response.message = True, 'already enabled or gripper opening'
            return response
        if self.scan is None or (self.boundary is None and not (self.field and self.field.valid)):
            response.success = False
            response.message = '필수 안전 센서 데이터(/scan, 경계 추정) 대기 중'
            return response
        self.start_requested = True
        self._open_for_start()
        response.success = True
        response.message = '그리퍼 초기화 후 시작'
        return response

    def _open_for_start(self):
        if not self.open_client.service_is_ready():
            self.start_requested = False
            self.fault = 'gripper open service unavailable'
            self.get_logger().error(self.fault)
            return
        future = self.open_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_opened)

    def _on_opened(self, future):
        if not self.start_requested:
            return
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            self.fault = f'gripper open failed: {exc}'
        if result is None or not result.success:
            self.start_requested = False
            self.enabled = False
            self.fault = self.fault or 'gripper did not confirm open'
            self.get_logger().error(self.fault)
            self._publish(0.0, 0.0)
            return
        self.gripper_ready = True
        self.possession = False
        self.capture_attempts = 0
        self.enabled = self.start_requested
        self.controller.reset()
        self.approach.start()
        self.get_logger().info('Mission 2 시작 준비 완료')

    def _request_close(self):
        if self.capture_pending:
            return
        if self.capture_attempts >= int(self.controller.cfg.capture_retry_limit) + 1:
            self.enabled = False
            self.fault = 'capture retry limit reached; stopped for safety'
            self.get_logger().error(self.fault)
            return
        if not self.close_client.service_is_ready():
            self.fault = 'gripper close service unavailable'
            self.enabled = False
            self.get_logger().error(self.fault)
            return
        self.capture_pending = True
        self.capture_attempts += 1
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
            self.fault = f'gripper close failed: {exc}'
        if result is None:
            self.capture_pending = False
            self.capture_started_at = None
            self.enabled = False
            self.possession = None
            self.get_logger().error(self.fault or 'gripper close returned no response')
            self._publish(0.0, 0.0)
            return
        if result.success:
            self.capture_pending = False
            self.capture_started_at = None
            self.possession = True
            self.approach.finish()
            self.get_logger().info(f'큐브 확보 확인: {result.message}')
            return
        if not str(result.message).startswith('empty'):
            self.capture_pending = False
            self.capture_started_at = None
            self.enabled = False
            self.possession = None
            self.fault = f'gripper capture could not be verified: {result.message}'
            self.get_logger().error(self.fault)
            self._publish(0.0, 0.0)
            return
        self.possession = False
        self.get_logger().warn(f'큐브 미확보: {result.message}; 그리퍼를 열고 재접근')
        if self.capture_attempts >= int(self.controller.cfg.capture_retry_limit) + 1:
            self.enabled = False
            self.fault = 'capture retry limit reached; stopped after empty grasp'
            self.get_logger().error(self.fault)
            self._publish(0.0, 0.0)
            return
        if self.open_client.service_is_ready():
            self.capture_started_at = self.now()
            future = self.open_client.call_async(Trigger.Request())
            future.add_done_callback(self._on_reopened_after_empty)
        else:
            self.capture_pending = False
            self.capture_started_at = None
            self.enabled = False
            self.fault = 'cannot reopen gripper after empty capture'

    def _on_reopened_after_empty(self, future):
        if not self.capture_pending:
            return
        self.capture_pending = False
        self.capture_started_at = None
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            self.fault = f'gripper reopen failed: {exc}'
        if result is None or not result.success:
            self.enabled = False
            self.fault = self.fault or 'gripper did not confirm reopen after empty capture'
            self.get_logger().error(self.fault)
            self._publish(0.0, 0.0)
        else:
            self.approach.missed(self.now())

    def on_timer(self):
        if not self.enabled or self.fault:
            self._publish(0.0, 0.0)
            self._publish_status('SAFE_STOP' if self.fault else 'IDLE', self.fault)
            return
        if (self.pose is None or self.pose_received_at is None
            or self.now() - self.pose_received_at > float(self.get_parameter('odom_max_age_s').value)):
            self._publish(0.0, 0.0)
            self._publish_status('SAFE_STOP', 'odometry missing or stale')
            return
        if (self.capture_pending and self.capture_started_at is not None
            and self.now() - self.capture_started_at > float(self.get_parameter('gripper_timeout_s').value)):
            self.capture_pending = False
            self.enabled = False
            self.possession = None
            self.fault = 'gripper close timeout; stopped for manual inspection'
            self.get_logger().error(self.fault)
            self._publish(0.0, 0.0)
            self._publish_status('SAFE_STOP', self.fault)
            return
        if self.capture_pending:
            self._publish(0.0, 0.0)
            self._publish_status('CAPTURE_PENDING', 'waiting for gripper confirmation')
            return

        now = self.now()
        scan_age = math.inf if self.scan_received_at is None else now - self.scan_received_at
        cube_age = math.inf if self.cube_received_at is None else now - self.cube_received_at
        boundary_distance, boundary_bearing, boundary_age, all_round = self._nearest_boundary(now, scan_age)
        boundary_lines = self.field.boundary_lines if all_round else ()
        if all_round and boundary_distance < self.field.boundary_distance_m:
            boundary_lines += ((boundary_distance, boundary_bearing),)
        cube = self.cube
        tracked = cube is not None and cube.state == Cube.TRACKING
        field = self.field
        obs = Mission2Input(
            now_s=now,
            enabled=True,
            scan_age_s=scan_age,
            clearances_m=self.scan or (),
            boundary_valid=boundary_distance is not None,
            boundary_age_s=boundary_age,
            boundary_distance_m=boundary_distance,
            boundary_bearing_rad=boundary_bearing,
            boundary_all_round=all_round,
            boundary_lines=boundary_lines,
            threats=field.threats if field is not None else (),
            avoid_suppressed=self._cube_committed(tracked, cube, cube_age),
            cube_age_s=cube_age,
            cube_range_m=float(cube.distance) if tracked else None,
            cube_bearing_rad=float(cube.bearing) if tracked else None,
            cube_confidence=float(cube.confidence) if tracked else 0.0,
            possession=self.possession,
            pose_xy_m=self.pose_xy,
            pose_yaw_rad=self.pose[2] if self.pose is not None else None,
            # No validated opponent classifier is wired yet. Their bodies still
            # appear as LiDAR obstacles in clearances_m, so movement is conservative.
            opponents=(),
        )
        command = self.controller.step(obs)
        boundary_override = command.phase.startswith((
            'EDGE_', 'SAFE_', 'STUCK_', 'RECOVERY_', 'OBSTACLE_STOP', 'CAPTURE_STOP',
            'OWNERSHIP_', 'OPPONENT_', 'CROWD_', 'AVOID_'
        ))
        if boundary_override or command.phase in ('DEFEND', 'FINISHED', 'VERIFY', 'IDLE'):
            self._publish(command.linear_mps, command.angular_rps)
        else:
            fresh_cube = cube if (tracked and cube_age <= float(self.get_parameter('cube_timeout').value)) else None
            approach_command = self.approach.step(fresh_cube, self.pose, self.lidar_points, now)
            if self.approach.phase == 'CAPTURED' and not self.capture_pending:
                self._request_close()
                self._publish(0.0, 0.0)
            elif approach_command is not None:
                self._publish(approach_command.linear, approach_command.angular)
            else:
                self._publish(command.linear_mps, command.angular_rps)
        self._publish_status(command.phase, command.reason)

    def _nearest_boundary(self, now, scan_age):
        """Return (distance, bearing, age, all_round) of the nearer fresh boundary source."""
        max_age = self.controller.cfg.boundary_max_age_s
        sources = []
        if self.boundary is not None and self.boundary_received_at is not None:
            age = now - self.boundary_received_at
            if age <= max_age:
                x, y = self.boundary
                sources.append((math.hypot(x, y), math.atan2(y, x), age))
        all_round = self.field is not None and self.field.valid and scan_age <= max_age
        if all_round:
            sources.append((self.field.boundary_distance_m, self.field.boundary_bearing_rad, scan_age))
        if not sources:
            return None, None, math.inf, False
        distance, bearing, age = min(sources)
        return distance, bearing, age, all_round

    def _cube_committed(self, tracked, cube, cube_age):
        if self.possession:
            return False
        if self.approach.phase in ('CREEP', 'CAPTURED'):
            return True
        return (tracked and cube_age <= float(self.get_parameter('cube_timeout').value)
                and float(cube.distance) <= float(self.get_parameter('avoid_cube_commit_m').value))

    def _load_approach_config(self):
        base_path = self.get_parameter('approach_config').value
        overrides_path = self.get_parameter('approach_overrides').value
        with open(base_path, encoding='utf-8') as source:
            base = yaml.safe_load(source)['approach_node']['ros__parameters']
        with open(overrides_path, encoding='utf-8') as source:
            overrides = yaml.safe_load(source)['mission2_node']['approach_overrides']
        values = {field.name: base.get(field.name, getattr(ApproachConfig(), field.name))
                  for field in fields(ApproachConfig)}
        values.update(overrides)
        return ApproachConfig(**values)

    def _publish(self, linear, angular):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.twist.linear.x = float(linear)
        msg.twist.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def _publish_status(self, phase, reason):
        ownership = self.controller.ownership_state
        self.status_pub.publish(String(data=f'{phase} ownership={ownership}: {reason}'))


def main(args=None):
    rclpy.init(args=args)
    node = Mission2Node()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node._publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()
