"""임무 2 경기 노드 mission2_node. 설계: docs/architecture/mission2/fsm.md

매 주기:
  1. 센서를 모아 Mission2Input을 만든다.
  2. Mission2Fsm.step()으로 상태(RUSH, HOLD, ROAM, SCAN, APPROACH)를 정한다.
  3. Mission2Controller.override()가 안전 규칙(SAFE_STOP > EDGE_ESCAPE > AVOID)으로 명령을 내면 그것을 보낸다.
  4. 아니면 상태의 동작을 보낸다. RUSH·APPROACH의 정렬·서행·집기는 cube_perception의 Approach 상태 머신이 한다.

탈락선은 카메라 /perception/boundary와 LiDAR 벽 추정 중 더 가까운 값을 쓴다. 한쪽이 틀려도 선이 멀어지지 않게 하기 위해서다.
둘 다 없으면 SAFE_STOP으로 멈춘다.
큐브 확보 여부는 /gripper_node/state(HOLDING, LOST 등)를 계속 받아 판단한다.
"""
import json
import math
from dataclasses import fields
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from robot_interfaces.msg import Cube
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from mission2.behaviors import BehaviorConfig, Behaviors
from mission2.field import FieldConfig, estimate_field
from mission2.capture_guard import CaptureGuard, CaptureGuardConfig
from mission2.fsm import FsmConfig, FsmInput, HoldPhase, Mission2Fsm, State, relative_to, to_odom
from mission2.tracker import OpponentTracker, TrackerConfig, avoid_flags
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
        self._steady = Clock(clock_type=ClockType.STEADY_TIME)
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
        # 그리퍼 고장(시간 초과, 응답 없음, 확인 실패) 뒤 집기를 쉬는 시간과, 남은 경기 동안 집기를 그만두는 연속 고장 수
        self.declare_parameter('gripper_retry_s', 3.0)
        self.declare_parameter('gripper_fault_limit', 3)
        self.declare_parameter('gripper_state_topic', '/gripper_node/state')
        self.declare_parameter('gripper_state_max_age_s', 1.0)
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

        fsm_cfg = self._prefixed_config('fsm_', FsmConfig)
        behavior_cfg = self._prefixed_config('behavior_', BehaviorConfig)
        tracker_cfg = self._prefixed_config('tracker_', TrackerConfig)

        cfg = Mission2Config(**{
            field.name: self.get_parameter(field.name).value for field in fields(Mission2Config)
        })
        self.controller = Mission2Controller(cfg)
        self.fsm = Mission2Fsm(fsm_cfg)
        self.behaviors = Behaviors(self.controller, behavior_cfg)
        self.tracker = OpponentTracker(tracker_cfg)
        self.gripper_state = None
        self.gripper_state_at = None
        self.capture_failed_event = False
        self.approach = Approach(self._load_approach_config())
        self.enabled = False
        self.start_requested = bool(self.get_parameter('start_enabled').value)
        self.gripper_ready = False
        self.possession = None
        self.capture_pending = False
        self.capture_started_at = None
        self.capture_attempts = 0
        self.capture_guard = CaptureGuard(CaptureGuardConfig(
            retry_s=float(self.get_parameter('gripper_retry_s').value),
            fault_limit=int(self.get_parameter('gripper_fault_limit').value)))
        self.reopen_pending = False     # 고장 뒤 쉬는 시간이 끝나면 HOLDING이 아닐 때 집게를 연다
        self.fault = ''
        self.cube = None
        self.cube_received_at = None
        self.boundary = None
        self.boundary_received_at = None
        self.scan = None
        self.scan_received_at = None
        self.pose_xy = None
        self.pose = None
        self.raw_pose = None           # 오도메트리 그대로. self.pose는 출발 자세(odom_anchor) 기준
        self.odom_anchor = None
        self.pose_received_at = None
        self.lidar_points = []
        self.field = None
        self.last_cube_xy = None       # 마지막으로 본 큐브 (오도메트리). ROAM이 그쪽을 감시한다
        self.last_cube_at = None
        self.use_stamped = bool(self.get_parameter('use_stamped').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.self_filter_range = float(self.get_parameter('self_filter_range_m').value)

        self.cmd_pub = self.create_publisher(TwistStamped, 'cmd_vel_approach', 10)
        self.status_pub = self.create_publisher(String, '~/status', 10)
        # 확정된 상대 추적 (JSON: id, x, y, vx, vy, unseen_s). 실기 확인·녹화용
        self.opponents_pub = self.create_publisher(String, '~/opponents', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        # 출발 준비됨: 센서(/scan, 경계)가 있고 그리퍼가 열려 있다. 출발 대기 노드(starter.py)가 보고 ready를 알린다
        self.ready_pub = self.create_publisher(Bool, '~/ready', latched)
        self.enabled_pub = self.create_publisher(Bool, '~/enabled', latched)
        self.last_ready = None
        self.create_subscription(Cube, self.get_parameter('cube_topic').value, self.on_cube, 10)
        self.create_subscription(PointStamped, self.get_parameter('boundary_topic').value,
                                 self.on_boundary, 10)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        # gripper_node는 ~/state를 transient_local로 낸다. 같은 QoS로 받아야 켜자마자 마지막 값(OPEN)을 받는다
        self.create_subscription(String, self.get_parameter('gripper_state_topic').value,
                                 self.on_gripper_state, latched)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.open_client = self.create_client(Trigger, self.get_parameter('gripper_open_service').value)
        self.close_client = self.create_client(Trigger, self.get_parameter('gripper_close_service').value)
        self.create_timer(1.0 / float(self.get_parameter('rate_hz').value), self.on_timer)
        self.create_timer(0.2, self._publish_ready)
        self.enabled_pub.publish(Bool(data=False))

        if self.start_requested:
            self._open_for_start()
        self.get_logger().info('Mission 2 노드 준비 (카메라와 LiDAR 경계가 모두 없으면 안전 정지)')

    def now(self):
        """판단에 쓰는 시각 (초). 시스템 시계가 아니라 부팅 뒤 흐른 시간(steady)이다.

        Pi는 켜진 직후 시계가 틀려 있다가 NTP가 잡히는 순간 시계를 바꾼다. 2026-11-03 준비 상태에서 22분쯤
        기다리는 동안 시계가 뒤로 바뀌어 tracker가 'time must not go backwards'로 예외를 내고 노드가 죽었다.
        나이·경기 시간·FSM 타이머·tracker는 모두 이 값만 쓴다. 메시지 stamp는 _publish에서 ROS 시계를 쓴다."""
        return self._steady.now().nanoseconds * 1e-9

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
        if self.pose is not None:
            ahead = self.field_cfg.axle_ahead_of_lidar_m
            centres = [to_odom(self.pose, x - ahead, y) for x, y in self.field.threat_centers]
            self.tracker.update(self.scan_received_at, centres)
        # 출발 전에도 낸다. 실기에서 상대가 어떻게 잡히는지 미리 볼 수 있게
        self._publish_opponents(self.tracker.confirmed(self.scan_received_at))

    def on_gripper_state(self, msg):
        self.gripper_state = msg.data
        self.gripper_state_at = self.now()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.raw_pose = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y), yaw)
        self.pose = relative_to(self.raw_pose, self.odom_anchor)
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
            self.fsm.stop(self.now())
            self._publish(0.0, 0.0)
            self.enabled_pub.publish(Bool(data=False))
            response.success, response.message = True, 'disabled'
            return response
        if self.enabled or self.start_requested:
            response.success, response.message = True, 'already enabled or gripper opening'
            return response
        if not self._sensors_ready():
            response.success = False
            response.message = '필수 안전 센서 데이터(/scan, 경계 추정) 대기 중'
            return response
        self.start_requested = True
        if self.gripper_state == 'OPEN':
            # 그리퍼가 이미 열려 있으면 다시 열지 않고 바로 출발한다 (go 뒤 최대한 빨리)
            self._begin_match()
            response.success, response.message = True, '출발'
            return response
        self._open_for_start()
        response.success = True
        response.message = '그리퍼 초기화 후 시작'
        return response

    def _sensors_ready(self):
        return self.scan is not None and (self.boundary is not None or bool(self.field and self.field.valid))

    def _publish_ready(self):
        ready = self._sensors_ready() and self.gripper_state == 'OPEN'
        if ready != self.last_ready:
            self.last_ready = ready
            self.ready_pub.publish(Bool(data=ready))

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
        self._begin_match()

    def _begin_match(self):
        self.gripper_ready = True
        self.possession = False
        self.capture_attempts = 0
        self.capture_guard.reset()
        self.reopen_pending = False
        self.enabled = self.start_requested
        # 경기장 좌표를 출발 자세에 맞춘다 (fsm.relative_to). 출발 전 기록은 옛 좌표라 버린다
        if self.raw_pose is not None:
            self.odom_anchor = self.raw_pose
            self.pose = relative_to(self.raw_pose, self.odom_anchor)
            self.pose_xy = self.pose[:2]
        self.tracker.reset()
        self.last_cube_xy, self.last_cube_at = None, None
        self.controller.reset()
        # 경기 시간은 출발 신호부터 센다. 출발 돌진은 안전 규칙(override)을 건너뛰므로 override가 처음 불릴 때 세면 늦다
        self.controller.start_match(self.now())
        self.approach.start()
        self.fsm.start(self.now())
        self.behaviors.start_launch(self.now())
        self.enabled_pub.publish(Bool(data=True))
        self.get_logger().info('Mission 2 출발: RUSH (출발 돌진)')

    def _request_close(self):
        if self.capture_pending:
            return
        if not self.capture_guard.allow(self.now()):
            # 고장 뒤 쉬는 중: 빈손 집기처럼 물러나 다시 찾는다
            self.approach.missed(self.now())
            self.capture_failed_event = True
            return
        if not self.close_client.service_is_ready():
            self._capture_fault('gripper close service unavailable')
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
            reason, self.fault = self.fault or 'gripper close returned no response', ''
            self._capture_fault(reason)
            return
        if result.success:
            self.capture_guard.ok()
            self.capture_pending = False
            self.capture_started_at = None
            self.possession = True
            self.approach.finish()
            self.get_logger().info(f'큐브 확보 확인: {result.message}')
            return
        if not str(result.message).startswith('empty'):
            self._capture_fault(f'gripper capture could not be verified: {result.message}')
            return
        self.capture_guard.ok()
        self.possession = False
        self.get_logger().warn(f'큐브 미확보: {result.message}; 그리퍼를 열고 FSM이 다음 상태를 정함')
        if self.open_client.service_is_ready():
            self.capture_started_at = self.now()
            future = self.open_client.call_async(Trigger.Request())
            future.add_done_callback(self._on_reopened_after_empty)
        else:
            self._capture_fault('cannot reopen gripper after empty capture')

    def _on_reopened_after_empty(self, future):
        if not self.capture_pending:
            return
        self.capture_pending = False
        self.capture_started_at = None
        reason = 'gripper did not confirm reopen after empty capture'
        try:
            result = future.result()
        except Exception as exc:  # noqa: BLE001 - async ROS service boundary
            result = None
            reason = f'gripper reopen failed: {exc}'
        if result is None or not result.success:
            self._capture_fault(reason)
        else:
            self.approach.missed(self.now())
            self.capture_failed_event = True

    def _capture_fault(self, reason):
        """그리퍼 고장. 경기를 멈추지 않고 빈손 집기처럼 다룬다 (capture_guard.py)."""
        now = self.now()
        self.capture_pending = False
        self.capture_started_at = None
        self.possession = False          # 실제로 잡혀 있으면 /gripper_node/state HOLDING으로 HOLD에 간다
        disabled = self.capture_guard.fault(now, reason)
        self.reopen_pending = True
        self.approach.missed(now)
        self.capture_failed_event = True
        if disabled:
            self.get_logger().error(f'그리퍼 고장 {self.capture_guard.faults}번 연속({reason}): '
                                    '남은 경기 동안 집기를 그만두고 주행만 한다')
        else:
            self.get_logger().warn(f'그리퍼 고장({reason}): {self.capture_guard.cfg.retry_s:.1f}초 쉬고 다시 시도')

    def _reopen_after_fault(self):
        """고장 뒤 쉬는 시간이 끝나면 집게를 연다. 늦게라도 잡혔으면(HOLDING) 열지 않는다."""
        self.reopen_pending = False
        if self._gripper_now(self.now()) == 'HOLDING':
            return
        if self.open_client.service_is_ready():
            self.open_client.call_async(Trigger.Request())
        else:
            self.get_logger().warn('그리퍼 열기 서비스가 없어 고장 뒤 집게를 열지 못함')

    def on_timer(self):
        if not self.enabled or self.fault:
            self._publish(0.0, 0.0)
            self._publish_status(self.fsm.state, 'SAFE_STOP' if self.fault else 'IDLE', self.fault)
            return
        if (self.pose is None or self.pose_received_at is None
            or self.now() - self.pose_received_at > float(self.get_parameter('odom_max_age_s').value)):
            self._publish(0.0, 0.0)
            self._publish_status(self.fsm.state, 'SAFE_STOP', 'odometry missing or stale')
            return
        if (self.capture_pending and self.capture_started_at is not None
            and self.now() - self.capture_started_at > float(self.get_parameter('gripper_timeout_s').value)):
            self._capture_fault('gripper close timeout')
        if (self.reopen_pending and not self.capture_pending
                and self.now() >= self.capture_guard.blocked_until):
            self._reopen_after_fault()
        if self.capture_pending:
            self._publish(0.0, 0.0)
            self._publish_status(self.fsm.state, 'CAPTURE_PENDING', 'waiting for gripper confirmation')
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
        fresh_cube = cube if (tracked and cube_age <= float(self.get_parameter('cube_timeout').value)) else None
        if self.capture_guard.disabled:
            fresh_cube = None            # 집기를 그만뒀으면 큐브에 다가가지 않는다 (밀기만 하게 된다)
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
            # HOLD 탈출은 상대를 직접 피하므로 AVOID를 끈다 (behaviors.escape). EDGE_ESCAPE는 그대로다
            avoid_suppressed=(self._cube_committed(tracked, cube, cube_age)
                              or (self.fsm.state is State.HOLD and self.fsm.hold_phase is HoldPhase.ESCAPE)),
            cube_age_s=cube_age,
            cube_range_m=float(cube.distance) if tracked else None,
            cube_bearing_rad=float(cube.bearing) if tracked else None,
            cube_confidence=float(cube.confidence) if tracked else 0.0,
            possession=self.possession,
            pose_xy_m=self.pose_xy,
            pose_yaw_rad=self.pose[2] if self.pose is not None else None,
        )

        # 1) 상태 전환
        cube_xy = to_odom(self.pose, float(fresh_cube.x), float(fresh_cube.y)) if fresh_cube else None
        if cube_xy is not None:
            self.last_cube_xy, self.last_cube_at = cube_xy, now
        opponents = self.tracker.confirmed(now)
        if self.controller.cfg.avoid_approaching_only and field is not None:
            obs.avoid_threats = self._approaching_threats(field, opponents)
        threats_xy = tuple(o.xy for o in opponents)
        before, before_phase = self.fsm.state, self.fsm.hold_phase
        park_available = True
        if self.fsm.state is State.HOLD and self.fsm.hold_phase is HoldPhase.ESCAPE:
            park_available = self.behaviors.choose_park(self.pose, opponents, self.fsm.cfg.after_escape)
        state = self.fsm.step(FsmInput(
            now_s=now,
            pose_xy=self.pose_xy,
            gripper=self._gripper_now(now),
            cube_xy=cube_xy,
            threats_xy=threats_xy,
            capture_failed=self.capture_failed_event,
            approach_committed=self.approach.phase in ('CREEP', 'CAPTURED'),
            scan_done=self.behaviors.scan_done,
            opponents=opponents,
            at_park=self.behaviors.at_park,
            park_available=park_available,
            launching=self.behaviors.launching,
        ))
        self.capture_failed_event = False
        if state is not before:
            self._on_state_change(before, state)
        elif self.fsm.hold_phase is not before_phase:
            self.get_logger().info(f'HOLD {before_phase.value} → {self.fsm.hold_phase.value}: {self.fsm.reason}'
                                   f' (대기 자리 {self.behaviors.park_index}번)')

        # 2) 출발 돌진: 출발 직후에만 안전 규칙보다 먼저 (behaviors.launch, 팀 결정)
        if state is State.RUSH:
            command = self.behaviors.launch(self.pose, self.fsm.center, now)
            if command is not None:
                self._publish(command.linear_mps, command.angular_rps)
                self._publish_status(state, command.phase, command.reason)
                return
        else:
            self.behaviors.launching = False

        # 3) 안전 규칙이 먼저
        command = self.controller.override(obs)
        if command is not None:
            self._publish(command.linear_mps, command.angular_rps)
            self._publish_status(state, command.phase, command.reason)
            return

        # 4) 상태의 동작
        if state in (State.RUSH, State.APPROACH):
            command = self._approach_or(state, obs, fresh_cube, cube_xy, now)
        elif state is State.HOLD:
            phase = self.fsm.hold_phase
            if phase is HoldPhase.ESCAPE:
                command = self.behaviors.escape(obs, self.pose, opponents)
            elif phase is HoldPhase.PARK:
                command = self.behaviors.park(obs, self.pose, opponents)
            else:
                command = self.behaviors.return_to_park(obs, self.pose, opponents)
        elif state is State.SCAN:
            command = self.behaviors.scan(obs, self.pose)
        else:
            memory = self.behaviors.cfg.roam_cube_memory_s
            watch = (self.last_cube_xy if self.last_cube_at is not None and now - self.last_cube_at <= memory
                     else None)
            command = self.behaviors.roam(obs, self.pose, self.fsm.center, opponents, watch)
        if command is not None:
            self._publish(command.linear_mps, command.angular_rps)
            self._publish_status(state, command.phase, command.reason)

    def _approach_or(self, state, obs, fresh_cube, cube_xy, now):
        """Approach 상태 머신이 제어를 잡으면 그 명령을, 아니면 RUSH 돌진이나 큐브 찾기 명령을 돌려준다.

        RUSH에서는 큐브가 behavior_rush_handoff_m 안에 보이거나 Approach가 이미 정렬·접근 중일 때만 넘긴다.
        그 밖에서는 rush_speed로 곧게 간다. Approach는 저속(mission2_approach.yaml)이라 멀리서 쓰면 늦다.
        """
        handoff = (state is State.APPROACH
                   or self.approach.phase in ('ALIGN', 'APPROACH', 'CREEP', 'CAPTURED')
                   or (fresh_cube is not None
                       and float(fresh_cube.distance) <= self.behaviors.cfg.rush_handoff_m))
        if handoff:
            approach_command = self.approach.step(fresh_cube, self.pose, self.lidar_points, now)
            if self.approach.phase == 'CAPTURED' and not self.capture_pending:
                self._request_close()
                self._publish(0.0, 0.0)
                self._publish_status(state, 'CAPTURE', 'closing gripper')
                return None
            if approach_command is not None:
                self._publish(approach_command.linear, approach_command.angular)
                self._publish_status(state, 'APPROACH_' + self.approach.phase, self.approach.reason)
                return None
        if state is State.RUSH:
            return self.behaviors.rush(obs, self.pose, cube_xy or self.fsm.center)
        if cube_xy is not None and float(fresh_cube.distance) > self.approach.cfg.engage_m:
            # Approach는 engage_m(2.0 m) 밖의 큐브는 맡지 않는다. 보이는데 멀면 돌진처럼 곧게 간다
            # (큐브를 든 상대가 구석에 있을 때 제자리에서 돌기만 했다, 경기 시뮬레이션).
            # 가까운데 Approach가 쉬는 중(빈손 뒤 retry_s)이면 돌진하지 않는다. 2026-11-04 실기에서 빈손 직후
            # 0.12 m 앞 큐브를 최고 속도로 들이받았다
            return self.behaviors.rush(obs, self.pose, cube_xy)
        return self.behaviors.search_cube(self.pose, self.approach.cube_odom)

    def _on_state_change(self, before, state):
        self.get_logger().info(f'상태 {before.value} → {state.value}: {self.fsm.reason}')
        if state in (State.RUSH, State.APPROACH):
            if self.approach.phase in ('IDLE', 'DONE'):
                self.approach.start()
        elif not self.capture_pending:
            self.approach.stop()
        if state is State.SCAN:
            self.behaviors.start_scan()
        if state is State.HOLD:
            self.behaviors.reset_park()
        if before is State.HOLD and state is not State.HOLD:
            # 빼앗긴 뒤 다시 잡을 수 있게 집게를 연다
            self.possession = False
            if self.open_client.service_is_ready():
                self.open_client.call_async(Trigger.Request())
            else:
                self.get_logger().warn('그리퍼 열기 서비스가 없어 놓친 뒤 집게를 열지 못함')

    def _approaching_threats(self, field, opponents):
        """AVOID가 볼 물체: field.threats 중 다가오는 것과 아직 속도를 모르는 것 (tracker.avoid_flags)."""
        c = self.controller.cfg
        ahead = self.field_cfg.axle_ahead_of_lidar_m
        centres = [to_odom(self.pose, x - ahead, y) for x, y in field.threat_centers]
        flags = avoid_flags(centres, opponents, self.pose_xy, c.avoid_closing_mps, c.avoid_match_m)
        return tuple(threat for threat, keep in zip(field.threats, flags) if keep)

    def _gripper_now(self, now):
        """/gripper_node/state가 최근 값이면 그것을, 아니면 닫기 서비스 결과로 판단한 값을 쓴다."""
        max_age = float(self.get_parameter('gripper_state_max_age_s').value)
        if self.gripper_state is not None and now - self.gripper_state_at <= max_age:
            return self.gripper_state
        if self.possession is True:
            return 'HOLDING'
        return None

    def _publish_opponents(self, opponents):
        data = [dict(id=o.track_id, x=round(o.x, 3), y=round(o.y, 3), vx=round(o.vx, 3),
                     vy=round(o.vy, 3), unseen_s=round(o.unseen_s, 2)) for o in opponents]
        self.opponents_pub.publish(String(data=json.dumps(data)))

    def _prefixed_config(self, prefix, config_type):
        defaults = config_type()
        for field in fields(config_type):
            self.declare_parameter(prefix + field.name, getattr(defaults, field.name))
        return config_type(**{field.name: self.get_parameter(prefix + field.name).value
                              for field in fields(config_type)})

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

    def _publish_status(self, state, phase, reason=''):
        """예: "RUSH APPROACH_ALIGN: 큐브 확정", "HOLD/PARK PARK_WAIT: ...". state는 FSM 상태, phase는 그 순간 명령의 이름."""
        name = state.value if isinstance(state, State) else str(state)
        if state is State.HOLD and self.fsm.hold_phase is not None:
            name += '/' + self.fsm.hold_phase.value
        self.status_pub.publish(String(data=f'{name} {phase}: {reason}'))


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
