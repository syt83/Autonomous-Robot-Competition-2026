"""LiDAR 주행 노드.

입력: /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry, planner: path에서 출발 위치 기억)
출력: /cmd_vel_nav (twist_mux 입력, Twist 또는 TwistStamped)
      ~/enabled (std_msgs/Bool, 마지막 값 유지) 주행 켜짐·꺼짐. mission_recorder가 이것으로 녹화를 시작·정지한다
      ~/status (std_msgs/String, JSON) 스캔마다 단계·명령·자세. 녹화 분석용
서비스: ~/enable (std_srvs/SetBool) 출발·정지
        ~/return_home (std_srvs/Trigger) planner: path에서 복귀 시작. approach_node가 큐브를 잡은 뒤 부른다
부르는 서비스: gripper_open_service (std_srvs/Trigger, 기본 /gripper_node/open) 출발 위치에 도착하면 그리퍼를 열어
        큐브를 내려놓는다 (release_at_home). 큐브를 잡아 복귀한 경우에만 도착(DONE)하므로 빈손일 때는 부르지 않는다

planner:
  path  지도 경로(최단 거리 + 최소 곡률)로 경기장 중앙까지 가서 둘러봄 → 큐브 확보(~/return_home) 시
        지도 최단 경로로 출발 위치까지 복귀 → 정지 (mission.py, map_return.py)
  gap   직선 방향별 여유 거리로 트인 쪽 주행 (gap_follower.py)
  grid  국소 격자 경로 탐색 (local_planner.py, 실험 중)

시작 신호 전에는 움직이지 않는다 (규정). 시작 트리거 방식이 정해지면 ~/enable을 그 방식에 연결한다.

TODO(B): 임무별 상태 머신(임무 1 탐색·복귀, 임무 2 이동 전략)을 이 노드 위에 올린다.
TODO(A·B): /perception/cube 메시지 패키지가 생기면 구독해서, 큐브가 0.6 m 안에 보이면
  /approach_cube 액션을 호출하고 결과를 기다리는 동안 주행 명령을 멈춘다.
  (docs/architecture/perception.md "인터페이스 정의")
"""
import json
import math
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool, Trigger

from robot_navigation.gap_follower import GapConfig, compute, confirm_near
from robot_navigation.local_planner import plan
from robot_navigation.homing import HomingConfig
from robot_navigation.map_return import MapConfig
from robot_navigation.mission import Mission, MissionConfig

try:
    # 큐브 인지 메시지 (tests/interfaces/robot_interfaces). 없으면(노트북 등) 큐브 신호 없이 동작한다.
    from robot_interfaces.msg import Cube
except ImportError:
    Cube = None

# planner 파라미터 값 → 주행 계산 함수 (gap, grid). path는 Mission이 따로 처리한다.
PLANNERS = {'gap': compute, 'grid': plan}


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')

        # 설정 dataclass 필드를 그대로 ROS 파라미터로 선언한다. 기본값은 config/drive.yaml이 덮어쓴다.
        for cls in (GapConfig, MissionConfig, MapConfig, HomingConfig):
            defaults = cls()
            for f in fields(cls):
                self.declare_parameter(f.name, float(getattr(defaults, f.name)))
        self.declare_parameter('use_stamped', False)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('planner', 'path')
        self.declare_parameter('cube_hold', 1.0)
        self.declare_parameter('release_at_home', True)
        self.declare_parameter('gripper_open_service', '/gripper_node/open')

        load = lambda cls: cls(**{f.name: self.get_parameter(f.name).value  # noqa: E731
                                  for f in fields(cls)})
        self.cfg = load(GapConfig)
        self.planner = self.get_parameter('planner').value
        if self.planner not in (*PLANNERS, 'path'):
            raise ValueError(f"planner는 {[*PLANNERS, 'path']} 중 하나여야 함: {self.planner!r}")
        self.mission = Mission(self.cfg, load(MissionConfig), load(MapConfig), load(HomingConfig))
        self.use_stamped = self.get_parameter('use_stamped').value
        self.enabled = self.get_parameter('start_enabled').value
        self.scan_timeout = self.get_parameter('scan_timeout').value
        self.frame_id = self.get_parameter('frame_id').value

        # twist_mux와 turtlebot3가 어떤 타입을 쓰는지 팀에서 확정하면 use_stamped로 맞춘다.
        msg_type = TwistStamped if self.use_stamped else Twist
        self.pub = self.create_publisher(msg_type, 'cmd_vel_nav', 10)
        # 나중에 뜬 노드(녹화)도 지금 상태를 받도록 마지막 값을 남긴다.
        self.enabled_pub = self.create_publisher(
            Bool, '~/enabled', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status_pub = self.create_publisher(String, '~/status', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_service(Trigger, '~/return_home', self.on_return_home)
        self.release_at_home = self.get_parameter('release_at_home').value
        self.open_client = self.create_client(Trigger, self.get_parameter('gripper_open_service').value)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.pose = None          # (x, y, yaw) 오도메트리
        self.last_phase = None
        self.last_replans = 0
        # 카메라에 큐브가 보이면(TRACKING·OCCLUDED) cube_hold초 동안 보이는 것으로 본다 (상태 기록용).
        self.cube_hold = self.get_parameter('cube_hold').value
        self.cube_seen = None
        if Cube is not None:
            self.create_subscription(Cube, '/perception/cube', self.on_cube, 10)
        else:
            self.get_logger().warn('robot_interfaces가 없어 큐브 신호를 기록하지 않음')
        # 스캔이 끊기면 멈춘다.
        self.create_timer(0.1, self.on_watchdog)
        self.enabled_pub.publish(Bool(data=bool(self.enabled)))

        self.last_scan_time = None
        # 직전 제자리 회전 속도. 막힌 동안 회전 방향을 유지하는 데 쓴다.
        self.prev_turn = 0.0
        # 직전 스캔. 가까운 점이 유령 점인지 확인하는 데 쓴다.
        self.prev_ranges = None
        # 직전 목표 방향. 비슷한 후보가 좌우에 있을 때 목표가 뒤집히지 않게 하는 데 쓴다.
        self.prev_target = None
        # 직전 조향 방향 (grid). 경로가 장애물 좌우로 번갈아 바뀌지 않게 하는 데 쓴다.
        self.prev_aim = None
        self.get_logger().info(
            f'drive_node 시작 (planner={self.planner}, enabled={self.enabled}, '
            f'stamped={self.use_stamped})')

    def on_cube(self, msg):
        if msg.state in (Cube.TRACKING, Cube.OCCLUDED):
            self.cube_seen = self.get_clock().now()

    def cube_visible(self):
        if self.cube_seen is None:
            return False
        return (self.get_clock().now() - self.cube_seen).nanoseconds * 1e-9 <= self.cube_hold

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_enable(self, request, response):
        if request.data and self.planner == 'path' and self.pose is None:
            response.success = False
            response.message = '/odom을 아직 받지 못해 출발 위치를 기억할 수 없음. 모터 노드 확인'
            self.get_logger().warn(response.message)
            return response
        self.enabled = request.data
        self.prev_turn = 0.0
        self.prev_target = None
        self.prev_aim = None
        if self.enabled and self.planner == 'path':
            self.mission.start(self.pose, self.now())
            self.last_replans = 0
            explore = self.mission.mcfg.explore_time
            until = f'{explore:.0f}초 뒤' if explore > 0.0 else '큐브 확보(~/return_home) 시'
            self.get_logger().info(
                f'출발 위치 기억 ({self.pose[0]:.2f}, {self.pose[1]:.2f}), 중앙으로 출발, {until} 복귀')
        if not self.enabled:
            self.mission.phase = 'IDLE'
            self.publish(0.0, 0.0)
        self.enabled_pub.publish(Bool(data=bool(self.enabled)))
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        self.get_logger().info(f'주행 {response.message}')
        return response

    def on_return_home(self, request, response):
        if self.planner != 'path' or self.mission.phase not in ('GOTO', 'SEARCH', 'WAIT') or self.pose is None:
            response.success = False
            response.message = f'탐색 중이 아님 (planner={self.planner}, phase={self.mission.phase})'
        else:
            self.mission.start_return(self.pose)
            response.success = True
            response.message = '복귀 시작'
        self.get_logger().info(response.message)
        return response

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_scan(self, scan):
        prev_time = self.last_scan_time
        self.last_scan_time = self.get_clock().now()
        ranges = confirm_near(scan.ranges, self.prev_ranges, self.cfg.near_confirm_range)
        self.prev_ranges = list(scan.ranges)
        if not self.enabled:
            return
        if self.planner == 'path':
            dt = 0.1 if prev_time is None else min(
                0.5, (self.last_scan_time - prev_time).nanoseconds * 1e-9)
            mission = self.mission
            mission.cube_visible = self.cube_visible()
            cmd = mission.step(ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                               self.pose, self.now(), dt)
            if mission.phase != self.last_phase:
                x, y, _ = self.pose
                self.get_logger().info(f'단계 {mission.phase} (위치 {x:.2f}, {y:.2f})')
                if mission.phase == 'GOTO' and mission.goal is not None:
                    self.get_logger().info(f'목표(중앙) ({mission.goal[0]:.2f}, {mission.goal[1]:.2f})')
                if mission.phase == 'SEARCH':
                    self.get_logger().info(f'갈 수 있는 곳 중 카메라로 못 본 곳이 없음: 한 바퀴 둘러봄 (막혀서 뺀 목표 {len(mission.blacklist)}개)')
                if mission.phase == 'DONE':
                    why = f' ({mission.done_reason})' if mission.done_reason else ''
                    self.get_logger().info(f'출발 위치 도착, 정지{why}')
                    self.publish(0.0, 0.0)          # 멈춘 뒤 놓는다
                    self.release_cube()
                self.last_phase = mission.phase
            if mission.replans > self.last_replans:
                self.get_logger().warn(f'경로 다시 계획 ({mission.fallback_reason}, {mission.replans}번째)')
                self.last_replans = mission.replans
            self.publish(cmd.linear, cmd.angular)
            goal = None if mission.goal is None else [round(g, 3) for g in mission.goal]
            target = None if mission.target is None else [round(g, 3) for g in mission.target]
            self.publish_status(cmd, phase=mission.phase, cube=mission.cube_visible, goal=goal, explore=target,
                                replans=mission.replans)
            self.get_logger().debug(
                f'{mission.phase} v={cmd.linear:.2f} w={cmd.angular:.2f} front={cmd.front_clearance:.2f}')
            return
        extra = {'prev_aim': self.prev_aim} if self.planner == 'grid' else {}
        cmd = PLANNERS[self.planner](
            ranges, scan.angle_min, scan.angle_increment, scan.range_min, self.cfg,
            prev_turn=self.prev_turn, prev_target=self.prev_target, **extra)
        self.prev_turn = cmd.angular if cmd.blocked else 0.0
        # 막혀 있는 동안에도 남긴다. 지우면 풀린 직후 경로가 반대쪽으로 바뀌었다 (2026-10-26 녹화 재생).
        self.prev_aim = cmd.target_angle
        if cmd.goal_angle is not None:
            # grid: 경로 끝 목표 칸의 방향을 넘긴다.
            self.prev_target = cmd.goal_angle
        elif cmd.blocked:
            # gap: 막혀서 돌던 중이면 그 회전 쪽을 직전 목표로 남긴다. 풀린 직후에도 같은 쪽을 고르게 한다.
            self.prev_target = math.copysign(math.radians(self.cfg.fov_deg), cmd.angular)
        else:
            self.prev_target = cmd.target_angle
        self.publish(cmd.linear, cmd.angular)
        self.publish_status(cmd)
        self.get_logger().debug(
            f'v={cmd.linear:.2f} w={cmd.angular:.2f} target={cmd.target_angle:.2f} '
            f'front={cmd.front_clearance:.2f} blocked={cmd.blocked}')

    def release_cube(self):
        """출발 위치에 도착하면 그리퍼를 열어 큐브를 내려놓는다 (규정: 큐브를 자기 시작점까지 가져옴)."""
        if not self.release_at_home:
            return
        if not self.open_client.service_is_ready():
            self.get_logger().warn(f'큐브 놓기: 서비스 {self.open_client.srv_name}가 없다')
            return
        self.get_logger().info('출발 위치에서 그리퍼 열기 요청 (큐브 놓기)')

        def done(future):
            result = future.result()
            if result is not None and result.success:
                self.get_logger().info(f'큐브 놓음 ({result.message})')
            else:
                self.get_logger().warn(f'큐브 놓기 실패 ({result.message if result else "응답 없음"})')
        self.open_client.call_async(Trigger.Request()).add_done_callback(done)

    def on_watchdog(self):
        if not self.enabled:
            return
        if self.last_scan_time is None:
            self.get_logger().warn('/scan을 아직 한 번도 받지 못함, 라이다 드라이버 확인',
                                   throttle_duration_sec=2.0)
            return
        age = (self.get_clock().now() - self.last_scan_time).nanoseconds * 1e-9
        if age > self.scan_timeout:
            self.publish(0.0, 0.0)
            self.get_logger().warn(f'스캔 {age:.1f}초 없음, 정지', throttle_duration_sec=2.0)

    def publish_status(self, cmd, **extra):
        r = lambda v: None if v is None or not math.isfinite(v) else round(float(v), 3)  # noqa: E731
        status = dict(planner=self.planner, v=r(cmd.linear), w=r(cmd.angular), target=r(cmd.target_angle),
                      front=r(cmd.front_clearance), blocked=bool(cmd.blocked), **extra)
        if self.pose is not None:
            status['pose'] = [r(p) for p in self.pose]
        self.status_pub.publish(String(data=json.dumps(status)))

    def publish(self, linear, angular):
        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        if self.use_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.twist = twist
            self.pub.publish(msg)
        else:
            self.pub.publish(twist)


def main(args=None):
    # rclpy 기본 시그널 핸들러는 Ctrl+C에서 컨텍스트를 먼저 닫아 마지막 정지 명령을 못 보낸다.
    # 핸들러를 끄고 KeyboardInterrupt를 직접 받아, 정지 명령을 보낸 뒤 종료한다.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = DriveNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(0.0, 0.0)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
