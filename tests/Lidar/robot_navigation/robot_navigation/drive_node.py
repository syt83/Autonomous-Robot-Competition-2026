"""LiDAR 주행 노드.

입력: /scan (sensor_msgs/LaserScan), /odom (nav_msgs/Odometry, planner: wall에서 출발 위치 기억)
출력: /cmd_vel_nav (twist_mux 입력, Twist 또는 TwistStamped)
서비스: ~/enable (std_srvs/SetBool) 출발·정지
        ~/return_home (std_srvs/Trigger) planner: wall에서 복귀 시작. approach_node가 큐브를 잡은 뒤 부른다

planner:
  wall  오른쪽 벽 따라가기로 탐색 → 큐브 확보(~/return_home) 시 180도 돌아 왼쪽 벽 따라 복귀 → 출발 위치에서 정지 (mission.py)
  gap   직선 방향별 여유 거리로 트인 쪽 주행 (gap_follower.py)
  grid  국소 격자 경로 탐색 (local_planner.py, 실험 중)

시작 신호 전에는 움직이지 않는다 (규정). 시작 트리거 방식이 정해지면 ~/enable을 그 방식에 연결한다.

TODO(B): 임무별 상태 머신(임무 1 탐색·복귀, 임무 2 이동 전략)을 이 노드 위에 올린다.
TODO(A·B): /perception/cube 메시지 패키지가 생기면 구독해서, 큐브가 0.6 m 안에 보이면
  /approach_cube 액션을 호출하고 결과를 기다리는 동안 주행 명령을 멈춘다.
  (docs/architecture/perception.md "인터페이스 정의")
"""
import math
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, Trigger

from robot_navigation.gap_follower import GapConfig, compute, confirm_near
from robot_navigation.local_planner import plan
from robot_navigation.homing import HomingConfig
from robot_navigation.map_return import MapConfig
from robot_navigation.mission import Mission, MissionConfig
from robot_navigation.wall_follower import WallConfig

# planner 파라미터 값 → 주행 계산 함수 (gap, grid). wall은 Mission이 따로 처리한다.
PLANNERS = {'gap': compute, 'grid': plan}


class DriveNode(Node):
    def __init__(self):
        super().__init__('drive_node')

        # 설정 dataclass 필드를 그대로 ROS 파라미터로 선언한다. 기본값은 config/drive.yaml이 덮어쓴다.
        for cls in (GapConfig, WallConfig, MissionConfig, MapConfig, HomingConfig):
            defaults = cls()
            for f in fields(cls):
                self.declare_parameter(f.name, float(getattr(defaults, f.name)))
        self.declare_parameter('use_stamped', False)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('planner', 'wall')

        load = lambda cls: cls(**{f.name: self.get_parameter(f.name).value  # noqa: E731
                                  for f in fields(cls)})
        self.cfg = load(GapConfig)
        self.planner = self.get_parameter('planner').value
        if self.planner not in (*PLANNERS, 'wall'):
            raise ValueError(f"planner는 {[*PLANNERS, 'wall']} 중 하나여야 함: {self.planner!r}")
        self.mission = Mission(self.cfg, load(WallConfig), load(MissionConfig), load(MapConfig),
                               load(HomingConfig))
        self.use_stamped = self.get_parameter('use_stamped').value
        self.enabled = self.get_parameter('start_enabled').value
        self.scan_timeout = self.get_parameter('scan_timeout').value
        self.frame_id = self.get_parameter('frame_id').value

        # twist_mux와 turtlebot3가 어떤 타입을 쓰는지 팀에서 확정하면 use_stamped로 맞춘다.
        msg_type = TwistStamped if self.use_stamped else Twist
        self.pub = self.create_publisher(msg_type, 'cmd_vel_nav', 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.create_service(Trigger, '~/return_home', self.on_return_home)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.pose = None          # (x, y, yaw) 오도메트리
        self.last_phase = None
        # 스캔이 끊기면 멈춘다.
        self.create_timer(0.1, self.on_watchdog)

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

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_enable(self, request, response):
        if request.data and self.planner == 'wall' and self.pose is None:
            response.success = False
            response.message = '/odom을 아직 받지 못해 출발 위치를 기억할 수 없음. 모터 노드 확인'
            self.get_logger().warn(response.message)
            return response
        self.enabled = request.data
        self.prev_turn = 0.0
        self.prev_target = None
        self.prev_aim = None
        if self.enabled and self.planner == 'wall':
            self.mission.start(self.pose, self.now())
            explore = self.mission.mcfg.explore_time
            until = f'{explore:.0f}초 탐색 후' if explore > 0.0 else '큐브 확보(~/return_home) 시'
            how = '지도 최단 경로로' if self.mission.mapret is not None else '갔던 길을 되짚어'
            self.get_logger().info(
                f'출발 위치 기억 ({self.pose[0]:.2f}, {self.pose[1]:.2f}), {until} {how} 복귀')
        if not self.enabled:
            self.mission.phase = 'IDLE'
            self.publish(0.0, 0.0)
        response.success = True
        response.message = 'enabled' if self.enabled else 'disabled'
        self.get_logger().info(f'주행 {response.message}')
        return response

    def on_return_home(self, request, response):
        if self.planner != 'wall' or self.mission.phase != 'EXPLORE' or self.pose is None:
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
        if self.planner == 'wall':
            dt = 0.1 if prev_time is None else min(
                0.5, (self.last_scan_time - prev_time).nanoseconds * 1e-9)
            cmd = self.mission.step(ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                    self.pose, self.now(), dt)
            if self.mission.phase != self.last_phase:
                x, y, _ = self.pose
                self.get_logger().info(f'단계 {self.mission.phase} (위치 {x:.2f}, {y:.2f})')
                if self.mission.phase == 'DONE':
                    self.get_logger().info('출발 위치 도착, 정지')
                if self.mission.phase == 'TURN' and self.mission.fallback_reason:
                    self.get_logger().warn(f'지도 복귀 실패({self.mission.fallback_reason}), 갔던 길을 벽 따라 되짚음')
                self.last_phase = self.mission.phase
            self.publish(cmd.linear, cmd.angular)
            self.get_logger().debug(
                f'{self.mission.phase}/{self.mission.wall.state} v={cmd.linear:.2f} '
                f'w={cmd.angular:.2f} front={cmd.front_clearance:.2f}')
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
        self.get_logger().debug(
            f'v={cmd.linear:.2f} w={cmd.angular:.2f} target={cmd.target_angle:.2f} '
            f'front={cmd.front_clearance:.2f} blocked={cmd.blocked}')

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
