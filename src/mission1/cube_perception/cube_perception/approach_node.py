"""approach_node: 큐브가 보이면 주행 노드에서 제어를 넘겨받아 큐브까지 간다 (Pi에서 실행).

입력: /perception/cube (cube_node), /scan (LiDAR), /odom (모터)
출력: cmd_vel_approach (TwistStamped 또는 Twist). twist_mux가 주행 노드 출력(cmd_vel_nav)보다 높은
      우선순위로 /cmd_vel에 넘긴다. 접근하지 않을 때는 아무것도 내보내지 않으므로 twist_mux 시간 초과 뒤
      주행 노드가 다시 움직인다.
서비스: ~/enable (std_srvs/SetBool) 출발·정지. 시작 신호 전에는 움직이지 않는다(규정).
호출:   출발할 때 /gripper_node/open으로 그리퍼를 연다.
        큐브를 잡을 자리에 오면 정지한 채 /gripper_node/close로 그리퍼를 닫고, 다 닫히면
        /drive_node/return_home (std_srvs/Trigger)을 불러 주행 노드가 복귀하게 한 뒤 제어를 돌려준다.
        그리퍼가 빈손으로 닫히면(~/close의 success=false) 다시 열고 큐브를 다시 찾는다(retry_on_empty).

경로 생성 규칙은 approach.py에 있다. 설정은 config/approach.yaml에서 읽는다.
"""
import math
from dataclasses import fields

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_interfaces.msg import Cube
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool, Trigger

from cube_perception.approach import Approach, ApproachConfig, scan_points


class ApproachNode(Node):
    def __init__(self):
        super().__init__('approach_node')
        defaults = ApproachConfig()
        for f in fields(ApproachConfig):
            self.declare_parameter(f.name, float(getattr(defaults, f.name)))
        self.declare_parameter('use_stamped', True)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('rate_hz', 20.0)
        self.declare_parameter('cube_timeout', 0.5)
        self.declare_parameter('return_service', '/drive_node/return_home')
        self.declare_parameter('use_gripper', True)
        self.declare_parameter('retry_on_empty', True)
        self.declare_parameter('gripper_open_service', '/gripper_node/open')
        self.declare_parameter('gripper_close_service', '/gripper_node/close')
        # LiDAR 각도 변환. 주행 노드의 drive.yaml과 같은 값이어야 한다.
        self.declare_parameter('scan_yaw_deg', 180.0)
        self.declare_parameter('scan_direction', -1.0)
        self.declare_parameter('self_filter_range', 0.12)

        cfg = ApproachConfig(**{f.name: float(self.get_parameter(f.name).value) for f in fields(ApproachConfig)})
        self.approach = Approach(cfg, on_captured=self.on_captured)
        self.use_stamped = self.get_parameter('use_stamped').value
        self.frame_id = self.get_parameter('frame_id').value
        self.cube_timeout = self.get_parameter('cube_timeout').value

        self.cube, self.cube_t = None, None
        self.pose = None
        self.points = []
        self.last_phase = None

        msg_type = TwistStamped if self.use_stamped else Twist
        self.pub = self.create_publisher(msg_type, 'cmd_vel_approach', 10)
        self.create_subscription(Cube, '/perception/cube', self.on_cube, 10)
        self.create_subscription(LaserScan, 'scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.on_odom, qos_profile_sensor_data)
        self.create_service(SetBool, '~/enable', self.on_enable)
        self.return_client = self.create_client(Trigger, self.get_parameter('return_service').value)
        self.use_gripper = self.get_parameter('use_gripper').value
        self.open_client = self.create_client(Trigger, self.get_parameter('gripper_open_service').value)
        self.close_client = self.create_client(Trigger, self.get_parameter('gripper_close_service').value)
        self.create_timer(1.0 / self.get_parameter('rate_hz').value, self.on_timer)

        self.enabled = bool(self.get_parameter('start_enabled').value)
        if self.enabled:
            self.approach.start()
        self.get_logger().info(f'approach_node 시작 (enabled={self.approach.phase != "IDLE"}, '
                               f'접근 시작 거리 {cfg.engage_m} m)')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cube(self, msg):
        self.cube, self.cube_t = msg, self.now()

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y, yaw)

    def on_scan(self, scan):
        self.points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min,
                                  self.get_parameter('scan_yaw_deg').value,
                                  self.get_parameter('scan_direction').value,
                                  self.get_parameter('self_filter_range').value)

    def on_enable(self, request, response):
        if request.data and self.enabled:
            # 두 번째 출발 신호는 무시한다. 다시 start하면 접근 단계가 처음으로 가고 그리퍼를 열어 잡은 큐브를 놓는다
            response.success, response.message = True, 'already enabled'
            return response
        self.enabled = bool(request.data)
        if request.data:
            self.approach.start()
            if self.use_gripper:
                self.call(self.open_client, '그리퍼 열기')
        else:
            self.approach.stop()
            self.publish(0.0, 0.0)
        response.success = True
        response.message = 'enabled' if request.data else 'disabled'
        self.get_logger().info(f'큐브 접근 {response.message}')
        return response

    def call(self, client, what, then=None):
        """Trigger 서비스를 비동기로 부르고, 끝나면 then(응답)을 부른다. 서비스가 없으면 then(None)."""
        if not client.service_is_ready():
            self.get_logger().warn(f'{what}: 서비스 {client.srv_name}가 없다')
            if then:
                then(None)
            return
        self.get_logger().info(f'{what} 요청')
        future = client.call_async(Trigger.Request())
        if then:
            future.add_done_callback(lambda f: then(f.result()))

    def on_captured(self):
        """정지한 상태에서 그리퍼를 닫는다. 잡았으면 복귀를 요청하고 제어를 돌려준다."""
        def go_home(_=None):
            self.call(self.return_client, '큐브 확보 → 주행 노드 복귀')
            self.approach.finish()

        def closed(result):
            empty = result is not None and not result.success and result.message.startswith('empty')
            if result is not None:
                self.get_logger().info(f'그리퍼 닫기 결과: {result.message}')
            if empty and self.get_parameter('retry_on_empty').value:
                self.call(self.open_client, '빈손 → 그리퍼 다시 열기')
                self.approach.missed(self.now())
            else:
                go_home()

        if self.use_gripper:
            self.call(self.close_client, '그리퍼 닫기', then=closed)
        else:
            go_home()

    def on_timer(self):
        t = self.now()
        cube = self.cube if self.cube_t is not None and t - self.cube_t <= self.cube_timeout else None
        cmd = self.approach.step(cube, self.pose, self.points, t)
        if self.approach.phase != self.last_phase:
            reason = f' ({self.approach.reason})' if self.approach.reason else ''
            self.get_logger().info(f'단계 {self.approach.phase}{reason}')
            self.last_phase = self.approach.phase
        if cmd is not None:
            self.publish(cmd.linear, cmd.angular)

    def publish(self, linear, angular):
        twist = Twist()
        twist.linear.x, twist.angular.z = float(linear), float(angular)
        if self.use_stamped:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = self.frame_id
            msg.twist = twist
            self.pub.publish(msg)
        else:
            self.pub.publish(twist)


def main():
    rclpy.init()
    node = ApproachNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
