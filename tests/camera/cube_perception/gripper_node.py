"""gripper_node: 그리퍼 서보(Feetech STS3215, SO-ARM 팔로워 집게와 같은 구성)를 서비스로 열고 닫는다 (Pi에서 실행).

서비스: ~/open, ~/close (std_srvs/Trigger). 응답은 서보가 멈춘 뒤에 온다.
  ~/close 응답의 success는 "무언가를 잡았다"는 뜻이다: close_position보다 grasp_margin 이상 덜 닫히고
  멈추면 큐브가 사이에 낀 것으로 본다. 끝까지 닫히면 빈손이라 success=false다.
  ToF·마이크로스위치가 없는 지금 이것이 유일한 확보 확인이다.

- 위치·속도·토크 제한은 config/gripper.yaml에 있다. open_position과 close_position이 미설정(같은 값)이면
  서보를 움직이지 않는다.
- 시작하면 열린 위치로 간다(open_on_start). 종료할 때 토크를 끈다(torque_off_on_exit).
- hardware: false면 서보 없이 로그만 남긴다 (노트북 시험용).
"""
import threading

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_node')
        defaults = {
            'hardware': True, 'port': '/dev/ttyACM0', 'baud': 1000000, 'servo_id': 6,
            'open_position': 0, 'close_position': 0, 'speed': 1500, 'acceleration': 50,
            'torque_limit': 500, 'move_timeout_s': 2.0, 'grasp_margin': 40,
            'grip_squeeze': 30, 'hold_load_max': 200,
            'open_on_start': True, 'torque_off_on_exit': True,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        self.lock = threading.Lock()
        self.servo = None
        self.ready = self.p['open_position'] != self.p['close_position']

        if self.p['hardware']:
            from cube_perception.sts_servo import StsBus, StsServo
            self.bus = StsBus(self.p['port'], int(self.p['baud']))
            self.servo = StsServo(self.bus, int(self.p['servo_id']))
            st = self.servo.status()
            self.get_logger().info(f'서보 ID {self.p["servo_id"]}: 모델 {st["model"]}, 위치 {st["position"]}, '
                                   f'{st["voltage_v"]} V, {st["temperature_c"]} C')
            if self.ready:
                self.servo.set_torque_limit(self.p['torque_limit'])

        group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, '~/open', self.on_open, callback_group=group)
        self.create_service(Trigger, '~/close', self.on_close, callback_group=group)
        if not self.ready:
            self.get_logger().warn('open_position, close_position이 미설정이라 그리퍼를 움직이지 않는다 '
                                   '(config/gripper.yaml, scripts/gripper_sts.py watch로 위치를 잰다)')
        elif self.p['open_on_start']:
            self.move(self.p['open_position'], '열기')

    def move(self, target, what):
        """target까지 움직이고 최종 위치를 돌려준다. 서보가 없거나 미설정이면 None."""
        if not self.ready:
            self.get_logger().warn(f'{what}: 위치 미설정이라 건너뜀')
            return None
        with self.lock:
            if self.servo is None:
                self.get_logger().info(f'{what} → {target} (서보 없음)')
                return target
            self.servo.torque(True)
            final = self.servo.move_and_wait(target, self.p['speed'], self.p['acceleration'],
                                             self.p['move_timeout_s'])
            self.get_logger().info(f'{what} → 목표 {target}, 멈춘 위치 {final}, 부하 {self.servo.load()}')
            return final

    def on_open(self, request, response):
        final = self.move(self.p['open_position'], '열기')
        response.success = final is not None
        response.message = f'opened at {final}'
        return response

    def on_close(self, request, response):
        target = self.p['close_position']
        final = self.move(target, '닫기')
        if final is None:
            response.success, response.message = False, 'not configured'
            return response
        # 닫는 방향으로 목표보다 grasp_margin 이상 못 갔으면 무언가 끼었다
        direction = 1 if target > self.p['open_position'] else -1
        short = (target - final) * direction
        grasped = short >= self.p['grasp_margin'] if self.servo is not None else True
        if grasped and self.servo is not None:
            # 계속 최대 힘으로 밀면 과부하 보호로 토크가 풀린다. 살짝만 더 누르는 위치로 바꿔 쥔다
            with self.lock:
                squeeze, load = self.servo.hold(final, direction, self.p['grip_squeeze'], self.p['hold_load_max'])
            self.get_logger().info(f'잡은 채 유지: {squeeze}단계 더 누름, 부하 {load}')
        response.success = bool(grasped)
        response.message = f'{"grasped" if grasped else "empty"} at {final} (target {target})'
        self.get_logger().info(f'닫기 결과: {"잡음" if grasped else "빈손"} ({short}단계 덜 닫힘)')
        return response

    def release(self):
        if self.servo is not None:
            try:
                if self.p['torque_off_on_exit']:
                    self.servo.torque(False)
            finally:
                self.bus.close()
                self.servo = None


def main():
    rclpy.init()
    node = GripperNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
