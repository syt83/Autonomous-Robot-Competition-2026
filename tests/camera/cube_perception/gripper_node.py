"""gripper_node: MG90S 그리퍼 서보를 서비스로 열고 닫는다 (Pi에서 실행).

서비스: ~/open, ~/close (std_srvs/Trigger). 응답은 서보가 목표 각도까지 다 움직인 뒤에 온다.
서보 동작은 tests/gripper/test_gripper.py(그리퍼 단독 테스트)와 같다: gpiozero(lgpio)로 PWM을 내고,
step_deg씩 move_time_s 동안 천천히 움직인다. 각도·핀·펄스 폭은 config/gripper.yaml에 있다.

- 시작하면 열린 각도로 간다(open_on_start).
- 종료할 때 PWM을 끊고 핀을 놓는다.
- hardware: false면 서보 없이 로그만 남긴다 (노트북 시험용).

TODO(A): ToF가 오면 큐브 진입 확인, 마이크로스위치가 생기면 닫은 뒤 확보 확인(VERIFY)을 넣는다.
"""
import math
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_node')
        self.declare_parameter('hardware', True)
        self.declare_parameter('gpio_pin', 18)
        self.declare_parameter('min_pulse_ms', 0.5)
        self.declare_parameter('max_pulse_ms', 2.4)
        self.declare_parameter('open_angle', 120.0)
        self.declare_parameter('close_angle', 60.0)
        self.declare_parameter('move_time_s', 1.5)
        self.declare_parameter('step_deg', 2.0)
        self.declare_parameter('open_on_start', True)
        p = {name: self.get_parameter(name).value for name in (
            'hardware', 'gpio_pin', 'min_pulse_ms', 'max_pulse_ms', 'open_angle', 'close_angle',
            'move_time_s', 'step_deg', 'open_on_start')}
        self.p = p
        self.lock = threading.Lock()
        self.angle = None
        self.servo = None

        if p['hardware']:
            from gpiozero import AngularServo  # Pi에서만 있다
            self.servo = AngularServo(
                int(p['gpio_pin']),
                initial_angle=None,  # 생성할 때 임의 위치로 튀지 않게 PWM 없이 시작
                min_angle=0, max_angle=180,
                min_pulse_width=p['min_pulse_ms'] / 1000.0,
                max_pulse_width=p['max_pulse_ms'] / 1000.0,
            )

        group = MutuallyExclusiveCallbackGroup()
        self.create_service(Trigger, '~/open', self.on_open, callback_group=group)
        self.create_service(Trigger, '~/close', self.on_close, callback_group=group)
        mode = f'GPIO{p["gpio_pin"]}' if p['hardware'] else '서보 없음(로그만)'
        self.get_logger().info(f'gripper_node 시작 ({mode}, 열림 {p["open_angle"]}도 / 닫힘 {p["close_angle"]}도)')
        if p['open_on_start']:
            self.move(p['open_angle'])

    def move(self, target):
        """현재 각도에서 target까지 천천히 움직인다. 처음 움직일 때는 바로 target으로 간다."""
        with self.lock:
            if self.angle is None:
                path = [target]  # 시작 위치를 모르므로 바로 보낸다
            else:
                steps = max(1, math.ceil(abs(target - self.angle) / self.p['step_deg']))
                path = [self.angle + (target - self.angle) * i / steps for i in range(1, steps + 1)]
            for a in path:
                if self.servo is not None:
                    self.servo.angle = a
                time.sleep(self.p['move_time_s'] / len(path))
            self.angle = target
        self.get_logger().info(f'그리퍼 {target:.0f}도')

    def on_open(self, request, response):
        self.move(self.p['open_angle'])
        response.success, response.message = True, 'opened'
        return response

    def on_close(self, request, response):
        self.move(self.p['close_angle'])
        response.success, response.message = True, 'closed'
        return response

    def release(self):
        if self.servo is not None:
            # 어떤 경우에도 PWM을 끊고 핀을 놓는다
            self.servo.detach()
            self.servo.close()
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
