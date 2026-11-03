"""gripper_node: 그리퍼 서보(Feetech STS3215, SO-ARM 팔로워 집게와 같은 구성)를 서비스로 열고 닫는다 (Pi에서 실행).

서비스: ~/open, ~/close (std_srvs/Trigger). 응답은 서보가 멈춘 뒤에 온다.
  ~/close 응답의 success는 "무언가를 잡았다"는 뜻이다: close_position보다 grasp_margin 이상 덜 닫히고
  멈추면 큐브가 사이에 낀 것으로 본다. 끝까지 닫히면 빈손이라 success=false다.
  ToF·마이크로스위치가 없는 지금 이것이 유일한 확보 확인이다.

토픽 (state_hz마다, 바뀌면 바로):
  ~/state     std_msgs/String. 늦게 구독해도 마지막 값을 받는다(transient_local).
              UNCONFIGURED  위치 미설정이라 움직이지 않음
              MOVING        열기·닫기 중
              OPEN          열림
              EMPTY         닫았는데 빈손
              HOLDING       잡고 있음
              LOST          잡고 있다가 놓침 (확인 동작으로 끝까지 닫혀 있다)
              UNKNOWN       서보를 읽지 못해 모름
  ~/feedback  std_msgs/Int32MultiArray [위치, 부하, 잡은 자리]. 못 읽은 값은 -1. 시험 기록용
  잡은 동안의 판단은 cube_perception/gripper_hold.py 설명을 본다. hold_probe_interval_s가 0보다 크면
  그 주기로도 확인한다(확인할 때 잠깐 더 조인다).

- 위치·속도·토크 제한은 config/gripper.yaml에 있다. open_position과 close_position이 미설정(같은 값)이면
  서보를 움직이지 않는다.
- 시작하면 열린 위치로 간다(open_on_start). 종료할 때 토크를 끈다(torque_off_on_exit).
- hardware: false면 서보 없이 로그만 남긴다 (노트북 시험용).
"""
import threading
import time

import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger

from cube_perception.gripper_hold import HoldConfig, HoldWatch, probe


class GripperNode(Node):
    def __init__(self):
        super().__init__('gripper_node')
        defaults = {
            'hardware': True, 'port': '/dev/ttyACM0', 'baud': 1000000, 'servo_id': 6,
            'open_position': 0, 'close_position': 0, 'speed': 1500, 'acceleration': 50,
            'torque_limit': 500, 'move_timeout_s': 2.0, 'grasp_margin': 40,
            'grip_squeeze': 30, 'hold_load_max': 200,
            'open_on_start': True, 'torque_off_on_exit': True,
            'state_hz': 10.0, 'hold_suspect_move': 40, 'hold_suspect_samples': 3,
            'hold_probe_interval_s': 0.0, 'hold_probe_steps': 60, 'hold_probe_time_s': 0.25,
            'hold_probe_free_tolerance': 15, 'unknown_retry_s': 1.0,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {name: self.get_parameter(name).value for name in defaults}
        self.hold_cfg = HoldConfig(
            suspect_move=int(self.p['hold_suspect_move']), suspect_samples=int(self.p['hold_suspect_samples']),
            probe_steps=int(self.p['hold_probe_steps']), probe_time_s=float(self.p['hold_probe_time_s']),
            probe_free_tolerance=int(self.p['hold_probe_free_tolerance']))
        self.lock = threading.Lock()
        self.servo = None
        self.ready = self.p['open_position'] != self.p['close_position']
        self.direction = 1 if self.p['close_position'] > self.p['open_position'] else -1
        self.state = 'UNCONFIGURED' if not self.ready else 'UNKNOWN'
        self.contact = None          # 잡은 자리. HOLDING·UNKNOWN(잡은 뒤)일 때만 있다
        self.watch = None
        self.next_probe_at = None
        self.feedback = (-1, -1)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '~/state', latched)
        self.feedback_pub = self.create_publisher(Int32MultiArray, '~/feedback', 10)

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
        # 감시 타이머도 같은 그룹이라 열기·닫기와 겹치지 않는다. 그동안은 MOVING이 마지막 상태로 남는다
        self.create_timer(1.0 / float(self.p['state_hz']), self.on_watch, callback_group=group)
        if not self.ready:
            self.get_logger().warn('open_position, close_position이 미설정이라 그리퍼를 움직이지 않는다 '
                                   '(config/gripper.yaml, scripts/gripper_sts.py watch로 위치를 잰다)')
        elif self.p['open_on_start']:
            final = self.move(self.p['open_position'], '열기')
            self._set_state('OPEN' if final is not None else 'UNKNOWN', 'start')
        self._publish_state()

    # --- 상태 ---

    def _set_state(self, state, why=''):
        if state != self.state:
            # rclpy는 같은 호출 위치에서 로그 수준을 바꾸면 오류를 낸다
            text = f'그리퍼 상태 {self.state} → {state}' + (f' ({why})' if why else '')
            if state in ('LOST', 'UNKNOWN'):
                self.get_logger().warn(text)
            else:
                self.get_logger().info(text)
            self.state = state
            self._publish_state()

    def _publish_state(self):
        self.state_pub.publish(String(data=self.state))

    def _start_holding(self, contact):
        self.contact = int(contact)
        self.watch = HoldWatch(self.hold_cfg, self.contact)
        interval = float(self.p['hold_probe_interval_s'])
        self.next_probe_at = time.monotonic() + interval if interval > 0 else None
        self._set_state('HOLDING', f'contact {self.contact}')

    def _stop_holding(self, state, why=''):
        self.contact, self.watch, self.next_probe_at = None, None, None
        self._set_state(state, why)

    # --- 서보 동작 ---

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

    def _close_and_judge(self, what):
        """close_position으로 닫고 (잡음, 멈춘 위치, 덜 닫힌 단계)를 돌려준다. 미설정이면 None."""
        target = self.p['close_position']
        final = self.move(target, what)
        if final is None:
            return None
        # 닫는 방향으로 목표보다 grasp_margin 이상 못 갔으면 무언가 끼었다
        short = (target - final) * self.direction
        grasped = short >= self.p['grasp_margin'] if self.servo is not None else True
        if grasped and self.servo is not None:
            # 계속 최대 힘으로 밀면 과부하 보호로 토크가 풀린다. 살짝만 더 누르는 위치로 바꿔 쥔다
            with self.lock:
                squeeze, load = self.servo.hold(final, self.direction, self.p['grip_squeeze'],
                                                self.p['hold_load_max'])
            self.get_logger().info(f'잡은 채 유지: {squeeze}단계 더 누름, 부하 {load}')
        return grasped, final, short

    def on_open(self, request, response):
        self._stop_holding('MOVING', 'open requested')
        final = self.move(self.p['open_position'], '열기')
        self._set_state('OPEN' if final is not None else ('UNCONFIGURED' if not self.ready else 'UNKNOWN'))
        response.success = final is not None
        response.message = f'opened at {final}'
        return response

    def on_close(self, request, response):
        self._stop_holding('MOVING', 'close requested')
        target = self.p['close_position']
        judged = self._close_and_judge('닫기')
        if judged is None:
            self._set_state('UNCONFIGURED')
            response.success, response.message = False, 'not configured'
            return response
        grasped, final, short = judged
        if grasped:
            self._start_holding(final)
        else:
            self._set_state('EMPTY', f'closed to {final}')
        response.success = bool(grasped)
        response.message = f'{"grasped" if grasped else "empty"} at {final} (target {target})'
        self.get_logger().info(f'닫기 결과: {"잡음" if grasped else "빈손"} ({short}단계 덜 닫힘)')
        return response

    # --- 잡은 동안 감시 ---

    def _read(self):
        """(위치, 부하). 읽기 실패면 (None, None)."""
        from cube_perception.sts_servo import ServoError
        with self.lock:
            try:
                return self.servo.position(), self.servo.load()
            except ServoError:
                return None, None

    def _check(self, reason):
        """확인 동작. 막히면 잡은 자리로 되돌리고, 안 막히면 끝까지 닫아 다시 판단한다."""
        from cube_perception.sts_servo import ServoError
        contact = self.contact
        try:
            with self.lock:
                free, position = probe(self.servo, contact, self.direction, self.hold_cfg)
                if not free:
                    self.servo.set_goal(contact + self.direction * int(self.p['grip_squeeze']))
            if not free:
                self.get_logger().debug(f'확인: 막힘 → 잡고 있음 (위치 {position}, {reason})')
                self._start_holding(contact)
                return
            self.get_logger().warn(f'확인: 막히지 않음 (위치 {position}, {reason}). 끝까지 닫아 다시 확인')
            grasped, final, short = self._close_and_judge('놓침 확인 닫기')
        except ServoError as exc:
            self.watch = HoldWatch(self.hold_cfg, contact)
            self.next_probe_at = time.monotonic() + float(self.p['unknown_retry_s'])
            self._set_state('UNKNOWN', f'check failed: {exc}')
            return
        if grasped:
            self._start_holding(final)
            self.get_logger().info(f'놓침 확인: 다시 잡음 ({short}단계 덜 닫힘)')
        else:
            self._stop_holding('LOST', f'closed to {final} ({reason})')
            self.get_logger().warn('잡은 큐브 놓침')

    def on_watch(self):
        if self.servo is not None:
            position, load = self._read()
            self.feedback = (-1 if position is None else position, -1 if load is None else load)
            if self.watch is not None and self.state in ('HOLDING', 'UNKNOWN'):
                reason = self.watch.update(position)
                if (reason is None and self.next_probe_at is not None
                        and time.monotonic() >= self.next_probe_at):
                    reason = 'periodic' if self.state == 'HOLDING' else 'retry after read failure'
                if reason is not None:
                    self._check(reason)
            self.feedback_pub.publish(Int32MultiArray(
                data=[int(self.feedback[0]), int(self.feedback[1]),
                      -1 if self.contact is None else int(self.contact)]))
        self._publish_state()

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
