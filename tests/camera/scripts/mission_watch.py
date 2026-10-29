#!/usr/bin/env python3
"""주행 진행 상태를 한 줄씩 보여준다. mission_start.sh가 출발 신호를 보낸 뒤 실행한다.

노드 로그(/rosout)에서 주요 순간만 골라 출발 후 경과 시간과 함께 출력한다.
  출발 → 목표 발견 → 접근 → 잡음 → 복귀 → 도착
목표 발견은 주행 노드 상태(/drive_node/status의 cube: 카메라에 큐브가 보임)로 본다. 큐브 메시지 패키지가 없는 PC에서도 된다.
도착하거나 정지(mission_stop.sh)하면 끝난다. Ctrl+C는 이 화면만 닫고 로봇은 계속 움직인다.
"""
import json
import time

import rclpy
from rcl_interfaces.msg import Log
from rclpy.qos import QoSProfile
from std_msgs.msg import String

# (노드 이름, 로그에 들어 있는 말, 보여줄 말). 위에서부터 처음 맞는 것 하나만 쓴다.
EVENTS = [
    ('drive_node', '주행 enabled', '출발'),
    ('approach_node', '단계 ALIGN (큐브 확정)', '접근: 큐브가 1.2 m 안, 다가감'),
    ('approach_node', '단계 SEARCH (큐브를 놓침)', '놓침: 큐브를 다시 찾음'),
    ('approach_node', '단계 SEARCH (큐브 앞이 막힘)', '막힘: 큐브 앞에 벽, 다시 찾음'),
    ('approach_node', '단계 SEARCH (서행 중 앞이 막힘)', '막힘: 큐브 앞에 벽, 다시 찾음'),
    ('gripper_node', '닫기 결과: 잡음', '잡음'),
    ('gripper_node', '닫기 결과: 빈손', '빈손: 다시 찾음'),
    ('drive_node', '복귀 시작', '복귀: 출발점으로 돌아감'),
    ('drive_node', '출발 위치 도착', '도착'),
    ('drive_node', '주행 disabled', '정지'),
]
FINAL = ('도착', '정지')
LOST_S = 3.0   # 큐브가 이 시간(초) 넘게 안 보이다가 다시 보이면 "목표 발견"을 다시 알린다


def main():
    rclpy.init()
    node = rclpy.create_node('mission_watch')
    start = time.monotonic()
    done = []

    def on_log(msg):
        for name, key, text in EVENTS:
            if msg.name == name and key in msg.msg:
                if text == '도착' and '(' in msg.msg:
                    text += ' ' + msg.msg[msg.msg.index('('):]          # 예: (출발점 6 cm 앞에서 더 가까워지지 못함)
                print(f'[{time.monotonic() - start:6.1f}초] {text}', flush=True)
                if text.split()[0] in FINAL:
                    done.append(True)
                return

    seen = {'t': None}

    def on_status(msg):
        try:
            st = json.loads(msg.data)
        except ValueError:
            return
        if not st.get('cube'):
            return
        now = time.monotonic()
        if seen['t'] is None or now - seen['t'] > LOST_S:
            where = ''
            if st.get('pose'):
                where = ' (로봇 위치 {:.2f}, {:.2f})'.format(*st['pose'][:2])
            print(f'[{now - start:6.1f}초] 목표 발견: 카메라에 큐브가 보임{where}', flush=True)
        seen['t'] = now

    node.create_subscription(Log, '/rosout', on_log, QoSProfile(depth=100))
    node.create_subscription(String, '/drive_node/status', on_status, QoSProfile(depth=10))
    print('진행 상태를 봅니다 (Ctrl+C: 화면만 닫음, 로봇은 계속 움직임)', flush=True)
    try:
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
