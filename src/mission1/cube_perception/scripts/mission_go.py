#!/usr/bin/env python3
"""주행 노드와 큐브 접근 노드를 한꺼번에 켜거나 끈다. ros2 service call을 두 번 띄우면 약 5초 걸려서 한 프로세스에서 부른다.
  mission_go.py on    출발
  mission_go.py off   정지
  mission_go.py check 서비스가 보이는지만 본다 (로봇은 움직이지 않는다. 오래 기다린 뒤 출발 전 점검용)
서비스를 찾지 못하면 종료 코드 2, 호출이 실패하면 1이다.
"""
import sys
import time

import rclpy
from std_srvs.srv import SetBool

SERVICES = ('/drive_node/enable', '/approach_node/enable')
FIND_S, CALL_S = 10.0, 5.0


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ('on', 'off', 'check'):
        print(__doc__)
        return 2
    rclpy.init()
    node = rclpy.create_node('mission_go')
    clients = [node.create_client(SetBool, name) for name in SERVICES]
    deadline = time.monotonic() + FIND_S
    while not all(c.service_is_ready() for c in clients):
        if time.monotonic() > deadline:
            missing = [n for n, c in zip(SERVICES, clients) if not c.service_is_ready()]
            print(f'서비스를 찾지 못함: {missing}')
            return 2
        rclpy.spin_once(node, timeout_sec=0.01)
    if sys.argv[1] == 'check':
        return 0
    request = SetBool.Request()
    request.data = sys.argv[1] == 'on'
    futures = [c.call_async(request) for c in clients]
    deadline = time.monotonic() + CALL_S
    while not all(f.done() for f in futures) and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.01)
    failed = [n for n, f in zip(SERVICES, futures) if not (f.done() and f.result().success)]
    if failed:
        print(f'호출 실패: {failed}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
