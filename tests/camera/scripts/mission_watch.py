#!/usr/bin/env python3
"""주행 진행 상태를 보여준다. mission_start.sh가 출발 신호를 보낸 뒤 실행한다.

두 가지를 보여준다.
1. 사건 줄 (위로 쌓임): 출발 → 탐색중 → 발견 → 잡음 → 돌아감 → 도착 → 놓음
     [  12.4초] 발견 - 카메라에 큐브가 보임 (로봇 위치 0.62, 0.31)
2. 지금 상태 줄 (맨 아래, 0.05초마다 다시 씀): 지금 하는 일, 실제 속도 명령(v 전진 m/s, w 회전 rad/s), 큐브 보임, 위치, 주행/접근 단계
     [  13.05] 큐브로 다가가는 중 | v+0.24 w+0.12 | 큐브O | (0.71,0.35) | GOTO/APPROACH
   터미널 폭보다 길면 잘라서 한 줄에 맞춘다 (넘치면 다시 쓰지 못하고 옆에 계속 붙는다).

입력: /rosout(노드 로그), /drive_node/status(주행 단계·자세·큐브 보임, 스캔마다 약 11 Hz), /cmd_vel(로봇에 실제로 가는 명령).
큐브 메시지 패키지가 없는 PC에서도 된다.
큐브를 놓거나(도착 뒤 최대 5초 기다림) 정지(mission_stop.sh)하면 끝난다. Ctrl+C는 이 화면만 닫고 로봇은 계속 움직인다.
상태 줄을 끄려면: mission_watch.py --no-live (파일로 저장할 때 등)
"""
import json
import re
import shutil
import sys
import time
import unicodedata

import rclpy
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import Log
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile
from std_msgs.msg import String

LIVE_PERIOD_S = 0.05   # 지금 상태 줄을 다시 쓰는 간격 (초)

# (노드 이름, 로그에 들어 있는 말, 행동, 세부 내용). 위에서부터 처음 맞는 것 하나만 쓴다.
EVENTS = [
    ('drive_node', '주행 enabled', '출발', '출발 위치 기억'),
    ('drive_node', '단계 GOTO', '탐색중', '중앙 쪽부터 카메라로 못 본 곳을 찾아다님'),
    ('drive_node', '단계 LOOK', '탐색중', '빈손이라 뒤로 물러나 큐브를 다시 봄'),
    ('drive_node', '단계 SEARCH', '탐색중', '갈 수 있는 곳을 다 봐서 제자리에서 한 바퀴 둘러봄'),
    ('approach_node', '단계 ALIGN (큐브 확정)', '발견', '큐브가 1.2 m 안, 다가감'),
    ('approach_node', '큐브 무시)', '탐색중', '여러 번 못 잡아 큐브를 잠시 무시하고 다른 곳을 탐색'),
    ('approach_node', '단계 SEARCH (큐브를 놓침)', '탐색중', '큐브를 놓쳐 다시 찾음'),
    ('approach_node', '단계 SEARCH (큐브 앞이 막힘)', '탐색중', '큐브 앞이 벽으로 막혀 다시 찾음'),
    ('approach_node', '단계 SEARCH (서행 중 앞이 막힘)', '탐색중', '큐브 앞이 벽으로 막혀 다시 찾음'),
    ('gripper_node', '닫기 결과: 잡음', '잡음', None),
    ('gripper_node', '닫기 결과: 빈손', '탐색중', '빈손으로 닫혀 다시 찾음'),
    ('drive_node', '복귀 시작', '돌아감', '출발점으로 돌아감'),
    ('drive_node', '출발 위치 도착', '도착', '출발점에서 정지'),
    ('drive_node', '큐브 놓음', '놓음', '그리퍼를 열어 큐브를 내려놓음'),
    ('drive_node', '큐브 놓기 실패', '놓음', '큐브 놓기 실패'),
    ('drive_node', '큐브 놓기: 서비스', '놓음', '큐브 놓기 실패 (그리퍼 노드 없음)'),
    ('drive_node', '주행 disabled', '정지', '정지 신호'),
]
FINAL = ('놓음', '정지')
LOST_S = 3.0           # 큐브가 이 시간(초) 넘게 안 보이다가 다시 보이면 "발견"을 다시 알린다
RELEASE_WAIT_S = 5.0   # 도착 뒤 큐브를 놓았다는 로그를 이 시간까지 기다린다

# 큐브 접근 노드 단계 → 지금 하는 일 (접근 노드가 제어할 때)
APPROACH_DOING = {
    'ALIGN': '큐브 쪽으로 방향 맞추는 중',
    'APPROACH': '큐브로 다가가는 중',
    'CREEP': '서행해서 큐브를 그리퍼에 넣는 중',
    'CAPTURED': '멈춰서 그리퍼 닫는 중',
}
# 주행 노드 단계 → 지금 하는 일
DRIVE_DOING = {
    'IDLE': '출발 신호 기다리는 중',
    'GOTO': '못 본 곳으로 이동하며 큐브 찾는 중',
    'LOOK': '뒤로 물러나 큐브 다시 보는 중',
    'SEARCH': '제자리에서 둘러보며 큐브 찾는 중',
    'WAIT': '다 둘러봤음, 기다리는 중',
    'MAP_RETURN': '큐브 들고 출발점으로 돌아가는 중',
    'DONE': '출발점 도착',
}


def fit(text, width):
    """터미널 칸 수(한글 2칸)로 width를 넘지 않게 자른다."""
    out, used = [], 0
    for ch in text:
        w = 2 if unicodedata.east_asian_width(ch) in ('W', 'F') else 1
        if used + w > width:
            break
        out.append(ch)
        used += w
    return ''.join(out)


def main():
    live = '--no-live' not in sys.argv and sys.stdout.isatty()
    rclpy.init()
    node = rclpy.create_node('mission_watch')
    start = time.monotonic()
    st = {'line': None, 'act': None, 'pose': None, 'seen_t': None, 'grip': '', 'phase': None,
          'approach': None, 'cube': False, 'v': 0.0, 'w': 0.0, 'cmd_t': None, 'status_t': None}
    done = []

    def where():
        p = st['pose']
        return f' (로봇 위치 {p[0]:.2f}, {p[1]:.2f})' if p else ''

    def clear_live():
        if live:
            sys.stdout.write('\r\x1b[2K')

    def say(act, detail):
        line = f'{act} - {detail}'
        if line == st['line']:
            return
        st['line'], st['act'] = line, act
        clear_live()
        print(f'[{time.monotonic() - start:6.1f}초] {line}', flush=True)
        if act in FINAL:
            done.append(True)

    def on_log(msg):
        if msg.name == 'approach_node':
            m = re.search(r'단계 ([A-Z_]+)', msg.msg)
            if m:
                st['approach'] = m.group(1)
        if msg.name == 'gripper_node' and '닫기 →' in msg.msg:
            m = re.search(r'멈춘 위치 (-?\d+), 부하 (-?\d+)', msg.msg)
            st['grip'] = f'집게 멈춘 위치 {m.group(1)}, 부하 {m.group(2)}' if m else ''
            return
        for name, key, act, detail in EVENTS:
            if msg.name != name or key not in msg.msg:
                continue
            # 잡은 뒤에는 큐브 접근 노드의 단계 변화로 "탐색중"이 다시 끼어들지 않게 한다
            if act == '탐색중' and st['act'] in ('잡음', '돌아감', '도착'):
                return
            if act == '잡음':
                detail = '그리퍼로 큐브를 잡음' + (f' ({st["grip"]})' if st['grip'] else '')
            elif act == '놓음' and '실패' in msg.msg and '(' in msg.msg:
                detail += ' ' + msg.msg[msg.msg.index('('):]
            elif act == '도착' and '(' in msg.msg:
                detail += ' ' + msg.msg[msg.msg.index('('):]           # 예: (출발점 6 cm 앞에서 더 가까워지지 못함)
            if act in ('탐색중', '발견', '돌아감', '도착'):
                detail += where()
            say(act, detail)
            return

    def on_status(msg):
        try:
            s = json.loads(msg.data)
        except ValueError:
            return
        st['status_t'] = time.monotonic()
        if s.get('pose'):
            st['pose'] = s['pose']
        if s.get('phase'):
            st['phase'] = s['phase']
        st['cube'] = bool(s.get('cube'))
        if not st['cube']:
            return
        now = time.monotonic()
        if st['act'] in ('출발', '탐색중') and (st['seen_t'] is None or now - st['seen_t'] > LOST_S):
            say('발견', '카메라에 큐브가 보임' + where())
        st['seen_t'] = now

    def on_cmd(msg):
        st['v'], st['w'], st['cmd_t'] = msg.twist.linear.x, msg.twist.angular.z, time.monotonic()

    def doing():
        if st['act'] in ('정지', None):          # 출발 전에는 이전 주행의 마지막 단계(DONE 등)가 남아 있을 수 있다
            return '출발 신호 기다리는 중'
        if st['approach'] in APPROACH_DOING and st['phase'] not in ('MAP_RETURN', 'DONE'):
            return APPROACH_DOING[st['approach']]
        return DRIVE_DOING.get(st['phase'], st['phase'] or '상태 모름')

    def draw():
        now = time.monotonic()
        moving = st['cmd_t'] is not None and now - st['cmd_t'] < 0.5
        v, w = (st['v'], st['w']) if moving else (0.0, 0.0)
        stale = st['status_t'] is None or now - st['status_t'] > 1.0
        p = st['pose']
        parts = [                          # 폭이 좁으면 뒤가 잘리므로 중요한 것부터
            doing(),
            f'v{v:+.2f} w{w:+.2f}',
            '큐브O' if st['cube'] else '큐브X',
            f'({p[0]:.2f},{p[1]:.2f})' if p else '(-)',
            f'{st["phase"] or "-"}/{st["approach"] or "-"}',
        ]
        if stale:
            parts.append('주행 상태 안 옴')
        width = shutil.get_terminal_size((80, 24)).columns - 1
        sys.stdout.write('\r\x1b[2K' + fit(f'[{now - start:7.2f}] ' + ' | '.join(parts), width))
        sys.stdout.flush()

    node.create_subscription(Log, '/rosout', on_log, QoSProfile(depth=100))
    node.create_subscription(String, '/drive_node/status', on_status, QoSProfile(depth=10))
    node.create_subscription(TwistStamped, '/cmd_vel', on_cmd, QoSProfile(depth=10))
    print('진행 상태를 봅니다 (Ctrl+C: 화면만 닫음, 로봇은 계속 움직임)', flush=True)
    next_draw = time.monotonic()
    try:
        arrived = None
        while rclpy.ok() and not done:
            rclpy.spin_once(node, timeout_sec=0.01)
            if live and time.monotonic() >= next_draw:
                draw()
                next_draw += LIVE_PERIOD_S
            if st['act'] == '도착':
                arrived = arrived or time.monotonic()
                if time.monotonic() - arrived > RELEASE_WAIT_S:
                    clear_live()
                    print('(큐브 놓기 로그가 없음: release_at_home이 꺼져 있거나 그리퍼 노드가 없음)', flush=True)
                    break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if live:
            draw()
            print(flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
