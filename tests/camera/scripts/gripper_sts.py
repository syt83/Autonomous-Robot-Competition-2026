#!/usr/bin/env python3
"""그리퍼 서보(Feetech STS3215) 단독 확인 도구. ROS 없이 Pi에서 실행한다.

  gripper_sts.py status          상태 읽기 (움직이지 않음)
  gripper_sts.py watch           토크를 끄고 위치를 계속 출력. 손으로 열고 닫아 보며 위치를 잰다
  gripper_sts.py open            config/gripper.yaml의 open_position으로
  gripper_sts.py close           close_position으로. 멈춘 위치로 잡았는지(빈손인지) 판단
  gripper_sts.py goto 2100       지정 위치로
  gripper_sts.py cycle 3         열기·닫기 3번
  gripper_sts.py off             토크 끄기 (손으로 움직일 수 있게)

설정(port, servo_id, 위치, 속도, 토크 제한)은 config/gripper.yaml을 읽는다.
처음엔 status → watch로 위치를 재고, gripper.yaml에 넣은 뒤 open/close를 한다.
서보가 끝에 걸려 윙 소리가 나면 Ctrl+C. 종료할 때 토크를 끈다.
"""
import argparse
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from cube_perception.sts_servo import StsBus, StsServo  # noqa: E402

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('command', choices=['status', 'watch', 'open', 'close', 'goto', 'cycle', 'off'])
parser.add_argument('value', nargs='?', type=int, help='goto 위치 또는 cycle 횟수')
parser.add_argument('--config', type=Path, default=ROOT / 'config' / 'gripper.yaml')
parser.add_argument('--port', help='config의 port 덮어쓰기')
args = parser.parse_args()

p = yaml.safe_load(args.config.read_text(encoding='utf-8'))['gripper_node']['ros__parameters']
bus = StsBus(args.port or p['port'], int(p['baud']))
servo = StsServo(bus, int(p['servo_id']))
configured = p['open_position'] != p['close_position']


def need_config():
    if not configured:
        sys.exit('open_position, close_position이 미설정이다. watch로 위치를 재서 config/gripper.yaml에 넣는다.')


def go(target, what):
    servo.set_torque_limit(p['torque_limit'])
    servo.torque(True)
    final = servo.move_and_wait(target, p['speed'], p['acceleration'], p['move_timeout_s'])
    print(f'{what}: 목표 {target}, 멈춘 위치 {final}, 부하 {servo.load()}')
    return final


try:
    if args.command == 'status':
        print(servo.status())
    elif args.command == 'watch':
        servo.torque(False)
        print('토크를 껐다. 손으로 그리퍼를 열고 닫아 보며 위치를 본다. Ctrl+C로 끝.')
        lo = hi = None
        while True:
            pos = servo.position()
            lo, hi = min(pos, lo or pos), max(pos, hi or pos)
            print(f'\r위치 {pos:4d}   (본 범위 {lo}~{hi})   ', end='', flush=True)
            time.sleep(0.1)
    elif args.command == 'open':
        need_config()
        go(p['open_position'], '열기')
    elif args.command == 'close':
        need_config()
        target = p['close_position']
        final = go(target, '닫기')
        direction = 1 if target > p['open_position'] else -1
        short = (target - final) * direction
        print('잡음' if short >= p['grasp_margin'] else '빈손', f'({short}단계 덜 닫힘)')
    elif args.command == 'goto':
        if args.value is None or not 0 <= args.value <= 4095:
            sys.exit('goto는 0~4095 위치가 필요하다')
        go(args.value, '이동')
    elif args.command == 'cycle':
        need_config()
        for n in range(1, (args.value or 3) + 1):
            go(p['open_position'], f'[{n}] 열기')
            time.sleep(0.5)
            go(p['close_position'], f'[{n}] 닫기')
            time.sleep(0.5)
        go(p['open_position'], '열기')
    elif args.command == 'off':
        servo.torque(False)
        print('토크를 껐다')
except KeyboardInterrupt:
    print()
finally:
    if args.command != 'status':
        servo.torque(False)
    bus.close()
