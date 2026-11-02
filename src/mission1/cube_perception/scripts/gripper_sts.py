#!/usr/bin/env python3
"""그리퍼 서보(Feetech STS3215) 단독 확인 도구. ROS 없이 Pi에서 실행한다.

  gripper_sts.py status          상태 읽기 (움직이지 않음)
  gripper_sts.py watch           토크를 끄고 위치를 계속 출력. 손으로 열고 닫아 보며 위치를 잰다
  gripper_sts.py open            config/gripper.yaml의 open_position으로
  gripper_sts.py close           close_position으로. 멈춘 위치로 잡았는지(빈손인지) 판단
  gripper_sts.py goto 2100       지정 위치로
  gripper_sts.py cycle 3         열기·닫기 3번
  gripper_sts.py off             토크 끄기 (손으로 움직일 수 있게)
  gripper_sts.py grip 30         큐브를 잡아 유지하고 30초 동안 위치·부하·전류를 기록 (유지력 실측용)
                                 --torque-limit, --squeeze, --load-max로 config 값을 바꿔 시험, --csv로 저장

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
parser.add_argument('command', choices=['status', 'watch', 'open', 'close', 'goto', 'cycle', 'off', 'grip'])
parser.add_argument('value', nargs='?', type=int, help='goto 위치, cycle 횟수, grip 기록 시간(초)')
parser.add_argument('--config', type=Path, default=ROOT / 'config' / 'gripper.yaml')
parser.add_argument('--port', help='config의 port 덮어쓰기')
parser.add_argument('--torque-limit', type=int, help='grip: config의 torque_limit 덮어쓰기')
parser.add_argument('--squeeze', type=int, help='grip: config의 grip_squeeze 덮어쓰기')
parser.add_argument('--load-max', type=int, help='grip: config의 hold_load_max 덮어쓰기')
parser.add_argument('--csv', type=Path, help='grip: 기록을 CSV로 저장')
args = parser.parse_args()

p = yaml.safe_load(args.config.read_text(encoding='utf-8'))['gripper_node']['ros__parameters']
for key, value in (('torque_limit', args.torque_limit), ('grip_squeeze', args.squeeze),
                   ('hold_load_max', args.load_max)):
    if value is not None:
        p[key] = value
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
    elif args.command == 'grip':
        # gripper_node.on_close와 같은 순서: 닫기 → 잡았는지 판단 → 멈춘 위치 + squeeze로 유지.
        # 유지하는 동안 큐브를 저울(또는 추)로 당겨 빠지는 힘을 재고, 그동안의 위치·부하·전류를 기록한다
        need_config()
        print(f"torque_limit {p['torque_limit']}, grip_squeeze {p['grip_squeeze']}, "
              f"hold_load_max {p['hold_load_max']}")
        go(p['open_position'], '열기')
        input('큐브를 집게 사이에 놓고 Enter ')
        target = p['close_position']
        direction = 1 if target > p['open_position'] else -1
        contact = go(target, '닫기')
        short = (target - contact) * direction
        if short < p['grasp_margin']:
            sys.exit(f'빈손으로 판단 ({short}단계 덜 닫힘). 큐브 위치를 확인한다')
        squeeze, load = servo.hold(contact, direction, p['grip_squeeze'], p['hold_load_max'])
        print(f'잡음 ({short}단계 덜 닫힘). 유지: {squeeze}단계, 부하 {load}')
        seconds = args.value or 30
        print(f'{seconds}초 기록. 지금 큐브를 당긴다. Ctrl+C로 일찍 끝냄')
        rows = []
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            row = (round(time.monotonic() - t0, 2), servo.position(), servo.load(), servo.current())
            rows.append(row)
            print(f'\r{row[0]:5.1f} s  위치 {row[1]:4d} (닿은 자리 {row[1] - contact:+d})  '
                  f'부하 {row[2]:5d}  전류 {row[3]:5d}   ', end='', flush=True)
            time.sleep(0.1)
        print()
        loads = [abs(r[2]) for r in rows]
        print(f'위치 {min(r[1] for r in rows)}~{max(r[1] for r in rows)}, 최대 부하 {max(loads)}, '
              f'평균 부하 {sum(loads) / len(loads):.0f}')
        if args.csv:
            args.csv.write_text('t_s,position,load,current\n' + ''.join(f'{",".join(map(str, r))}\n' for r in rows),
                                encoding='utf-8')
            print('저장:', args.csv)
except KeyboardInterrupt:
    print()
finally:
    if args.command != 'status':
        servo.torque(False)
    bus.close()
