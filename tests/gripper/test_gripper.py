#!/usr/bin/env python3
"""그리퍼 서보(Feetech STS3215) 열고 닫기 테스트. 기본은 계획 출력, 실물 실행은 --execute가 필요하다.

SO-ARM 팔로워 집게와 같은 구성: STS3215 + USB 버스 서보 어댑터(/dev/ttyACM*), 1 Mbps, ID 6.
PWM이 아니라 시리얼 버스로 명령을 보낸다(pyserial). 위치는 0~4095(한 바퀴)다.
ROS 없이 이 파일 하나로 돈다. ROS 노드(tests/camera/cube_perception/gripper_node.py)도 같은 프로토콜을 쓴다.

  python3 test_gripper.py --watch      토크를 끄고 위치 출력. 손으로 열고 닫아 보며 open/close 위치를 잰다
  python3 test_gripper.py              계획만 출력 (서보 안 움직임)
  python3 test_gripper.py --execute    실제 동작
"""
import argparse
import json
from pathlib import Path
import time

import serial

# STS 메모리 주소
TORQUE_ENABLE, ACCELERATION, GOAL_POSITION, GOAL_SPEED, TORQUE_LIMIT = 40, 41, 42, 46, 48
PRESENT_POSITION, PRESENT_LOAD, MODEL = 56, 60, 3


class Sts:
    """Feetech STS 서보 하나. 패킷: FF FF ID LEN INSTR PARAM... CHECKSUM."""

    def __init__(self, port, baud, servo_id):
        self.s = serial.Serial(port, baud, timeout=0.02)
        self.id = servo_id

    def _xfer(self, instr, params, reply_params):
        body = [self.id, len(params) + 2, instr, *params]
        packet = bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])
        self.s.reset_input_buffer()
        self.s.write(packet)
        self.s.flush()
        data = self.s.read(6 + reply_params + len(packet))
        if data[:len(packet)] == packet:  # 보낸 패킷이 되돌아오는 어댑터가 있다
            data = data[len(packet):]
        k = data.find(b"\xff\xff")
        if k < 0 or len(data) - k < 6 + reply_params:
            raise RuntimeError(f"ID {self.id} 응답 없음 (포트, 속도, ID, 서보 전원 확인)")
        return data[k + 5:k + 5 + reply_params]

    def read(self, addr, size):
        d = self._xfer(0x02, (addr, size), size)
        return d[0] if size == 1 else d[0] | d[1] << 8

    def write(self, addr, value, size):
        params = (addr, value & 0xFF) if size == 1 else (addr, value & 0xFF, (value >> 8) & 0xFF)
        self._xfer(0x03, params, 0)

    def hold(self, contact, direction, c):
        # direction: 닫는 방향 (닫을수록 위치가 늘면 +1, 줄면 -1)
        """잡은 자리에서 squeeze 단계만 더 누르는 위치로 목표를 바꿔, 계속 최대 힘으로 밀지 않게 한다.

        STS3215는 부하가 과부하 기준(2026-10-27 이 서보: 25%)을 보호 시간 넘게 넘으면 토크를 풀어 버린다.
        큐브를 잡은 채 닫힘 위치를 목표로 두면 토크 제한까지 계속 밀어서 곧 풀린다.
        """
        squeeze = int(c["grip_squeeze"])
        while True:
            self.write(GOAL_POSITION, int(contact + direction * squeeze), 2)
            time.sleep(0.3)
            load = abs(self.load())
            if load <= c["hold_load_max"] or squeeze <= 0:
                return squeeze, load
            squeeze -= 5

    def load(self):
        v = self.read(PRESENT_LOAD, 2)
        return -(v & 0x7FFF) if v & 0x8000 else v

    def move_and_wait(self, target, c):
        """목표로 보내고 멈출 때까지 기다린 뒤 멈춘 위치를 돌려준다(큐브를 잡으면 목표 전에 멈춘다)."""
        # 과부하 보호로 토크가 풀렸을 수 있어서 움직일 때마다 다시 켠다
        self.write(TORQUE_ENABLE, 1, 1)
        self.write(ACCELERATION, int(c["acceleration"]), 1)
        self.write(GOAL_SPEED, int(c["speed"]), 2)
        self.write(GOAL_POSITION, int(target), 2)
        end = time.monotonic() + c["move_timeout_s"]
        last, still = None, None
        time.sleep(0.05)
        while time.monotonic() < end:
            pos = self.read(PRESENT_POSITION, 2)
            if last is not None and abs(pos - last) <= 2:
                still = still or time.monotonic()
                if time.monotonic() - still >= 0.15:
                    return pos
            else:
                still = None
            last = pos
            time.sleep(0.02)
        return self.read(PRESENT_POSITION, 2)


def load_config(path):
    c = json.loads(path.read_text(encoding="utf-8"))
    for key in ("open_position", "close_position"):
        if not isinstance(c[key], int) or not 0 <= c[key] <= 4095:
            raise ValueError(f"{key}: 0~4095 정수 필요")
    for key in ("speed", "acceleration", "torque_limit", "hold_s", "cycles", "move_timeout_s", "grasp_margin",
                "grip_squeeze", "hold_load_max"):
        if isinstance(c[key], bool) or not isinstance(c[key], (int, float)) or c[key] < 0:
            raise ValueError(f"{key}: 0 이상 숫자 필요")
    if c["torque_limit"] > 1000:
        raise ValueError("torque_limit: 0~1000")
    return c


def watch(servo):
    servo.write(TORQUE_ENABLE, 0, 1)
    print("토크를 껐다. 손으로 그리퍼를 열고 닫아 보며 위치를 본다. Ctrl+C로 끝.")
    lo = hi = None
    while True:
        pos = servo.read(PRESENT_POSITION, 2)
        lo = pos if lo is None else min(lo, pos)
        hi = pos if hi is None else max(hi, pos)
        print(f"\r위치 {pos:4d}   (본 범위 {lo}~{hi})   ", end="", flush=True)
        time.sleep(0.1)


def execute(servo, c):
    servo.write(TORQUE_LIMIT, int(c["torque_limit"]), 2)
    servo.write(TORQUE_ENABLE, 1, 1)
    direction = 1 if c["close_position"] > c["open_position"] else -1
    for n in range(1, int(c["cycles"]) + 1):
        pos = servo.move_and_wait(c["open_position"], c)
        print(f"[{n}/{int(c['cycles'])}] 열기 -> 목표 {c['open_position']}, 멈춘 위치 {pos}")
        time.sleep(c["hold_s"])
        pos = servo.move_and_wait(c["close_position"], c)
        short = (c["close_position"] - pos) * direction
        grasped = short >= c["grasp_margin"]
        print(f"[{n}/{int(c['cycles'])}] 닫기 -> 목표 {c['close_position']}, 멈춘 위치 {pos}, "
              f"부하 {servo.load()} ({'잡음' if grasped else '빈손'}, {short}단계 덜 닫힘)")
        if grasped:
            squeeze, load = servo.hold(pos, direction, c)
            print(f"          잡은 채 유지: {squeeze}단계 더 누름, 부하 {load}")
        time.sleep(c["hold_s"])
    print("완료: 열린 상태로 복귀")
    servo.move_and_wait(c["open_position"], c)


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    p.add_argument("--port", help="config의 port 덮어쓰기")
    p.add_argument("--execute", action="store_true", help="실제로 서보를 움직인다")
    p.add_argument("--watch", action="store_true", help="토크를 끄고 위치만 출력한다")
    args = p.parse_args()

    c = load_config(args.config)
    port = args.port or c["port"]
    print(f"{port}  {c['baud']} bps  ID {c['servo_id']}  "
          f"열림 {c['open_position']} / 닫힘 {c['close_position']}  속도 {c['speed']}  "
          f"토크 제한 {c['torque_limit']}  x {int(c['cycles'])}회")
    if not (args.execute or args.watch):
        print("계획만 출력했습니다. 위치를 재려면 --watch, 실제로 움직이려면 --execute를 붙이세요.")
        return
    if args.execute and c["open_position"] == c["close_position"]:
        raise SystemExit("open_position과 close_position이 같다(미설정). --watch로 위치를 재서 config.json에 넣는다.")

    servo = Sts(port, int(c["baud"]), int(c["servo_id"]))
    print(f"모델 {servo.read(MODEL, 2)}, 현재 위치 {servo.read(PRESENT_POSITION, 2)}")
    try:
        if args.watch:
            watch(servo)
        else:
            execute(servo, c)
    except KeyboardInterrupt:
        print()
    finally:
        # Ctrl+C 포함 어떤 경우에도 토크를 끈다
        servo.write(TORQUE_ENABLE, 0, 1)
        servo.s.close()


if __name__ == "__main__":
    main()
