#!/usr/bin/env python3
"""그리퍼 서보(MG90S) 열고 닫기 테스트. 기본은 계획 출력, 실물 실행은 --execute가 필요하다.

Pi 5에서 gpiozero(lgpio 백엔드)로 PWM을 낸다. 서보 전원은 Pi 5V 핀이 아닌 별도 5V 전원을 쓰고
GND만 Pi와 공통으로 묶는다.
"""
import argparse
import json
import math
from pathlib import Path
import time


def load_config(path):
    c = json.loads(path.read_text(encoding="utf-8"))

    def number(key, minimum=0, strict=False):
        v = c[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            raise ValueError(f"{key}: 숫자 설정 필요")
        if v <= minimum if strict else v < minimum:
            raise ValueError(f"{key}: 설정 범위 오류")

    if not isinstance(c["gpio_pin"], int) or isinstance(c["gpio_pin"], bool):
        raise ValueError("gpio_pin: 정수 필요")
    for key in ("min_pulse_ms", "max_pulse_ms", "move_time_s", "step_deg"):
        number(key, strict=True)
    for key in ("hold_s", "cycles"):
        number(key)
    if c["min_pulse_ms"] >= c["max_pulse_ms"]:
        raise ValueError("min_pulse_ms는 max_pulse_ms보다 작아야 함")
    for key in ("open_angle", "close_angle", "start_angle"):
        number(key)
        if c[key] > 180:
            raise ValueError(f"{key}: 0~180도 범위여야 함")
    if c["open_angle"] == c["close_angle"]:
        raise ValueError("open_angle과 close_angle이 같음")
    return c


def sweep(servo, a, b, move_time_s, step_deg):
    """a에서 b까지 step_deg 단위로 move_time_s 동안 천천히 이동한다."""
    steps = max(1, math.ceil(abs(b - a) / step_deg))
    for i in range(1, steps + 1):
        servo.angle = a + (b - a) * i / steps
        time.sleep(move_time_s / steps)


def execute(c):
    from gpiozero import AngularServo

    servo = AngularServo(
        c["gpio_pin"],
        initial_angle=None,  # 생성 시 임의 위치로 튀지 않게 PWM 출력 없이 시작
        min_angle=0,
        max_angle=180,
        min_pulse_width=c["min_pulse_ms"] / 1000,
        max_pulse_width=c["max_pulse_ms"] / 1000,
    )
    try:
        pos = c["start_angle"]
        servo.angle = pos
        time.sleep(1.0)
        for n in range(1, int(c["cycles"]) + 1):
            print(f"[{n}/{int(c['cycles'])}] 열기 -> {c['open_angle']}도")
            sweep(servo, pos, c["open_angle"], c["move_time_s"], c["step_deg"])
            pos = c["open_angle"]
            time.sleep(c["hold_s"])
            print(f"[{n}/{int(c['cycles'])}] 닫기 -> {c['close_angle']}도")
            sweep(servo, pos, c["close_angle"], c["move_time_s"], c["step_deg"])
            pos = c["close_angle"]
            time.sleep(c["hold_s"])
        print("완료: 열린 상태로 복귀")
        sweep(servo, pos, c["open_angle"], c["move_time_s"], c["step_deg"])
        time.sleep(0.5)
    finally:
        # Ctrl+C 포함 어떤 경우에도 PWM을 끊고 핀을 해제한다.
        servo.detach()
        servo.close()


def main():
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    p.add_argument("--pin", type=int, help="config의 gpio_pin 덮어쓰기 (BCM 번호)")
    p.add_argument("--execute", action="store_true", help="실제로 서보를 움직인다")
    args = p.parse_args()

    c = load_config(args.config)
    if args.pin is not None:
        c["gpio_pin"] = args.pin
    print(f"GPIO{c['gpio_pin']}  펄스 {c['min_pulse_ms']}~{c['max_pulse_ms']} ms  "
          f"열림 {c['open_angle']}도 / 닫힘 {c['close_angle']}도  "
          f"{c['move_time_s']}s 이동 x {int(c['cycles'])}회")
    if not args.execute:
        print("계획만 출력했습니다. 실제로 움직이려면 --execute를 붙이세요.")
        return
    execute(c)


if __name__ == "__main__":
    main()
