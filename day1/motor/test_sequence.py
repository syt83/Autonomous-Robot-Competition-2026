#!/usr/bin/env python3
"""기본은 계획 출력. 실물 실행은 --execute가 필요하다."""
import argparse
import json
import math
from pathlib import Path
import time


def load_config(path):
    c = json.loads(path.read_text(encoding="utf-8"))
    def number(value, minimum=0, strict=False):
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError("숫자 설정 필요")
        if not math.isfinite(value) or (value <= minimum if strict else value < minimum):
            raise ValueError("설정 범위 오류")
    if not isinstance(c["topic"], str) or not c["topic"].strip():
        raise ValueError("topic 필요")
    for key in ("publish_hz", "subscriber_timeout_s", "stop_repeat_s"):
        number(c[key], strict=True)
    for key in ("initial_stop_s", "between_stop_s"):
        number(c[key])
    if not c["steps"]:
        raise ValueError("동작 목록 필요")
    for step in c["steps"]:
        number(step["duration_s"], strict=True)
        for key in ("linear_x", "angular_z"):
            number(abs(step[key]))
    return c


def execute(c):
    # SIGINT 기본 처리로 Ctrl+C도 finally 정지 경로를 거친다.
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import TwistStamped
    node = None
    pub = None
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = rclpy.create_node("day1_motor_test")
        pub = node.create_publisher(TwistStamped, c["topic"], 10)
        def send_for(seconds, linear=0.0, angular=0.0):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                msg = TwistStamped()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.twist.linear.x = float(linear)
                msg.twist.angular.z = float(angular)
                pub.publish(msg)
                time.sleep(min(1 / c["publish_hz"], max(0, end - time.monotonic())))
        deadline = time.monotonic() + c["subscriber_timeout_s"]
        while pub.get_subscription_count() == 0:
            if time.monotonic() >= deadline:
                raise TimeoutError("cmd_vel 구독자 연결 대기 시간 초과")
            rclpy.spin_once(node, timeout_sec=min(0.1, 1 / c["publish_hz"]))
        send_for(c["initial_stop_s"])
        for i, step in enumerate(c["steps"]):
            if i:
                send_for(c["between_stop_s"])
            send_for(step["duration_s"], step["linear_x"], step["angular_z"])
    finally:
        try:
            if node is not None and pub is not None:
                # 재차 Ctrl+C를 눌러도 남은 정지 발행을 시도한다.
                end = time.monotonic() + c["stop_repeat_s"]
                while time.monotonic() < end:
                    try:
                        msg = TwistStamped()
                        msg.header.stamp = node.get_clock().now().to_msg()
                        pub.publish(msg)
                        time.sleep(1 / c["publish_hz"])
                    except KeyboardInterrupt:
                        continue
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("config.json"))
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()
    c = load_config(args.config)
    print(json.dumps(c, ensure_ascii=False, indent=2))
    print("원위치 복귀 경로가 아니며 자동 합격 판정은 없습니다.", flush=True)
    if args.execute:
        execute(c)
    else:
        print("계획만 출력했습니다. ROS 메시지는 발행하지 않았습니다.")


if __name__ == "__main__":
    main()
