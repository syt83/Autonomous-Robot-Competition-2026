#!/usr/bin/env python3
"""Pi 내부 sensor_data QoS 영상 구독 측정. 자동 합격 판정 없음."""
import argparse
import json
import math
from pathlib import Path
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=Path(__file__).with_name("measure.json"))
    args = parser.parse_args()
    c = json.loads(args.config.read_text(encoding="utf-8"))
    for key in ("duration_s", "first_frame_timeout_s"):
        if isinstance(c[key], bool) or not isinstance(c[key], (int, float)) or not math.isfinite(c[key]) or c[key] <= 0:
            raise ValueError("측정 시간은 양의 유한 수여야 합니다")
    if not isinstance(c["topic"], str) or not c["topic"].strip():
        raise ValueError("topic 필요")
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    rclpy.init()
    node = rclpy.create_node("day1_camera_measure")
    count = 0
    first = last = None
    delay_sum_ms = 0.0
    def receive(msg):
        nonlocal count, first, last, delay_sum_ms
        now = time.monotonic()
        if first is None:
            first = now
        if now - first > c["duration_s"]:
            return
        last = now
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        delay_sum_ms += (node.get_clock().now().nanoseconds - stamp_ns) / 1_000_000
        count += 1
    node.create_subscription(Image, c["topic"], receive, qos_profile_sensor_data)
    start = time.monotonic()
    try:
        while rclpy.ok():
            now = time.monotonic()
            if first is None and now - start >= c["first_frame_timeout_s"]:
                raise TimeoutError("첫 프레임 대기 시간 초과")
            if first is not None and now - first >= c["duration_s"]:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
        interval = last - first if count > 1 else 0
        print(json.dumps({"frames": count, "first_to_last_s": interval,
                          "fps": (count - 1) / interval if interval > 0 else None,
                          "mean_receive_delay_ms": delay_sum_ms / count if count else None}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
