"""D435i 드라이버 영상으로 검출 → 검증 게이트 → 시간 필터를 실시간으로 보는 도구 (노트북 전용).

화면
  초록 상자     게이트 통과 후보
  빨간 상자     게이트 탈락 후보 (옆에 이유: too_far, too_wide, size_mismatch, above_horizon)
  큰 노란 원    시간 필터가 확정·유지 중인 큐브 위치 (TRACKING, OCCLUDED)
  위쪽 글씨     상태, 전방·좌측 거리(m), 방위각, 신뢰도, 확정 프레임 수, 처리 지연

조작
  q 또는 ESC   종료
  p            (--tune-lateral) 현재 lens_y_mm, yaw_deg 값을 camera.yaml 형식으로 출력

--tune-lateral: 좌우 보정 값을 슬라이더로 맞춘다. 큐브를 로봇 중심선 위 가까운 곳(약 50 cm)에 놓고
lens_y로 y를 0에 맞추고, 먼 곳(약 150~200 cm)에 놓고 yaw로 y를 0에 맞춘다. 두 번쯤 번갈아 반복한다.

설정: config/hsv.yaml(검출), config/camera.yaml(카메라), config/gate.yaml(게이트·필터)
실행 예: python3 src/mission1/cube_perception/tools/track_ros.py --scale 1.6
"""
import argparse
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cube_detector import detect, load_config  # noqa: E402
from cube_detector.gate import check_all, load_gate  # noqa: E402
from cube_detector.geometry import load_camera  # noqa: E402
from cube_detector.tracker import IN_GRIPPER, NONE, OCCLUDED, TRACKING, CubeTracker  # noqa: E402

TOPIC = "/camera/camera/color/image_raw"
WIN = "track_ros  (green: gate ok / red: rejected / yellow: tracked)"
STATE_COLOR = {NONE: (180, 180, 180), TRACKING: (0, 255, 0), OCCLUDED: (0, 200, 255), IN_GRIPPER: (255, 0, 255)}

parser = argparse.ArgumentParser()
parser.add_argument("--scale", type=float, default=1.6, help="창 확대 배율")
parser.add_argument("--tune-lateral", action="store_true", help="lens_y_mm, yaw_deg 슬라이더로 좌우 보정 맞추기")
args = parser.parse_args()

cfg, cam, gate_cfg = load_config(), load_camera(), load_gate()
tracker = CubeTracker(gate_cfg)

rclpy.init()
node = Node("track_ros")
latest = {"frame": None, "stamp": None, "new": False}


def on_image(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    latest["frame"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    latest["stamp"] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9  # 캡처 시각
    latest["new"] = True


node.create_subscription(Image, TOPIC, on_image, qos_profile_sensor_data)
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
cv2.resizeWindow(WIN, int(640 * args.scale), int(480 * args.scale))
if args.tune_lateral:
    # 슬라이더는 정수라 lens_y는 mm + 100, yaw는 0.1도 단위 + 100으로 둔다
    cv2.createTrackbar("lens_y+100", WIN, int(round(cam.lens_y_mm)) + 100, 200, lambda v: None)
    cv2.createTrackbar("yaw*10+100", WIN, int(round(cam.yaw_deg * 10)) + 100, 200, lambda v: None)


def to_pixel(forward_mm, left_mm):
    """로봇 기준 바닥 점을 화면 픽셀로 되돌린다(표시용, 왜곡은 무시)."""
    x, y = forward_mm - cam.lens_x_mm, left_mm - cam.lens_y_mm
    yaw = math.radians(cam.yaw_deg)
    x, y = x * math.cos(yaw) + y * math.sin(yaw), -x * math.sin(yaw) + y * math.cos(yaw)
    t = math.radians(cam.tilt_deg)
    # 카메라 좌표: 오른쪽 = -좌측, 아래·앞은 기울기만큼 회전
    xc = -y
    yc = -(x * math.sin(t)) + cam.height_mm * math.cos(t)
    zc = x * math.cos(t) + cam.height_mm * math.sin(t)
    if zc <= 0:
        return None
    return int(cam.cx + cam.fx * xc / zc), int(cam.cy + cam.fy * yc / zc)


while True:
    rclpy.spin_once(node, timeout_sec=0.03)
    if not latest["new"]:
        if cv2.waitKey(1) & 0xFF in (ord("q"), 27):
            break
        continue
    latest["new"] = False
    frame, stamp = latest["frame"], latest["stamp"]
    if args.tune_lateral:
        cam.lens_y_mm = cv2.getTrackbarPos("lens_y+100", WIN) - 100.0
        cam.yaw_deg = (cv2.getTrackbarPos("yaw*10+100", WIN) - 100) / 10.0
    t0 = time.time()
    size = (frame.shape[1], frame.shape[0])
    checked = check_all(detect(frame, cfg), cam, gate_cfg, size)
    state = tracker.update(stamp, checked)
    work_ms = (time.time() - t0) * 1000

    view = frame.copy()
    for ch in checked:
        c = ch.candidate
        color = (0, 255, 0) if ch.accepted else (0, 0, 255)
        cv2.rectangle(view, (c.x, c.y), (c.x + c.w, c.y + c.h), color, 2)
        if ch.accepted and ch.forward_mm is not None:
            text = f"{ch.forward_mm / 1000:.2f}m {math.degrees(ch.bearing_rad):+.0f}deg"
        else:
            text = ch.reason
        cv2.putText(view, text, (c.x, max(c.y - 6, 12)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

    if state.state in (TRACKING, OCCLUDED):
        px = to_pixel(state.x * 1000, state.y * 1000)
        if px is not None:
            cv2.circle(view, px, 14, (0, 255, 255), 2)

    lag_ms = (node.get_clock().now().nanoseconds * 1e-9 - stamp) * 1000
    color = STATE_COLOR[state.state]
    cv2.putText(view, f"{state.state_name}  x={state.x:.2f}m y={state.y:+.2f}m "
                f"bearing={math.degrees(state.bearing):+.0f}deg", (6, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)
    cv2.putText(view, f"conf={state.confidence:.1f} frames={state.frames_tracked}  "
                f"work={work_ms:.1f}ms lag={lag_ms:.0f}ms", (6, 40),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    if args.tune_lateral:
        cv2.putText(view, f"lens_y_mm={cam.lens_y_mm:+.0f} yaw_deg={cam.yaw_deg:+.1f}", (6, 62),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 0, 255), 1)
    cv2.imshow(WIN, view)
    key = cv2.waitKey(1) & 0xFF
    if key in (ord("q"), 27):
        break
    if key == ord("p") and args.tune_lateral:
        print(f"lens_y_mm: {cam.lens_y_mm:.1f}\nyaw_deg: {cam.yaw_deg:.2f}", flush=True)

node.destroy_node()
rclpy.shutdown()
