"""임무 2 노란 경계선을 D435i 영상에서 눈으로 확인하고 원본 사진을 저장하는 도구 (노트북 전용).

사전 조건: realsense2_camera 드라이버가 /camera/camera/color/image_raw를 발행 중이어야 한다.
검출은 로봇과 같은 cube_detector.yellow_boundary 코드와 config/boundary.yaml, camera.yaml을 쓴다.

화면
  왼쪽         카메라. 초록 점은 로봇이 경계로 쓸 가장 가까운 점, 주황 점은 그 밖의 노란 덩어리
  오른쪽       노란 마스크
  위 글씨      바퀴 축 기준 검출 거리(전방, 좌측, 직선거리), 렌즈 기준 줄자 라벨과의 차이(정면 사진만 유효), 커서 아래 픽셀 값

조작
  슬라이더     H_min / H_max / S_min / V_min / MinArea 조정
  1~8          줄자로 잰 전방 거리 설정 (15, 20, 30, 40, 60, 80, 100, 150 cm)
  f / o / l    선 방향 설정 (정면으로 가로지름 / 비스듬히 / 진행 방향과 나란히)
  n            선이 없는 장면으로 설정 (다시 1~8을 누르면 해제)
  b            조명 이름을 다음으로 바꿈 (--lights 목록)
  c            원본 프레임을 PNG로, 촬영 조건과 검출 결과를 JSON으로 저장
  p            현재 슬라이더 값을 config/boundary.yaml 형식으로 출력
  s            점·마스크가 그려진 합성 화면을 저장 (튜닝용 원본이 아니다)
  q 또는 ESC   종료

실행 예: python3 tests/camera/tools/view_boundary.py --line electrical_tape
저장 위치는 기본이 ~/camera_dataset/오늘날짜_boundary 이다 (저장소 밖).
"""
import argparse
import math
import sys
import time
from dataclasses import asdict, replace
from datetime import date
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cube_detector.dataset import save_sample  # noqa: E402
from cube_detector.geometry import load_camera  # noqa: E402
from cube_detector.yellow_boundary import (  # noqa: E402
    boundary_candidates, load_boundary_config, yellow_mask)

TOPIC = "/camera/camera/color/image_raw"
WIN = "view_boundary  (left: camera + points / right: yellow mask)"
DISTANCES = {ord(str(i + 1)): d for i, d in enumerate((15, 20, 30, 40, 60, 80, 100, 150))}
ORIENTATIONS = {ord("f"): "front", ord("o"): "oblique", ord("l"): "parallel"}

parser = argparse.ArgumentParser()
parser.add_argument("--line", default="electrical_tape", help="선 재질 이름 (파일 이름에 쓰인다. 예: electrical_tape, matte_print)")
parser.add_argument("--lights", default="desk,window,dark", help="쉼표로 구분한 조명 이름. b 키로 바꾼다")
parser.add_argument("--out", default=str(Path.home() / "camera_dataset" / f"{date.today().isoformat()}_boundary"))
parser.add_argument("--scale", type=float, default=1.6, help="창 확대 배율. 창 모서리를 끌어 크기를 바꿀 수도 있다")
args = parser.parse_args()
OUT_DIR = Path(args.out)
LIGHTS = [name.strip() for name in args.lights.split(",") if name.strip()]
if not LIGHTS:
    sys.exit("--lights에 조명 이름이 하나 이상 있어야 한다.")

cam = load_camera()
cfg = load_boundary_config()

rclpy.init()
node = Node("view_boundary")
latest = {"frame": None, "stamp": None}


def on_image(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    latest["frame"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)  # 드라이버는 RGB, OpenCV는 BGR
    latest["stamp"] = {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec}


node.create_subscription(Image, TOPIC, on_image, qos_profile_sensor_data)

# 창 크기를 바꿀 수 있게 열고 배율만큼 키운다. 마우스 좌표는 영상 좌표로 들어온다.
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
cv2.resizeWindow(WIN, int(1280 * args.scale), int(480 * args.scale))
for name, init, top in (("H_min", cfg.hue_min, 179), ("H_max", cfg.hue_max, 179), ("S_min", cfg.saturation_min, 255),
                        ("V_min", cfg.value_min, 255), ("MinArea", cfg.min_area_px, 500)):
    cv2.createTrackbar(name, WIN, int(init), top, lambda v: None)

mouse = {"x": 0, "y": 0}
cv2.setMouseCallback(WIN, lambda e, x, y, f, p: mouse.update(x=x % 640, y=y))

shot = {"distance": 30, "orientation": "front", "line": True, "light": 0, "last": "(none)"}
prev, fps = time.time(), 0.0
while True:
    rclpy.spin_once(node, timeout_sec=0.03)
    frame = latest["frame"]
    if frame is None:
        cv2.waitKey(1)
        continue

    cfg = replace(cfg, hue_min=cv2.getTrackbarPos("H_min", WIN), hue_max=cv2.getTrackbarPos("H_max", WIN),
                  saturation_min=cv2.getTrackbarPos("S_min", WIN), value_min=cv2.getTrackbarPos("V_min", WIN),
                  min_area_px=cv2.getTrackbarPos("MinArea", WIN))

    mask = yellow_mask(frame, cfg)
    candidates = boundary_candidates(frame, cam, cfg)
    view = frame.copy()
    for i, (_, forward, left, u, v) in enumerate(candidates):
        color = (0, 255, 0) if i == 0 else (0, 165, 255)
        cv2.circle(view, (int(u), int(v)), 6, color, 2)
        cv2.putText(view, f"{forward * 100:.0f},{left * 100:.0f}cm", (int(u) + 8, max(int(v) - 8, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)

    mx, my = mouse["x"], min(mouse["y"], frame.shape[0] - 1)
    b, g, r = frame[my, mx]
    h, s, v = cv2.cvtColor(frame[my:my + 1, mx:mx + 1], cv2.COLOR_BGR2HSV)[0, 0]
    cv2.drawMarker(view, (mx, my), (255, 255, 0), cv2.MARKER_CROSS, 12, 1)
    now = time.time()
    fps = 0.9 * fps + 0.1 / max(now - prev, 1e-6)
    prev = now
    cv2.putText(view, f"BGR=({b},{g},{r}) HSV=({h},{s},{v})  fps={fps:.0f}", (6, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)

    if candidates:
        distance_mm, forward, left, _, _ = candidates[0]
        result = f"line {forward * 100:.1f} fwd, {left * 100:.1f} left, {distance_mm / 10:.1f}cm  n={len(candidates)}"
        if shot["line"]:
            # 라벨은 렌즈 아래 바닥 기준, 검출은 바퀴 축 기준이다.
            result += f"  err={(forward * 1000 - cfg.lens_forward_mm) / 10 - shot['distance']:+.1f}cm"
        result_color = (0, 255, 0) if shot["line"] else (0, 0, 255)
    else:
        result = "no line"
        result_color = (0, 0, 255) if shot["line"] else (0, 255, 0)
    cv2.putText(view, result, (6, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.5, result_color, 1)

    light = LIGHTS[shot["light"]]
    label = f"{shot['distance']}cm {shot['orientation']}" if shot["line"] else "no line scene"
    cv2.putText(view, f"[{args.line}/{light}] {label}", (6, frame.shape[0] - 26),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)
    cv2.putText(view, f"last: {shot['last']}", (6, frame.shape[0] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1)

    canvas = np.hstack([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
    cv2.imshow(WIN, canvas)

    key = cv2.waitKey(1) & 0xFF
    if key in (ord("q"), 27):
        break
    if key in DISTANCES:
        shot["distance"], shot["line"] = DISTANCES[key], True
    if key in ORIENTATIONS:
        shot["orientation"], shot["line"] = ORIENTATIONS[key], True
    if key == ord("n"):
        shot["line"] = False
    if key == ord("b"):
        shot["light"] = (shot["light"] + 1) % len(LIGHTS)
    if key == ord("c"):
        raw = latest["frame"].copy()  # 점·글씨가 그려지지 않은 원본
        nearest = boundary_candidates(raw, cam, cfg)
        meta = {
            "line_material": args.line,
            "light": light,
            "line_present": shot["line"],
            "distance_cm": shot["distance"] if shot["line"] else None,
            "orientation": shot["orientation"] if shot["line"] else None,
            "detected_count": len(nearest),
            "detected_forward_m": nearest[0][1] if nearest else None,
            "detected_left_m": nearest[0][2] if nearest else None,
            "boundary_config": asdict(cfg),
            "camera_height_mm": cam.height_mm,
            "camera_tilt_deg": cam.tilt_deg,
            "stamp": latest["stamp"],
        }
        if shot["line"]:
            prefix = f"{args.line}_{light}_{shot['distance']}cm_{shot['orientation']}"
        else:
            prefix = f"{args.line}_{light}_none"
        path = save_sample(OUT_DIR, raw, meta, prefix)
        shot["last"] = path.name
        print("saved", path, flush=True)
    if key == ord("p"):
        print(f"hue_min: {cfg.hue_min}\nhue_max: {cfg.hue_max}\nsaturation_min: {cfg.saturation_min}\n"
              f"value_min: {cfg.value_min}\nmin_area_px: {cfg.min_area_px}", flush=True)
    if key == ord("s"):
        path = OUT_DIR / "_composite" / f"snap_{int(time.time())}.png"
        path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(path), canvas)
        print("saved", path, flush=True)

node.destroy_node()
rclpy.shutdown()
