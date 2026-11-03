"""D435i 드라이버 영상으로 HSV 검출을 눈으로 확인하고, 튜닝용 원본 사진을 저장하는 도구 (노트북 전용).

사전 조건: realsense2_camera 드라이버가 /camera/camera/color/image_raw를 발행 중이어야 한다.
(docs/guides/camera/pi-realsense-setup.md의 실행 방법 참고)

조작
  슬라이더     H1_hi / H2_lo / S_min / V_min / ROI% 조정
  마우스 이동  커서 아래 픽셀의 BGR/HSV 값 표시
  1~7          촬영 거리 설정 (30, 50, 80, 120, 200, 250, 300 cm)
  f / l / r    큐브 방향 설정 (정면 / 왼쪽 / 오른쪽)
  n            큐브가 없는 장면으로 설정 (다시 1~7을 누르면 해제)
  c            원본 프레임을 PNG로, 촬영 조건을 JSON으로 저장
  p            현재 슬라이더 값을 config/hsv.yaml 형식으로 출력
  s            박스·마스크가 그려진 합성 화면을 저장 (튜닝용 원본이 아니다)
  q 또는 ESC   종료

실행 예: python3 src/mission1/cube_perception/tools/view_ros.py --light desk --scale 2
저장 위치는 기본이 ~/camera_dataset/오늘날짜 이다 (저장소 밖).
"""
import argparse
import sys
import time
from datetime import date
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cube_detector import detect, load_config, red_mask  # noqa: E402
from cube_detector.dataset import sample_prefix, save_sample  # noqa: E402

TOPIC = "/camera/camera/color/image_raw"
DRIVER = "/camera/camera"
WIN = "view_ros  (left: camera + box / right: red mask)"
DISTANCES = {ord(str(i + 1)): d for i, d in enumerate((30, 50, 80, 120, 200, 250, 300))}
ANGLES = {ord("f"): "front", ord("l"): "left", ord("r"): "right"}
CAMERA_PARAMS = [
    "rgb_camera.enable_auto_exposure", "rgb_camera.exposure", "rgb_camera.gain",
    "rgb_camera.enable_auto_white_balance", "rgb_camera.white_balance",
    "rgb_camera.brightness", "rgb_camera.contrast", "rgb_camera.saturation",
    "rgb_camera.gamma", "rgb_camera.sharpness", "rgb_camera.backlight_compensation",
]

parser = argparse.ArgumentParser()
parser.add_argument("--light", default="unknown", help="조명 이름 (파일 이름에 쓰인다. 예: desk, fluor, dark)")
parser.add_argument("--out", default=str(Path.home() / "camera_dataset" / date.today().isoformat()))
parser.add_argument("--height-mm", type=float, default=100.0, help="바닥에서 렌즈 중심까지 높이(mm)")
parser.add_argument("--tilt-deg", type=float, default=None, help="아래로 기울인 각도(도). 모르면 생략")
parser.add_argument("--scale", type=float, default=1.6, help="창 확대 배율. 창 모서리를 끌어 크기를 바꿀 수도 있다")
args = parser.parse_args()
OUT_DIR = Path(args.out)

cfg = load_config()
r1, r2 = cfg.red_ranges[0], cfg.red_ranges[1]

rclpy.init()
node = Node("view_ros")
latest = {"frame": None, "stamp": None}


def on_image(msg):
    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, 3)
    latest["frame"] = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)  # 드라이버는 RGB, OpenCV는 BGR
    latest["stamp"] = {"sec": msg.header.stamp.sec, "nanosec": msg.header.stamp.nanosec}


node.create_subscription(Image, TOPIC, on_image, qos_profile_sensor_data)
param_client = node.create_client(GetParameters, f"{DRIVER}/get_parameters")


def read_camera_params():
    """드라이버의 컬러 카메라 설정(노출, 화이트밸런스 등)을 읽는다. 실패하면 빈 값을 돌려준다."""
    if not param_client.wait_for_service(timeout_sec=1.0):
        return {}
    request = GetParameters.Request(names=CAMERA_PARAMS)
    future = param_client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
    if future.result() is None:
        return {}
    out = {}
    for name, value in zip(CAMERA_PARAMS, future.result().values):
        # ParameterType: 1 bool, 2 integer, 3 double
        out[name] = {1: value.bool_value, 2: value.integer_value, 3: value.double_value}.get(value.type)
    return out


# 창 크기를 바꿀 수 있게 열고 배율만큼 키운다. 마우스 좌표는 영상 좌표로 들어온다.
cv2.namedWindow(WIN, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
cv2.resizeWindow(WIN, int(1280 * args.scale), int(480 * args.scale))
for name, init, top in (("H1_hi", r1[1], 30), ("H2_lo", r2[0], 179), ("S_min", cfg.s_min, 255),
                        ("V_min", cfg.v_min, 255), ("ROI_pct", int(cfg.roi_top_ratio * 100), 90)):
    cv2.createTrackbar(name, WIN, int(init), top, lambda v: None)

mouse = {"x": 0, "y": 0}
cv2.setMouseCallback(WIN, lambda e, x, y, f, p: mouse.update(x=x % 640, y=y))

shot = {"distance": 50, "angle": "front", "cube": True, "last": "(없음)"}
prev, fps = time.time(), 0.0
while True:
    rclpy.spin_once(node, timeout_sec=0.03)
    frame = latest["frame"]
    if frame is None:
        cv2.waitKey(1)
        continue

    cfg.red_ranges = [(0, cv2.getTrackbarPos("H1_hi", WIN)), (cv2.getTrackbarPos("H2_lo", WIN), 179)]
    cfg.s_min = cv2.getTrackbarPos("S_min", WIN)
    cfg.v_min = cv2.getTrackbarPos("V_min", WIN)
    cfg.roi_top_ratio = cv2.getTrackbarPos("ROI_pct", WIN) / 100.0

    mask = red_mask(frame, cfg)
    view = frame.copy()
    top_row = int(frame.shape[0] * cfg.roi_top_ratio)
    cv2.line(view, (0, top_row), (frame.shape[1], top_row), (0, 255, 255), 1)  # ROI 경계
    for i, c in enumerate(detect(frame, cfg)):
        color = (0, 255, 0) if i == 0 else (0, 165, 255)
        cv2.rectangle(view, (c.x, c.y), (c.x + c.w, c.y + c.h), color, 2)
        cv2.circle(view, (int(c.center_u), c.bottom_v), 4, (255, 0, 0), -1)  # 밑변 중앙
        cv2.putText(view, f"w={c.w} h={c.h} v={c.bottom_v}", (c.x, max(c.y - 6, 12)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)

    mx, my = mouse["x"], min(mouse["y"], frame.shape[0] - 1)
    b, g, r = frame[my, mx]
    h, s, v = cv2.cvtColor(frame[my:my + 1, mx:mx + 1], cv2.COLOR_BGR2HSV)[0, 0]
    cv2.drawMarker(view, (mx, my), (255, 255, 0), cv2.MARKER_CROSS, 12, 1)
    now = time.time()
    fps = 0.9 * fps + 0.1 / max(now - prev, 1e-6)
    prev = now
    cv2.putText(view, f"BGR=({b},{g},{r}) HSV=({h},{s},{v})  fps={fps:.0f}", (6, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 1)
    label = f"{shot['distance']}cm {shot['angle']}" if shot["cube"] else "큐브 없음(none)"
    cv2.putText(view, f"[{args.light}] {label}  last: {shot['last']}", (6, frame.shape[0] - 8),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 1)

    canvas = np.hstack([view, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)])
    cv2.imshow(WIN, canvas)

    key = cv2.waitKey(1) & 0xFF
    if key in (ord("q"), 27):
        break
    if key in DISTANCES:
        shot["distance"], shot["cube"] = DISTANCES[key], True
    if key in ANGLES:
        shot["angle"], shot["cube"] = ANGLES[key], True
    if key == ord("n"):
        shot["cube"] = False
    if key == ord("c"):
        raw = latest["frame"].copy()  # 박스·글씨가 그려지지 않은 원본
        meta = {
            "light": args.light,
            "cube_present": shot["cube"],
            "distance_cm": shot["distance"] if shot["cube"] else None,
            "angle": shot["angle"] if shot["cube"] else None,
            "camera_height_mm": args.height_mm,
            "camera_tilt_deg": args.tilt_deg,
            "stamp": latest["stamp"],
            "camera_params": read_camera_params(),
        }
        prefix = sample_prefix(args.light, meta["distance_cm"], shot["angle"])
        path = save_sample(OUT_DIR, raw, meta, prefix)
        shot["last"] = path.name
        print("saved", path, flush=True)
    if key == ord("p"):
        print("red_ranges:")
        for lo, hi in cfg.red_ranges:
            print(f"  - [{lo}, {hi}]")
        print(f"s_min: {cfg.s_min}\nv_min: {cfg.v_min}\nroi_top_ratio: {cfg.roi_top_ratio}", flush=True)
    if key == ord("s"):
        path = OUT_DIR / "_composite" / f"snap_{int(time.time())}.png"
        path.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(path), canvas)
        print("saved", path, flush=True)

node.destroy_node()
rclpy.shutdown()
