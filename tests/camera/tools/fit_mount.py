"""정확한 거리 사진으로 카메라 장착 값(유효 렌즈 높이, 아래 기울기)을 맞춘다 (노트북 전용).

실행 예:
  python3 tests/camera/tools/fit_mount.py ~/camera_dataset/2026-10-26 --prefix dist_graysheet_tape \\
      --check dist_rot45_graysheet_tape

사진은 줄자로 렌즈 바로 아래 바닥부터 잰 거리에 큐브 앞면을 맞춰 찍은 것이어야 한다(distance_cm 라벨).
내부 파라미터는 config/camera.yaml을 쓰고, 큐브 검출은 config/hsv.yaml을 쓴다.
결과는 출력만 하고 config/camera.yaml은 직접 고친다. --check는 맞출 때 쓰지 않은 사진으로 검증한다.
"""
import argparse
import dataclasses
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from cube_detector import detect, load_config  # noqa: E402
from cube_detector.geometry import load_camera  # noqa: E402

parser = argparse.ArgumentParser()
parser.add_argument("dir", help="사진 폴더")
parser.add_argument("--prefix", required=True, help="맞출 때 쓸 사진 이름 앞부분")
parser.add_argument("--check", help="검증에 쓸 사진 이름 앞부분")
args = parser.parse_args()

cam = load_camera()
cfg = load_config()


def bottom_points(prefix):
    """(라벨 거리 mm, 큐브 밑변 가운데 u, v) 목록"""
    out = []
    for js in sorted(Path(args.dir).expanduser().glob(f"{prefix}_*.json")):
        meta = json.loads(js.read_text(encoding="utf-8"))
        if not meta.get("cube_present"):
            continue
        found = detect(cv2.imread(str(js.with_suffix(".png"))), cfg)
        if not found:
            print("미검출", js.stem)
            continue
        c = found[0]
        out.append((meta["distance_cm"] * 10.0, c.x + c.w / 2.0, float(c.bottom_v)))
    return out


def forward_mm(model, samples):
    return np.array([model.ground_point_mm(u, v)[0] - model.lens_x_mm for _, u, v in samples])


fit = bottom_points(args.prefix)
if len(fit) < 4:
    raise SystemExit("거리 사진이 4장 이상 필요하다")
labels = np.array([d for d, _, _ in fit])


def residual(p):
    model = dataclasses.replace(cam, height_mm=p[0], tilt_deg=p[1])
    # 수평선 위로 나가면 큰 오차로 처리한다
    try:
        return (forward_mm(model, fit) - labels) / labels
    except TypeError:
        return np.full(len(fit), 10.0)


res = least_squares(residual, [cam.height_mm, cam.tilt_deg])
best = dataclasses.replace(cam, height_mm=float(res.x[0]), tilt_deg=float(res.x[1]))
print(f"height_mm: {best.height_mm:.1f}\ntilt_deg: {best.tilt_deg:.2f}")


def report(name, samples):
    est = forward_mm(best, samples)
    for (d, _, _), e in zip(samples, est):
        print(f"  {name} 실제 {d / 10:5.0f} cm → 추정 {e / 10:6.1f} cm ({(e - d) / d * 100:+.1f}%)")


report("맞춤", fit)
if args.check:
    report("검증", bottom_points(args.check))
