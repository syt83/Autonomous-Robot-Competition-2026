"""큐브 거리 추정. 바닥 기하를 주 방법으로 쓴다.

2026-10-26 정확한 거리 사진에서 캘리브레이션 값과 왜곡 보정을 넣은 바닥 기하는 250 cm까지 오차 약 3% 이내였다.
큐브 폭은 실제보다 넓게 잡히고(약 53~58 mm) 큐브 방향에 따라 25~35% 달라져서 거리 계산에 쓰지 않는다.
"""
import math
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

CUBE_SIZE_MM = 50.0
DEFAULT_CAMERA = Path(__file__).resolve().parent.parent / "config" / "camera.yaml"


@dataclass
class CameraModel:
    fx: float
    fy: float
    cx: float
    cy: float
    dist: list = field(default_factory=lambda: [0.0] * 5)
    height_mm: float = 100.0
    tilt_deg: float = 0.0
    lens_x_mm: float = 0.0
    lens_y_mm: float = 0.0
    # 카메라가 위에서 볼 때 돌아간 각도(도). 왼쪽으로 돌면 +다.
    yaw_deg: float = 0.0

    def undistort(self, u, v):
        """왜곡된 픽셀 (u, v)를 왜곡 없는 픽셀 좌표로 바꾼다."""
        k = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]], float)
        pt = np.array([[[u, v]]], np.float32)
        out = cv2.undistortPoints(pt, k, np.array(self.dist, float), P=k)
        return float(out[0, 0, 0]), float(out[0, 0, 1])

    def ground_point_mm(self, u, v):
        """바닥에 놓인 점의 픽셀 (u, v)를 로봇 기준 (전방, 좌측) mm로 바꾼다.

        큐브 밑변 가운데 점을 넣는다. 점이 수평선 위에 있으면 바닥 점이 아니므로 None을 돌려준다.
        """
        uu, vv = self.undistort(u, v)
        xn = (uu - self.cx) / self.fx
        yn = (vv - self.cy) / self.fy
        t = math.radians(self.tilt_deg)
        down = math.sin(t) + yn * math.cos(t)
        if down <= 0:
            return None
        s = self.height_mm / down
        forward = s * (math.cos(t) - yn * math.sin(t))
        left = -s * xn
        yaw = math.radians(self.yaw_deg)
        forward, left = (forward * math.cos(yaw) - left * math.sin(yaw),
                         forward * math.sin(yaw) + left * math.cos(yaw))
        return forward + self.lens_x_mm, left + self.lens_y_mm

    def ground_points_mm(self, us, vs):
        """여러 픽셀을 한 번에 바닥 좌표로 바꾼다. (전방, 좌측) 배열을 mm로 돌려준다.

        ground_point_mm과 같은 계산이다. 수평선 위의 점은 nan이다.
        """
        k = np.array([[self.fx, 0, self.cx], [0, self.fy, self.cy], [0, 0, 1]], float)
        pts = np.stack([us, vs], axis=-1).astype(np.float32).reshape(-1, 1, 2)
        out = cv2.undistortPoints(pts, k, np.array(self.dist, float), P=k).reshape(-1, 2)
        xn = (out[:, 0] - self.cx) / self.fx
        yn = (out[:, 1] - self.cy) / self.fy
        t = math.radians(self.tilt_deg)
        down = math.sin(t) + yn * math.cos(t)
        s = np.where(down > 0, self.height_mm / np.where(down > 0, down, 1.0), np.nan)
        forward = s * (math.cos(t) - yn * math.sin(t))
        left = -s * xn
        yaw = math.radians(self.yaw_deg)
        return (forward * math.cos(yaw) - left * math.sin(yaw) + self.lens_x_mm,
                forward * math.sin(yaw) + left * math.cos(yaw) + self.lens_y_mm)


def load_camera(path=None) -> CameraModel:
    with open(path or DEFAULT_CAMERA, encoding="utf-8") as f:
        raw = yaml.safe_load(f)
    return CameraModel(**raw)


def ground_distance_mm(v, height_mm, tilt_deg, fy, cy):
    """큐브 밑변 행 v로 렌즈에서 바닥 접점까지 수평 거리(mm)를 구한다. 왜곡 보정은 하지 않는다.

    tilt_deg는 아래로 숙인 각도(도)다. 밑변이 수평선 위에 있으면 바닥 물체가 아니므로 None을 돌려준다.
    """
    angle = math.radians(tilt_deg) + math.atan((v - cy) / fy)
    if angle <= 0:
        return None
    return height_mm / math.tan(angle)


def width_distance_mm(width_px, fx, size_mm=CUBE_SIZE_MM):
    """큐브의 화면 폭(px)으로 거리(mm)를 구한다. 비스듬히 보이면 폭이 넓어져 거리가 짧게 나온다."""
    if width_px <= 0:
        return None
    return fx * size_mm / width_px


def tilt_from_sample_deg(v, distance_mm, height_mm, fy, cy):
    """거리를 아는 큐브의 밑변 행으로 카메라의 아래 기울기(도)를 역산한다."""
    return math.degrees(math.atan(height_mm / distance_mm)) - math.degrees(math.atan((v - cy) / fy))
