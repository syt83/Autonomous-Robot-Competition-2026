"""빨간 큐브 HSV 검출 코어.

영상(BGR) 한 장을 받아 큐브 후보 목록을 돌려준다. ROS와 카메라에 의존하지 않으므로
노트북에서 합성 이미지로 단위 시험할 수 있다. 현장 조정값은 코드에 두지 않고 YAML로 읽는다.
"""
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
import yaml

DEFAULT_CONFIG = Path(__file__).resolve().parent.parent / "config" / "hsv.yaml"


@dataclass
class HsvConfig:
    # 빨강은 H가 0 근처와 179 근처로 갈라지므로 구간을 여러 개 둔다. OpenCV H 범위는 0~179.
    red_ranges: list = field(default_factory=lambda: [(0, 10), (170, 179)])
    s_min: int = 120
    v_min: int = 70
    # 영상 위쪽 비율만큼은 처리하지 않는다 (0.0이면 전체 사용).
    roi_top_ratio: float = 0.0
    morph_kernel: int = 5
    min_area: int = 150


@dataclass
class Candidate:
    x: int
    y: int
    w: int
    h: int
    area: float

    @property
    def bottom_v(self) -> int:
        """밑변 행. 바닥 기하 거리 추정에 쓰는 점의 세로 좌표."""
        return self.y + self.h

    @property
    def center_u(self) -> float:
        """가로 중심 열. 방위각 계산에 쓴다."""
        return self.x + self.w / 2.0


def load_config(path=None) -> HsvConfig:
    """YAML에서 설정을 읽는다. 없는 항목은 기본값을 쓴다."""
    data = yaml.safe_load(Path(path or DEFAULT_CONFIG).read_text(encoding="utf-8")) or {}
    cfg = HsvConfig()
    if "red_ranges" in data:
        cfg.red_ranges = [tuple(r) for r in data["red_ranges"]]
    for key in ("s_min", "v_min", "roi_top_ratio", "morph_kernel", "min_area"):
        if key in data:
            setattr(cfg, key, type(getattr(cfg, key))(data[key]))
    return cfg


def red_mask(bgr: np.ndarray, cfg: HsvConfig) -> np.ndarray:
    """빨강 마스크(255/0)를 원본과 같은 크기로 돌려준다. ROI 밖은 0이다."""
    height = bgr.shape[0]
    top = int(height * cfg.roi_top_ratio)
    mask = np.zeros(bgr.shape[:2], np.uint8)
    hsv = cv2.cvtColor(bgr[top:], cv2.COLOR_BGR2HSV)
    part = np.zeros(hsv.shape[:2], np.uint8)
    for h_lo, h_hi in cfg.red_ranges:
        part |= cv2.inRange(hsv, (h_lo, cfg.s_min, cfg.v_min), (h_hi, 255, 255))
    if cfg.morph_kernel > 1:
        kernel = np.ones((cfg.morph_kernel, cfg.morph_kernel), np.uint8)
        part = cv2.morphologyEx(part, cv2.MORPH_OPEN, kernel)   # 작은 점 제거
        part = cv2.morphologyEx(part, cv2.MORPH_CLOSE, kernel)  # 구멍 메우기
    mask[top:] = part
    return mask


def detect(bgr: np.ndarray, cfg: HsvConfig) -> list:
    """큐브 후보를 면적이 큰 순서로 돌려준다. 좌표는 원본 영상 기준이다."""
    mask = red_mask(bgr, cfg)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = []
    for contour in contours:
        area = cv2.contourArea(contour)
        if area < cfg.min_area:
            continue
        x, y, w, h = cv2.boundingRect(contour)
        found.append(Candidate(x, y, w, h, area))
    return sorted(found, key=lambda c: c.area, reverse=True)
