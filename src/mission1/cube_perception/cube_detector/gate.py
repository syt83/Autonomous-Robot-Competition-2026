"""큐브 후보 검증 게이트.

HSV 후보마다 "바닥에 놓인 50 mm 큐브라면 이 자리에서 이 크기여야 한다"를 확인한다.
색 범위를 좁히는 대신 크기·위치로 오검출을 거른다(대회 큐브의 정확한 색을 모르기 때문).
옆이 가려지면 폭과 가로세로비는 무너지지만 높이는 유지되므로 높이를 주 조건으로 쓴다.
"""
import math
from dataclasses import dataclass
from pathlib import Path

import yaml

from .geometry import CUBE_SIZE_MM, CameraModel

DEFAULT_GATE = Path(__file__).resolve().parent.parent / "config" / "gate.yaml"


@dataclass
class GateConfig:
    height_ratio_min: float = 0.6
    height_ratio_max: float = 2.2
    aspect_max: float = 2.5
    max_range_mm: float = 4000.0
    edge_margin_px: int = 2
    gripper_row: int | None = None
    window: int = 5
    confirm: int = 3
    assoc_mm: float = 150.0
    assoc_ratio: float = 0.2
    hold_s: float = 1.5


@dataclass
class Checked:
    """게이트를 거친 후보. accepted가 False면 reason에 탈락 이유가 있다."""
    candidate: object
    accepted: bool
    reason: str = ""
    forward_mm: float | None = None
    left_mm: float | None = None
    height_ratio: float | None = None
    at_edge: bool = False
    in_gripper: bool = False

    @property
    def distance_mm(self):
        return None if self.forward_mm is None else math.hypot(self.forward_mm, self.left_mm)

    @property
    def bearing_rad(self):
        """로봇 정면 기준 방위각. 왼쪽이 +다."""
        return None if self.forward_mm is None else math.atan2(self.left_mm, self.forward_mm)


def load_gate(path=None) -> GateConfig:
    raw = yaml.safe_load(Path(path or DEFAULT_GATE).read_text(encoding="utf-8")) or {}
    return GateConfig(**raw)


def check(candidate, cam: CameraModel, cfg: GateConfig, image_size=(640, 480)) -> Checked:
    """후보 하나를 검사한다. 위치는 밑변 가운데 점으로 계산한다."""
    width, height = image_size
    c = candidate
    m = cfg.edge_margin_px
    at_edge = c.x <= m or c.y <= m or c.x + c.w >= width - m or c.y + c.h >= height - m

    if cfg.gripper_row is not None and c.bottom_v >= cfg.gripper_row:
        return Checked(c, True, "in_gripper", at_edge=at_edge, in_gripper=True)

    point = cam.ground_point_mm(c.center_u, c.bottom_v)
    if point is None:
        return Checked(c, False, "above_horizon", at_edge=at_edge)
    forward, left = point
    # 크기는 렌즈에서 잰 거리로 계산한다(렌즈 위치 보정 전 값).
    lens_dist = math.hypot(forward - cam.lens_x_mm, left - cam.lens_y_mm)
    out = Checked(c, False, "", forward, left, at_edge=at_edge)

    if lens_dist > cfg.max_range_mm:
        out.reason = "too_far"
        return out
    if c.w / c.h > cfg.aspect_max:
        out.reason = "too_wide"
        return out
    expected = cam.fy * CUBE_SIZE_MM / math.hypot(lens_dist, cam.height_mm)
    out.height_ratio = c.h / expected
    # 위아래가 화면 밖으로 잘린 후보는 높이를 믿을 수 없어 높이 검사를 건너뛴다.
    cut_vertically = c.y <= m or c.y + c.h >= height - m
    if not cut_vertically and not (cfg.height_ratio_min <= out.height_ratio <= cfg.height_ratio_max):
        out.reason = "size_mismatch"
        return out
    out.accepted = True
    return out


def check_all(candidates, cam, cfg, image_size=(640, 480)) -> list:
    return [check(c, cam, cfg, image_size) for c in candidates]
