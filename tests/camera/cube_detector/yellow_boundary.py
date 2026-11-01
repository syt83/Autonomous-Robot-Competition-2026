"""Yellow elimination-line detection and ground projection.

This produces only an instantaneous visible-line estimate. The caller must not
interpret a missing detection as a safely distant boundary.
"""
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import yaml


DEFAULT_BOUNDARY = Path(__file__).resolve().parent.parent / "config" / "boundary.yaml"


@dataclass
class BoundaryConfig:
    hue_min: int = 18
    hue_max: int = 40
    saturation_min: int = 90
    value_min: int = 90
    min_area_px: int = 8
    morph_kernel: int = 3
    min_range_mm: float = 100.0
    max_range_mm: float = 2500.0


def load_boundary_config(path=None) -> BoundaryConfig:
    with open(path or DEFAULT_BOUNDARY, encoding="utf-8") as source:
        return BoundaryConfig(**yaml.safe_load(source))


def detect_boundary(bgr, camera, cfg: BoundaryConfig) -> Optional[Tuple[float, float]]:
    """Return nearest visible line point as (forward_m, left_m), else None.

    A connected yellow component is required. Its lowest visible image row is
    projected onto the calibrated floor plane. Coordinates follow base_link:
    +x forward and +y left.
    """
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        return None
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array([cfg.hue_min, cfg.saturation_min, cfg.value_min], dtype=np.uint8),
        np.array([cfg.hue_max, 255, 255], dtype=np.uint8),
    )
    if cfg.morph_kernel > 1:
        size = int(cfg.morph_kernel)
        kernel = np.ones((size, size), dtype=np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    candidates = []
    for label in range(1, count):
        if int(stats[label, cv2.CC_STAT_AREA]) < cfg.min_area_px:
            continue
        ys, xs = np.where(labels == label)
        if len(ys) < cfg.min_area_px:
            continue
        bottom = int(ys.max())
        # Median over the lowest 3-pixel band reduces sensitivity to single-pixel tips.
        band = ys >= bottom - 2
        u = float(np.median(xs[band]))
        v = float(np.median(ys[band]))
        point = camera.ground_point_mm(u, v)
        if point is None:
            continue
        forward_mm, left_mm = point
        distance_mm = float(np.hypot(forward_mm, left_mm))
        if (not np.isfinite(distance_mm) or forward_mm <= 0.0
                or not cfg.min_range_mm <= distance_mm <= cfg.max_range_mm):
            continue
        candidates.append((distance_mm, forward_mm / 1000.0, left_mm / 1000.0))
    if not candidates:
        return None
    _, forward_m, left_m = min(candidates)
    return forward_m, left_m
