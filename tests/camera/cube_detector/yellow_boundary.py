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
    hue_min: int = 15
    hue_max: int = 45
    saturation_min: int = 90
    value_min: int = 90
    min_area_px: int = 8
    morph_kernel: int = 3
    min_range_mm: float = 100.0
    max_range_mm: float = 2500.0
    # Lens position ahead of the wheel axle. camera.yaml keeps lens_x_mm at 0 for the cube pipeline.
    lens_forward_mm: float = 95.0
    line_fit_min_span_mm: float = 120.0
    line_fit_max_rms_mm: float = 15.0
    line_fit_max_range_mm: float = 1200.0
    line_fit_max_extrapolation: float = 3.5


def load_boundary_config(path=None) -> BoundaryConfig:
    with open(path or DEFAULT_BOUNDARY, encoding="utf-8") as source:
        return BoundaryConfig(**yaml.safe_load(source))


def yellow_mask(bgr, cfg: BoundaryConfig):
    """Binary mask of pixels inside the configured yellow HSV range."""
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
    return mask


def _extrapolated_foot(forward_mm, left_mm, cfg: BoundaryConfig):
    """Return the foot of the perpendicular from the axle onto a fitted line, else None.

    The camera sees only part of a line beside the robot, so its nearest visible
    point can be much farther than the line. The fit is refused for short or
    curved edges, which are objects rather than a line, and when the foot lies
    too far outside the visible part compared with that part's length.
    """
    keep = np.isfinite(forward_mm) & (np.hypot(forward_mm, left_mm) <= cfg.line_fit_max_range_mm)
    if int(keep.sum()) < 10:
        return None
    points = np.stack([forward_mm[keep], left_mm[keep]], axis=1).astype(float)
    center = points.mean(axis=0)
    _, _, axes = np.linalg.svd(points - center, full_matrices=False)
    along = (points - center) @ axes[0]
    across = (points - center) @ axes[1]
    span = float(np.ptp(along))
    if span < cfg.line_fit_min_span_mm or float(np.sqrt(np.mean(across ** 2))) > cfg.line_fit_max_rms_mm:
        return None
    foot_along = float(-center @ axes[0])
    outside = max(float(along.min()) - foot_along, foot_along - float(along.max()), 0.0)
    if outside > cfg.line_fit_max_extrapolation * span:
        return None
    foot = center + foot_along * axes[0]
    if foot[0] >= 0.0:
        return foot
    # Mission nodes reject points behind the axle, so report the line beside it.
    if abs(axes[0][0]) < 1e-6:
        return None
    beside = center + (-center[0] / axes[0][0]) * axes[0]
    beside[0] = 0.0
    return beside


def boundary_candidates(bgr, camera, cfg: BoundaryConfig):
    """Return accepted yellow components, nearest first.

    Each item is (distance_mm, forward_m, left_m, u, v). The lowest pixel of
    every image column is projected onto the calibrated floor plane and the one
    nearest the robot is kept: a slanted line reaches its lowest image row at
    the frame edge, which is not its nearest floor point. A straight edge that
    continues out of view is extended, so the point can lie outside the image;
    (u, v) is always the nearest visible pixel.
    Coordinates follow base_link: +x forward and +y left, origin at the axle.
    """
    if bgr is None or bgr.ndim != 3 or bgr.shape[2] != 3:
        return []
    mask = yellow_mask(bgr, cfg)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
    candidates = []
    for label in range(1, count):
        if int(stats[label, cv2.CC_STAT_AREA]) < cfg.min_area_px:
            continue
        x, y, w, h = (int(stats[label, i]) for i in (
            cv2.CC_STAT_LEFT, cv2.CC_STAT_TOP, cv2.CC_STAT_WIDTH, cv2.CC_STAT_HEIGHT))
        # Each column's last matching row is its lowest pixel in the image.
        inside = labels[y:y + h, x:x + w] == label
        us = np.flatnonzero(inside.any(axis=0))
        vs = y + h - 1 - np.argmax(inside[::-1, us], axis=0)
        us = us + x
        forward_mm, left_mm = camera.ground_points_mm(us, vs)
        valid = forward_mm > 0.0
        forward_mm = forward_mm.astype(float) + cfg.lens_forward_mm
        forward_mm[~valid] = np.nan
        distances_mm = np.hypot(forward_mm, left_mm)
        if not np.isfinite(distances_mm).any():
            continue
        nearest = int(np.nanargmin(distances_mm))
        distance_mm = float(distances_mm[nearest])
        if not cfg.min_range_mm <= distance_mm <= cfg.max_range_mm:
            continue
        forward, left = float(forward_mm[nearest]), float(left_mm[nearest])
        foot = _extrapolated_foot(forward_mm, left_mm, cfg)
        if foot is not None and np.hypot(*foot) < distance_mm:
            forward, left = float(foot[0]), float(foot[1])
            distance_mm = float(np.hypot(forward, left))
        candidates.append((distance_mm, forward / 1000.0, left / 1000.0,
                           float(us[nearest]), float(vs[nearest])))
    return sorted(candidates)


def detect_boundary(bgr, camera, cfg: BoundaryConfig) -> Optional[Tuple[float, float]]:
    """Return nearest visible line point as (forward_m, left_m), else None.

    A connected yellow component is required.
    """
    candidates = boundary_candidates(bgr, camera, cfg)
    if not candidates:
        return None
    _, forward_m, left_m, _, _ = candidates[0]
    return forward_m, left_m
