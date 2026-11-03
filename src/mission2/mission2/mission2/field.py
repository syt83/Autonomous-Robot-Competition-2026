"""LiDAR view of the Mission 2 arena: elimination boundary and non-wall objects.

The arena is a known square with walls, and the elimination line runs one cell
inside them. Long straight returns that fit that square give the distance to the
line without using colour or wheel odometry, so being pushed does not corrupt it.
A robot is too short to pass as a wall and a row of robots leaves wall returns
behind it, which fail the square check. Without a confirmed square the boundary
is reported invalid: an unseen wall never means the line is far away.
"""
from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class FieldConfig:
    arena_size_m: float = 3.6
    boundary_inset_m: float = 0.4
    axle_ahead_of_lidar_m: float = 0.033
    min_wall_length_m: float = 0.8
    wall_bin_m: float = 0.02
    wall_band_m: float = 0.04
    wall_max_gap_m: float = 0.25
    size_tolerance_m: float = 0.12
    outside_max_fraction: float = 0.05
    wall_clear_m: float = 0.08
    cluster_gap_m: float = 0.1
    min_cluster_points: int = 3


@dataclass(frozen=True)
class FieldEstimate:
    valid: bool
    boundary_distance_m: Optional[float] = None
    boundary_bearing_rad: Optional[float] = None
    # Nearest point of each object as (range_m, bearing_rad) from the LiDAR centre.
    threats: Tuple[Tuple[float, float], ...] = ()
    # (normal_angle_rad, distance_from_lidar_m) for the four walls when valid.
    walls: Tuple[Tuple[float, float], ...] = ()
    # (distance_m, bearing_rad) from the axle to all four lines; corners need more than the nearest.
    boundary_lines: Tuple[Tuple[float, float], ...] = ()
    # Centre of the visible points of each object as (forward_m, left_m) from the LiDAR centre,
    # in the same order as threats. Steadier than the nearest point for tracking (tracker.py).
    threat_centers: Tuple[Tuple[float, float], ...] = ()


def _wall_angle(points: np.ndarray, bin_m: float) -> float:
    """Return the rotation in [0, 90) deg that lines the walls up with the axes."""
    def sharpness(angle):
        c, s = math.cos(angle), math.sin(angle)
        score = 0.0
        for coord in (points[:, 0] * c + points[:, 1] * s, -points[:, 0] * s + points[:, 1] * c):
            counts = np.bincount(np.floor((coord - coord.min()) / bin_m).astype(int))
            score += float((counts.astype(float) ** 2).sum())
        return score

    coarse = max((math.radians(d) for d in range(0, 90, 3)), key=sharpness)
    return max((coarse + math.radians(d) for d in np.arange(-3.0, 3.01, 0.5)), key=sharpness)


def _longest_run(values: np.ndarray, max_gap: float) -> float:
    ordered = np.sort(values)
    breaks = np.flatnonzero(np.diff(ordered) > max_gap)
    starts = np.concatenate(([0], breaks + 1))
    ends = np.concatenate((breaks, [len(ordered) - 1]))
    return float((ordered[ends] - ordered[starts]).max())


def _wall_offsets(coord: np.ndarray, along: np.ndarray, cfg: FieldConfig) -> List[float]:
    low = math.floor(coord.min() / cfg.wall_bin_m)
    counts = np.bincount(np.floor(coord / cfg.wall_bin_m).astype(int) - low)
    offsets: List[float] = []
    for index in np.argsort(counts)[::-1][:10]:
        if counts[index] < 5:
            break
        center = (index + low + 0.5) * cfg.wall_bin_m
        band = np.abs(coord - center) < cfg.wall_band_m
        offset = float(np.median(coord[band]))
        if (_longest_run(along[band], cfg.wall_max_gap_m) >= cfg.min_wall_length_m
                and all(abs(offset - other) > cfg.wall_band_m for other in offsets)):
            offsets.append(offset)
    return offsets


def _axis_span(offsets: Sequence[float], coord: np.ndarray, cfg: FieldConfig):
    """Pick the (low, high) wall pair of one axis that encloses the robot and the points."""
    spans = []
    for offset in offsets:
        spans.append((offset - cfg.arena_size_m, offset) if offset > 0.0
                     else (offset, offset + cfg.arena_size_m))
    best = None
    for low, high in spans:
        if not low < 0.0 < high:
            continue
        outside = float(np.mean((coord < low - cfg.size_tolerance_m)
                                | (coord > high + cfg.size_tolerance_m)))
        if outside > cfg.outside_max_fraction:
            continue
        # Prefer the span whose two ends are both backed by a detected wall.
        support = sum(any(abs(end - o) <= cfg.size_tolerance_m for o in offsets) for end in (low, high))
        if best is None or (support, -outside) > (best[0], -best[1]):
            best = (support, outside, low, high)
    return None if best is None else (best[2], best[3])


def _clusters(points: np.ndarray, cfg: FieldConfig):
    """Return (nearest points as (range, bearing), centres as (x, y)) of each object, nearest first."""
    if len(points) == 0:
        return (), ()
    angles = np.arctan2(points[:, 1], points[:, 0])
    ordered = points[np.argsort(angles)]
    gaps = np.hypot(*(ordered - np.roll(ordered, 1, axis=0)).T) > cfg.cluster_gap_m
    breaks = np.flatnonzero(gaps)
    if len(breaks) == 0:
        groups = [ordered]
    else:
        # Start at a real break so a cluster across +-180 deg is not split.
        ordered = np.roll(ordered, -int(breaks[0]), axis=0)
        groups = np.split(ordered, breaks[1:] - breaks[0])
    out = []
    for group in groups:
        if len(group) < cfg.min_cluster_points:
            continue
        ranges = np.hypot(group[:, 0], group[:, 1])
        nearest = group[int(np.argmin(ranges))]
        centre = group.mean(axis=0)
        out.append(((float(ranges.min()), math.atan2(float(nearest[1]), float(nearest[0]))),
                    (float(centre[0]), float(centre[1]))))
    out.sort()
    return tuple(o[0] for o in out), tuple(o[1] for o in out)


def estimate_field(points_xy, cfg: Optional[FieldConfig] = None) -> FieldEstimate:
    """Estimate the boundary and non-wall objects from robot-frame LiDAR points."""
    cfg = cfg or FieldConfig()
    points = np.asarray(points_xy, dtype=float).reshape(-1, 2)
    if len(points) < 30:
        threats, centers = _clusters(points, cfg)
        return FieldEstimate(False, threats=threats, threat_centers=centers)
    angle = _wall_angle(points, cfg.wall_bin_m)
    c, s = math.cos(angle), math.sin(angle)
    u = points[:, 0] * c + points[:, 1] * s
    v = -points[:, 0] * s + points[:, 1] * c
    span_u = _axis_span(_wall_offsets(u, v, cfg), u, cfg)
    span_v = _axis_span(_wall_offsets(v, u, cfg), v, cfg)
    if span_u is None or span_v is None:
        threats, centers = _clusters(points, cfg)
        return FieldEstimate(False, threats=threats, threat_centers=centers)

    walls = ((angle, span_u[1]), (angle + math.pi, -span_u[0]),
             (angle + math.pi / 2.0, span_v[1]), (angle - math.pi / 2.0, -span_v[0]))
    lines = []
    for normal, wall_distance in walls:
        # The controller works from the wheel axle, which sits ahead of the LiDAR.
        from_axle = wall_distance - cfg.axle_ahead_of_lidar_m * math.cos(normal)
        lines.append((max(0.0, from_axle - cfg.boundary_inset_m),
                      math.atan2(math.sin(normal), math.cos(normal))))
    distance, bearing = min(lines)
    inside = ((u > span_u[0] + cfg.wall_clear_m) & (u < span_u[1] - cfg.wall_clear_m)
              & (v > span_v[0] + cfg.wall_clear_m) & (v < span_v[1] - cfg.wall_clear_m))
    threats, centers = _clusters(points[inside], cfg)
    return FieldEstimate(True, distance, bearing, threats, walls, tuple(lines), centers)
