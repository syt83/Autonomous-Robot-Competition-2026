"""Experimental low-compute opponent detection from the existing 2D LiDAR.

This is a heuristic blob detector, not a learned or certified robot detector.
It only emits compact clusters with stable local IDs; long wall-like returns and
our approximate chassis footprint are rejected. Cube-carrier evidence is only
reported when repeated camera cube observations stay close to a tracked blob.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

import numpy as np

from robot_navigation.mission2_bt_experiment import OpponentMeasurement


@dataclass
class LidarOpponentConfig:
    scan_yaw_deg: float = 180.0
    scan_direction: float = -1.0
    self_filter_range_m: float = 0.12
    min_range_m: float = 0.22
    max_range_m: float = 2.5
    adjacent_gap_m: float = 0.11
    max_beam_gap: int = 2
    min_cluster_points: int = 3
    max_cluster_points: int = 80
    min_extent_m: float = 0.08
    max_extent_m: float = 0.62
    max_diameter_m: float = 0.68
    wall_line_ratio: float = 0.035
    own_body_front_m: float = 0.18
    own_body_rear_m: float = 0.12
    own_body_half_width_m: float = 0.13
    association_gate_m: float = 0.45
    track_timeout_s: float = 0.55
    detector_confidence: float = 0.80
    cube_association_m: float = 0.34
    cube_confirmations: int = 3
    cube_min_motion_m: float = 0.035
    cube_co_motion_error_m: float = 0.12


@dataclass
class _Track:
    track_id: str
    x_m: float
    y_m: float
    vx_mps: float
    vy_mps: float
    last_seen_s: float
    cube_streak: int = 0
    has_cube: Optional[bool] = None
    prior_x_m: Optional[float] = None
    prior_y_m: Optional[float] = None


class LidarOpponentTracker:
    """Segment compact 2D scan blobs and associate detections in odom coordinates."""

    def __init__(self, cfg: Optional[LidarOpponentConfig] = None):
        self.cfg = cfg or LidarOpponentConfig()
        self._tracks: dict[str, _Track] = {}
        self._next_id = 1
        self._last_scan_s: Optional[float] = None
        self._last_cube_world: Optional[Tuple[float, float]] = None
        self._last_cube_s: Optional[float] = None

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 1
        self._last_scan_s = None
        self._last_cube_world = None
        self._last_cube_s = None

    def update(self, ranges: Sequence[float], angle_min: float, angle_increment: float,
               range_min: float, range_max: float, now_s: float,
               robot_pose_world: Tuple[float, float, float],
               cube_xy_world: Optional[Tuple[float, float]] = None,
               cube_visible: bool = False) -> Tuple[OpponentMeasurement, ...]:
        if not math.isfinite(now_s) or (self._last_scan_s is not None and now_s <= self._last_scan_s):
            raise ValueError("scan timestamp must be finite and strictly increasing")
        if len(robot_pose_world) != 3 or not all(math.isfinite(v) for v in robot_pose_world):
            raise ValueError("robot pose must be finite (x, y, yaw)")
        self._last_scan_s = now_s
        clusters = self._clusters(ranges, angle_min, angle_increment, range_min, range_max)
        world_centers = [self._to_world(center, robot_pose_world) for center in clusters]
        self._expire(now_s)
        assignments = self._associate(world_centers, now_s)
        cube_delta = None
        if cube_visible and cube_xy_world is not None:
            if self._last_cube_world is not None and self._last_cube_s is not None:
                cube_delta = (cube_xy_world[0] - self._last_cube_world[0],
                              cube_xy_world[1] - self._last_cube_world[1])
            self._last_cube_world, self._last_cube_s = cube_xy_world, now_s
        else:
            self._last_cube_world, self._last_cube_s = None, None
        measurements = []
        for center, track in zip(world_centers, assignments):
            has_cube = None
            cube_confidence = 0.0
            if cube_visible and cube_xy_world is not None:
                distance = math.dist(center, cube_xy_world)
                co_motion = False
                if (cube_delta is not None and track.prior_x_m is not None
                        and track.prior_y_m is not None):
                    opponent_delta = (center[0] - track.prior_x_m,
                                      center[1] - track.prior_y_m)
                    cube_motion = math.hypot(*cube_delta)
                    co_motion = (cube_motion >= self.cfg.cube_min_motion_m
                                 and math.dist(cube_delta, opponent_delta)
                                 <= self.cfg.cube_co_motion_error_m)
                if distance <= self.cfg.cube_association_m and co_motion:
                    track.cube_streak += 1
                    if track.cube_streak >= self.cfg.cube_confirmations:
                        track.has_cube = True
                        has_cube = True
                        cube_confidence = min(0.99, self.cfg.detector_confidence)
                else:
                    track.cube_streak = 0
                    # Lack of co-motion/visibility is not proof of no possession.
                    if distance > self.cfg.cube_association_m:
                        track.has_cube = None
            else:
                track.cube_streak = 0
            track.prior_x_m, track.prior_y_m = center
            measurements.append(OpponentMeasurement(
                track_id=track.track_id,
                x_m=center[0],
                y_m=center[1],
                confidence=self.cfg.detector_confidence,
                has_cube=has_cube,
                has_cube_confidence=cube_confidence,
            ))
        return tuple(measurements)

    def _clusters(self, ranges, angle_min, angle_increment, range_min, range_max):
        c = self.cfg
        points = []
        for i, raw in enumerate(ranges):
            r = float(raw)
            if not math.isfinite(r) or r < max(float(range_min), c.min_range_m, c.self_filter_range_m) \
                    or r > min(float(range_max), c.max_range_m):
                points.append(None)
                continue
            angle = math.radians(c.scan_yaw_deg) + c.scan_direction * (
                float(angle_min) + i * float(angle_increment)
            )
            angle = math.atan2(math.sin(angle), math.cos(angle))
            points.append((r * math.cos(angle), r * math.sin(angle), i))

        groups = []
        current = []
        for point in points:
            if point is None:
                if current:
                    groups.append(current)
                    current = []
                continue
            if current:
                prev = current[-1]
                beam_gap = point[2] - prev[2]
                if beam_gap > c.max_beam_gap or math.hypot(point[0] - prev[0], point[1] - prev[1]) > c.adjacent_gap_m:
                    groups.append(current)
                    current = []
            current.append(point)
        if current:
            groups.append(current)
        # Join the angular wrap-around segment if first/last beams meet in space.
        if len(groups) > 1 and points and points[0] is not None and points[-1] is not None:
            first, last = groups[0], groups[-1]
            if (first[0][2] <= c.max_beam_gap and len(ranges) - last[-1][2] <= c.max_beam_gap
                    and math.hypot(first[0][0] - last[-1][0], first[0][1] - last[-1][1]) <= c.adjacent_gap_m):
                groups[0] = last + first
                groups.pop()

        centers = []
        for group in groups:
            if not c.min_cluster_points <= len(group) <= c.max_cluster_points:
                continue
            xy = np.asarray([(p[0], p[1]) for p in group], dtype=float)
            lo, hi = xy.min(axis=0), xy.max(axis=0)
            extent = hi - lo
            diameter = float(np.linalg.norm(extent))
            if (float(extent.min()) < c.min_extent_m
                    or float(extent.max()) > c.max_extent_m
                    or diameter > c.max_diameter_m):
                continue
            centered = xy - xy.mean(axis=0)
            eigenvalues = np.linalg.eigvalsh(centered.T @ centered / max(1, len(xy)))
            if eigenvalues[-1] <= 1e-8 or eigenvalues[0] / eigenvalues[-1] < c.wall_line_ratio:
                continue
            center = xy.mean(axis=0)
            if (-c.own_body_rear_m <= center[0] <= c.own_body_front_m
                    and abs(center[1]) <= c.own_body_half_width_m):
                continue
            centers.append((float(center[0]), float(center[1])))
        return centers

    @staticmethod
    def _to_world(point, pose):
        x, y, yaw = pose
        return (x + math.cos(yaw) * point[0] - math.sin(yaw) * point[1],
                y + math.sin(yaw) * point[0] + math.cos(yaw) * point[1])

    def _expire(self, now_s):
        for track_id, track in tuple(self._tracks.items()):
            if now_s - track.last_seen_s > self.cfg.track_timeout_s:
                del self._tracks[track_id]

    def _associate(self, centers, now_s):
        available = set(self._tracks)
        assignments = []
        for center in centers:
            best_id, best_dist = None, self.cfg.association_gate_m
            for track_id in available:
                track = self._tracks[track_id]
                dt = max(0.0, now_s - track.last_seen_s)
                predicted = (track.x_m + track.vx_mps * dt, track.y_m + track.vy_mps * dt)
                distance = math.dist(center, predicted)
                if distance < best_dist:
                    best_id, best_dist = track_id, distance
            if best_id is None:
                track_id = f"lidar-{self._next_id}"
                self._next_id += 1
                track = _Track(track_id, center[0], center[1], 0.0, 0.0, now_s,
                               prior_x_m=center[0], prior_y_m=center[1])
                self._tracks[track_id] = track
            else:
                track_id = best_id
                track = self._tracks[track_id]
                available.remove(track_id)
                dt = max(1e-3, now_s - track.last_seen_s)
                vx = (center[0] - track.x_m) / dt
                vy = (center[1] - track.y_m) / dt
                alpha = 0.55
                track.vx_mps = alpha * vx + (1.0 - alpha) * track.vx_mps
                track.vy_mps = alpha * vy + (1.0 - alpha) * track.vy_mps
                track.x_m, track.y_m = center
                track.last_seen_s = now_s
            assignments.append(track)
        return assignments
