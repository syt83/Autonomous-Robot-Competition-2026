import math
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_navigation.mission2_lidar_opponents import (  # noqa: E402
    LidarOpponentConfig,
    LidarOpponentTracker,
)


N = 360
ANGLE_MIN = -math.pi
INC = 2.0 * math.pi / N


def scan_with_circles(circles):
    """Synthetic scan of circular compact objects: (center_x, center_y, radius)."""
    ranges = [math.inf] * N
    for i in range(N):
        angle = ANGLE_MIN + i * INC
        ux, uy = math.cos(angle), math.sin(angle)
        best = math.inf
        for cx, cy, radius in circles:
            projection = cx * ux + cy * uy
            discriminant = projection * projection - (cx * cx + cy * cy - radius * radius)
            if discriminant >= 0.0:
                distance = projection - math.sqrt(discriminant)
                if distance > 0.0:
                    best = min(best, distance)
        ranges[i] = best
    return ranges


def tracker(**overrides):
    values = dict(scan_yaw_deg=0.0, scan_direction=1.0,
                  min_range_m=0.15, adjacent_gap_m=0.09,
                  own_body_front_m=0.15, own_body_rear_m=0.12,
                  own_body_half_width_m=0.12)
    values.update(overrides)
    cfg = LidarOpponentConfig(**values)
    return LidarOpponentTracker(cfg)


def update(detector, t, circles, cube=None):
    return detector.update(scan_with_circles(circles), ANGLE_MIN, INC, 0.1, 4.0,
                           t, (0.0, 0.0, 0.0), cube_xy_world=cube,
                           cube_visible=cube is not None)


def test_detects_compact_robot_like_blob_and_tracks_stable_identity():
    detector = tracker()
    first = update(detector, 0.0, [(1.0, 0.0, 0.18)])
    second = update(detector, 0.1, [(1.08, 0.0, 0.18)])
    assert len(first) == len(second) == 1
    assert first[0].track_id == second[0].track_id
    assert second[0].x_m > first[0].x_m


def test_does_not_classify_static_cube_nearby_as_carried_by_robot():
    detector = tracker()
    outputs = []
    for i in range(5):
        outputs = update(detector, i * 0.1, [(1.0, 0.0, 0.18)], cube=(1.1, 0.0))
    assert len(outputs) == 1
    assert outputs[0].has_cube is None


def test_reports_carrier_only_after_repeated_cube_rival_comotion():
    detector = tracker()
    outputs = []
    for i in range(5):
        x = 1.0 + i * 0.08
        outputs = update(detector, i * 0.1, [(x, 0.0, 0.18)], cube=(x + 0.03, 0.0))
    assert len(outputs) == 1
    assert outputs[0].has_cube is True


def test_long_wall_like_cluster_is_rejected():
    # Flat wall perpendicular to the sensor spans well over the compact robot envelope.
    detector = tracker()
    ranges = []
    for i in range(N):
        angle = ANGLE_MIN + i * INC
        ranges.append(1.0 / math.cos(angle) if abs(angle) < 0.65 else math.inf)
    outputs = detector.update(ranges, ANGLE_MIN, INC, 0.1, 4.0, 0.0,
                              (0.0, 0.0, 0.0))
    assert outputs == ()


def test_self_body_echo_is_rejected():
    detector = tracker()
    outputs = update(detector, 0.0, [(0.10, 0.0, 0.07)])
    assert outputs == ()


def test_stale_tracks_expire():
    detector = tracker(track_timeout_s=0.3)
    assert update(detector, 0.0, [(1.0, 0.0, 0.18)])
    assert update(detector, 0.4, []) == ()


def test_rejects_non_monotonic_scan_time():
    detector = tracker()
    update(detector, 1.0, [])
    with pytest.raises(ValueError, match="strictly increasing"):
        update(detector, 0.9, [])
