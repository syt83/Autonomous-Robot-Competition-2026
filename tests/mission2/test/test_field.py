import math

import numpy as np
import pytest

from avoid_sim import raycast, scan_to_points, true_line_distance
from mission2.field import estimate_field


def view(x, y, yaw=0.0, opponents=(), seed=None):
    rng = None if seed is None else np.random.default_rng(seed)
    return estimate_field(scan_to_points(raycast(x, y, yaw, opponents, rng)))


@pytest.mark.parametrize('yaw_deg', [0.0, 17.0, 45.0, 73.0, 180.0])
def test_empty_arena_gives_distance_and_direction_to_nearest_line(yaw_deg):
    yaw = math.radians(yaw_deg)
    # 라이다가 (0.8, 1.8)이면 가장 가까운 왼쪽 선까지 0.4 m. 바퀴 축 보정은 0.033 m 이내다.
    estimate = view(0.8, 1.8, yaw, seed=1)
    assert estimate.valid
    assert estimate.threats == ()
    assert estimate.boundary_distance_m == pytest.approx(0.4, abs=0.05)
    world = yaw + estimate.boundary_bearing_rad
    assert math.cos(world) == pytest.approx(-1.0, abs=0.02)


def test_robot_past_the_line_reports_zero_distance():
    estimate = view(0.3, 1.8)
    assert estimate.valid
    assert estimate.boundary_distance_m == 0.0


def test_opponents_become_threats_with_range_and_bearing_not_walls():
    estimate = view(1.8, 1.8, 0.0, [(2.3, 1.8), (1.8, 2.8)], seed=2)
    assert estimate.valid
    assert len(estimate.threats) == 2
    near_range, near_bearing = estimate.threats[0]
    assert near_range == pytest.approx(0.35, abs=0.03)
    assert abs(near_bearing) < 0.2


def test_row_of_robots_in_front_of_wall_does_not_move_the_line():
    row = [(1.25, 0.75), (1.55, 0.75), (1.85, 0.75), (2.15, 0.75)]
    estimate = view(1.8, 1.5, 0.0, row, seed=3)
    assert estimate.valid
    assert estimate.boundary_distance_m == pytest.approx(true_line_distance(1.8, 1.5), abs=0.06)


def test_nearest_wall_hidden_by_robots_is_recovered_from_the_opposite_wall():
    blockers = [(0.45, 1.5), (0.45, 1.8), (0.45, 2.1)]
    estimate = view(0.75, 1.8, 0.0, blockers, seed=4)
    assert estimate.valid
    assert estimate.boundary_distance_m == pytest.approx(0.35, abs=0.06)


def test_too_few_points_is_invalid_not_far():
    estimate = estimate_field(np.array([[1.0, 0.0], [1.0, 0.01]]))
    assert not estimate.valid
    assert estimate.boundary_distance_m is None


def test_unrecognizable_scan_is_invalid():
    angles = np.linspace(-math.pi, math.pi, 300)
    estimate = estimate_field(np.stack((np.cos(angles), np.sin(angles)), axis=1))
    assert not estimate.valid
