from dataclasses import replace

import cv2
import numpy as np

from cube_detector.geometry import load_camera
from cube_detector.yellow_boundary import (
    BoundaryConfig, _extrapolated_foot, boundary_candidates, detect_boundary)


def test_detects_yellow_line_and_projects_to_robot_ground_coordinates():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(image, (280, 420), (360, 435), (0, 255, 255), -1)

    point = detect_boundary(image, load_camera(), BoundaryConfig())

    assert point is not None
    forward, left = point
    assert forward > 0.0
    assert abs(left) < 0.2


def test_returns_nearest_visible_yellow_component():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(image, (290, 290), (350, 300), (0, 255, 255), -1)
    cv2.rectangle(image, (280, 420), (360, 435), (0, 255, 255), -1)

    point = detect_boundary(image, load_camera(), BoundaryConfig())

    assert point is not None
    assert np.hypot(*point) < 0.5


def test_no_yellow_component_is_unknown_not_a_far_boundary():
    image = np.full((480, 640, 3), 127, dtype=np.uint8)

    assert detect_boundary(image, load_camera(), BoundaryConfig()) is None


def test_tiny_yellow_noise_is_rejected():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    image[430, 320] = (0, 255, 255)

    assert detect_boundary(image, load_camera(), BoundaryConfig(min_area_px=8)) is None


def test_candidates_are_sorted_nearest_first_and_match_detection():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.rectangle(image, (290, 290), (350, 300), (0, 255, 255), -1)
    cv2.rectangle(image, (280, 420), (360, 435), (0, 255, 255), -1)
    cam = load_camera()
    cfg = BoundaryConfig()

    candidates = boundary_candidates(image, cam, cfg)

    assert len(candidates) == 2
    assert candidates[0][0] < candidates[1][0]
    assert candidates[0][1:3] == detect_boundary(image, cam, cfg)


def test_slanted_line_uses_nearest_floor_point_not_lowest_image_row():
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    cv2.line(image, (0, 238), (639, 214), (0, 255, 255), 12)
    cam = load_camera()

    distance_mm, forward, left, u, v = boundary_candidates(image, cam, BoundaryConfig())[0]

    assert abs(np.degrees(np.arctan2(left, forward))) < 15.0
    # 화면 왼쪽 끝의 가장 낮은 점보다 가까워야 한다.
    edge_forward, edge_left = cam.ground_point_mm(0.0, 243.0)
    assert distance_mm < np.hypot(edge_forward + BoundaryConfig().lens_forward_mm, edge_left)


def test_batch_ground_projection_matches_single_point():
    cam = load_camera()
    us, vs = np.array([35, 320, 600]), np.array([238, 229, 400])
    forward, left = cam.ground_points_mm(us, vs)
    for i in range(3):
        expected = cam.ground_point_mm(float(us[i]), float(vs[i]))
        assert np.allclose((forward[i], left[i]), expected, atol=0.01)
    # 기울기가 0이면 화면 위쪽은 수평선 위다.
    level = replace(cam, tilt_deg=0.0)
    assert level.ground_point_mm(320.0, 0.0) is None
    assert np.isnan(level.ground_points_mm(np.array([320]), np.array([0]))[0][0])


def test_straight_line_beside_robot_is_extended_to_its_true_distance():
    forward = np.linspace(300.0, 800.0, 60)
    left = np.full(60, 180.0)

    foot = _extrapolated_foot(forward, left, BoundaryConfig())

    assert foot is not None
    assert np.allclose(foot, (0.0, 180.0), atol=1.0)


def test_short_or_curved_edges_are_not_extended():
    cfg = BoundaryConfig()
    forward = np.linspace(300.0, 400.0, 30)
    assert _extrapolated_foot(forward, np.full(30, 180.0), cfg) is None

    forward = np.linspace(300.0, 800.0, 60)
    bulge = 180.0 + 60.0 * np.sin(np.linspace(0.0, np.pi, 60))
    assert _extrapolated_foot(forward, bulge, cfg) is None


def test_foot_too_far_outside_visible_part_is_refused():
    forward = np.linspace(1000.0, 1150.0, 40)

    assert _extrapolated_foot(forward, np.full(40, 180.0), BoundaryConfig(line_fit_max_extrapolation=3.5)) is None


def test_extended_point_is_never_behind_the_axle():
    forward = np.linspace(300.0, 800.0, 60)
    left = 180.0 + 0.2 * forward

    foot = _extrapolated_foot(forward, left, BoundaryConfig())

    assert foot is not None
    assert foot[0] >= 0.0
    assert np.isclose(foot[1], 180.0, atol=1.0)
