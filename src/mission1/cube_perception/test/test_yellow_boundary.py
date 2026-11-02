import cv2
import numpy as np

from cube_detector.geometry import load_camera
from cube_detector.yellow_boundary import BoundaryConfig, detect_boundary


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
