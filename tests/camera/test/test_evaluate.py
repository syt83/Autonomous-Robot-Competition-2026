import math

import cv2
import numpy as np

from cube_detector import HsvConfig
from cube_detector.dataset import save_sample
from cube_detector.evaluate import evaluate, load_samples, summarize
from cube_detector.geometry import ground_distance_mm, tilt_from_sample_deg, width_distance_mm

FX = 608.59
FY, CY = 608.52, 240.58


def red_square_image(width_px):
    img = np.full((480, 640, 3), 127, np.uint8)
    red = tuple(int(c) for c in cv2.cvtColor(np.uint8([[[0, 255, 255]]]), cv2.COLOR_HSV2BGR)[0, 0])
    img[200:200 + width_px, 300:300 + width_px] = red
    return img


def test_evaluate_counts_detection_size_and_false_positive(tmp_path):
    # 50 cm면 기대 폭은 약 61 px
    save_sample(tmp_path, red_square_image(61), {"light": "t", "cube_present": True,
                                               "distance_cm": 50, "angle": "front"}, "t_50cm_front")
    # 크기가 기대값의 0.5배보다 작은 후보: 후보는 있으나 크기 불일치
    save_sample(tmp_path, red_square_image(20), {"light": "t", "cube_present": True,
                                               "distance_cm": 50, "angle": "front"}, "t_50cm_front")
    save_sample(tmp_path, np.full((480, 640, 3), 127, np.uint8),
                {"light": "t", "cube_present": False, "distance_cm": None, "angle": None}, "t_none")
    save_sample(tmp_path, red_square_image(30),
                {"light": "t", "cube_present": False, "distance_cm": None, "angle": None}, "t_none")

    s = summarize(evaluate(load_samples([tmp_path]), HsvConfig()))
    assert (s["cube_total"], s["detected"], s["size_ok"]) == (2, 2, 1)
    assert (s["empty_total"], s["false_positive"]) == (2, 1)
    assert s["by_distance"] == {50: [2, 2]}
    assert s["by_light"]["t"] == [2, 2, 1, 2]


def test_summary_rate_is_none_without_samples():
    s = summarize([])
    assert s["detect_rate"] is None and s["false_positive_rate"] is None


def test_ground_distance_round_trip_with_tilt():
    height, tilt, dist = 100.0, 21.7, 800.0
    # 거리 dist의 바닥 점이 찍히는 행을 만든 뒤 다시 거리로 바꾼다
    v = CY + FY * math.tan(math.atan(height / dist) - math.radians(tilt))
    assert abs(ground_distance_mm(v, height, tilt, FY, CY) - dist) < 1e-6
    assert abs(tilt_from_sample_deg(v, dist, height, FY, CY) - tilt) < 1e-9


def test_ground_distance_above_horizon_is_none():
    horizon = CY - FY * math.tan(math.radians(21.7))
    assert ground_distance_mm(horizon - 5, 100.0, 21.7, FY, CY) is None


def test_width_distance():
    assert abs(width_distance_mm(FX * 50 / 500, FX) - 500) < 1e-6
    assert width_distance_mm(0, FX) is None
