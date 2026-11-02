import cv2
import numpy as np

from cube_detector import HsvConfig, detect, load_config, red_mask

HEIGHT, WIDTH = 480, 640
GRAY = (127, 127, 127)  # 경기장 바닥·장애물 색


def hsv_color(h, s, v):
    """HSV 값을 BGR 한 픽셀 색으로 바꾼다."""
    pixel = np.uint8([[[h, s, v]]])
    return tuple(int(c) for c in cv2.cvtColor(pixel, cv2.COLOR_HSV2BGR)[0, 0])


def make_image(patches):
    """회색 바닥에 사각형을 그린다. patches: (x, y, w, h, bgr) 목록."""
    img = np.full((HEIGHT, WIDTH, 3), GRAY, np.uint8)
    for x, y, w, h, color in patches:
        img[y:y + h, x:x + w] = color
    return img


def test_default_config_loads():
    cfg = load_config()
    assert cfg.red_ranges == [(0, 10), (170, 179)]
    assert cfg.s_min == 140
    assert cfg.v_min == 50
    assert cfg.min_area == 80
    assert cfg.roi_top_ratio == 0.0


def test_detects_red_square_with_expected_box():
    img = make_image([(300, 200, 60, 60, hsv_color(0, 255, 255))])
    found = detect(img, HsvConfig())
    assert len(found) == 1
    c = found[0]
    assert (c.x, c.y, c.w, c.h) == (300, 200, 60, 60)
    assert c.bottom_v == 260
    assert c.center_u == 330.0


def test_detects_red_on_both_ends_of_hue_circle():
    low = hsv_color(5, 255, 255)
    high = hsv_color(175, 255, 255)
    img = make_image([(100, 200, 50, 50, low), (400, 200, 50, 50, high)])
    found = detect(img, HsvConfig())
    assert len(found) == 2
    assert sorted(c.x for c in found) == [100, 400]


def test_gray_floor_has_no_candidate():
    assert detect(make_image([]), HsvConfig()) == []


def test_low_saturation_pink_is_rejected():
    pale = hsv_color(0, 30, 255)
    img = make_image([(300, 200, 60, 60, pale)])
    assert detect(img, HsvConfig()) == []


def test_dark_red_is_rejected_by_v_min():
    dark = hsv_color(0, 255, 30)
    img = make_image([(300, 200, 60, 60, dark)])
    assert detect(img, HsvConfig()) == []


def test_small_blob_is_filtered_by_min_area():
    img = make_image([(300, 200, 8, 8, hsv_color(0, 255, 255))])
    assert detect(img, HsvConfig(morph_kernel=1)) == []
    assert len(detect(img, HsvConfig(morph_kernel=1, min_area=10))) == 1


def test_roi_ignores_upper_part_and_keeps_full_image_coordinates():
    red = hsv_color(0, 255, 255)
    img = make_image([(100, 50, 60, 60, red), (400, 300, 60, 60, red)])
    found = detect(img, HsvConfig(roi_top_ratio=0.5))
    assert len(found) == 1
    assert (found[0].x, found[0].y) == (400, 300)  # 원본 영상 기준 좌표


def test_candidates_sorted_by_area_descending():
    red = hsv_color(0, 255, 255)
    img = make_image([(50, 50, 40, 40, red), (300, 200, 80, 80, red)])
    found = detect(img, HsvConfig())
    assert [c.w for c in found] == [80, 40]


def test_mask_has_same_size_as_input():
    img = make_image([(300, 200, 60, 60, hsv_color(0, 255, 255))])
    mask = red_mask(img, HsvConfig())
    assert mask.shape == (HEIGHT, WIDTH)
    assert set(np.unique(mask)) <= {0, 255}
