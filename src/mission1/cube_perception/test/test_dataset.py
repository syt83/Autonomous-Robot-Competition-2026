import json

import numpy as np

from cube_detector.dataset import next_index, sample_prefix, save_sample


def test_prefix_with_and_without_cube():
    assert sample_prefix("desk", 50, "front") == "desk_50cm_front"
    assert sample_prefix("desk", None, "front") == "desk_none"


def test_save_sample_is_lossless_and_writes_metadata(tmp_path):
    import cv2

    rng = np.random.default_rng(1)
    img = rng.integers(0, 255, (480, 640, 3), dtype=np.uint8)
    meta = {"light": "desk", "distance_cm": 50, "exposure": 166}
    png = save_sample(tmp_path, img, meta, "desk_50cm_front")

    assert png.name == "desk_50cm_front_01.png"
    assert np.array_equal(cv2.imread(str(png)), img)  # 무손실
    record = json.loads(png.with_suffix(".json").read_text(encoding="utf-8"))
    assert record["exposure"] == 166
    assert record["file"] == "desk_50cm_front_01.png"
    assert (record["height"], record["width"]) == (480, 640)
    assert record["mean_bgr"] == [round(float(v), 1) for v in img.reshape(-1, 3).mean(axis=0)]


def test_index_increments_per_prefix(tmp_path):
    img = np.zeros((10, 10, 3), np.uint8)
    assert next_index(tmp_path / "missing", "a") == 1
    save_sample(tmp_path, img, {}, "a")
    save_sample(tmp_path, img, {}, "a")
    save_sample(tmp_path, img, {}, "b")
    assert next_index(tmp_path, "a") == 3
    assert next_index(tmp_path, "b") == 2
