import dataclasses
from pathlib import Path

import yaml

from cube_perception.approach import ApproachConfig


CONFIG = Path(__file__).resolve().parents[1] / "config"
CAMERA_CONFIG = Path(__file__).resolve().parents[2] / "cube_perception" / "config"


def test_mission2_approach_overrides_are_valid_and_slower_than_mission1():
    with (CAMERA_CONFIG / "approach.yaml").open(encoding="utf-8") as source:
        mission1 = yaml.safe_load(source)["approach_node"]["ros__parameters"]
    with (CONFIG / "mission2_approach.yaml").open(encoding="utf-8") as source:
        overrides = yaml.safe_load(source)["mission2_node"]["approach_overrides"]

    fields = {field.name for field in dataclasses.fields(ApproachConfig)}
    assert set(overrides) <= fields
    mission2 = {key: mission1.get(key, getattr(ApproachConfig(), key)) for key in fields}
    mission2.update(overrides)
    config = ApproachConfig(**mission2)

    assert config.fast_speed < mission1["fast_speed"]
    assert config.creep_speed == mission1["creep_speed"]
    assert config.creep_distance_m == mission1["creep_distance_m"]
    assert config.memory_s < mission1["memory_s"]
    assert config.retry_s < mission1["retry_s"]
