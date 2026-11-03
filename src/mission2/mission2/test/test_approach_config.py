import dataclasses
from pathlib import Path

import yaml

from cube_perception.approach import ApproachConfig


CONFIG = Path(__file__).resolve().parents[1] / "config"
CAMERA_CONFIG = Path(__file__).resolve().parents[2] / "cube_perception" / "config"


def test_mission2_approach_uses_mission1_grasp_values():
    with (CAMERA_CONFIG / "approach.yaml").open(encoding="utf-8") as source:
        mission1 = yaml.safe_load(source)["approach_node"]["ros__parameters"]
    with (CONFIG / "mission2_approach.yaml").open(encoding="utf-8") as source:
        overrides = yaml.safe_load(source)["mission2_node"]["approach_overrides"]

    fields = {field.name for field in dataclasses.fields(ApproachConfig)}
    assert set(overrides) <= fields
    mission2 = {key: mission1.get(key, getattr(ApproachConfig(), key)) for key in fields}
    mission2.update(overrides)
    config = ApproachConfig(**mission2)

    # 잡는 데 쓰는 값은 임무 1에서 실기로 맞춘 값 그대로다 (속도를 낮추면 잡기까지 약 15초가 걸렸다)
    for key in ("fast_speed", "slow_speed", "slow_m", "cam_latency_s", "creep_start_m", "creep_speed",
                "creep_fast_speed", "creep_final_m", "creep_distance_m", "creep_y_tol_m"):
        assert getattr(config, key) == mission1[key], key
    # 임무 2에서만 다른 값: 출발 칸에서 큐브가 멀고, 상대가 큐브를 옮긴다
    assert config.engage_m > mission1["engage_m"]
    assert config.memory_s < mission1["memory_s"]
    assert config.retry_s < mission1["retry_s"]
