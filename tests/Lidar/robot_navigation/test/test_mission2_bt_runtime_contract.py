import json
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_navigation.mission2_bt_experiment import (  # noqa: E402
    BehaviorTreeConfig,
    MPPIConfig,
    Mission2Config,
    OpponentFilterConfig,
    parse_opponent_json,
)
from robot_navigation.mission2_lidar_opponents import LidarOpponentConfig  # noqa: E402


def test_opponent_json_requires_odometry_frame_and_fresh_stamp():
    payload = json.dumps({"frame_id": "odom", "stamp_s": 4.8, "tracks": []})
    assert parse_opponent_json(payload, now_s=5.0, max_age_s=0.3) == ()
    with pytest.raises(ValueError, match="frame_id"):
        parse_opponent_json(json.dumps({"frame_id": "base_link", "stamp_s": 5.0,
                                        "tracks": []}), now_s=5.0)
    with pytest.raises(ValueError, match="stale"):
        parse_opponent_json(json.dumps({"frame_id": "odom", "stamp_s": 1.0,
                                        "tracks": []}), now_s=5.0)


def test_opponent_json_requires_stable_identity_and_valid_cube_evidence():
    missing_id = {"frame_id": "odom", "stamp_s": 5.0,
                  "tracks": [{"x_m": 0.1, "y_m": 0.2, "confidence": 0.9}]}
    with pytest.raises(ValueError, match="stable"):
        parse_opponent_json(json.dumps(missing_id), now_s=5.0)
    malformed_label = {"frame_id": "odom", "stamp_s": 5.0,
                       "tracks": [{"id": "r1", "x_m": 0.1, "y_m": 0.2,
                                   "confidence": 0.9, "has_cube": "probably"}]}
    with pytest.raises(ValueError, match="has_cube"):
        parse_opponent_json(json.dumps(malformed_label), now_s=5.0)


def test_experiment_yaml_locks_motion_by_default_and_matches_core_fields():
    path = Path(__file__).resolve().parents[1] / "config" / "mission2_bt_experiment.yaml"
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["mission2_bt_experiment_node"]["ros__parameters"]
    core_fields = set(Mission2Config.__dataclass_fields__)
    assert params["allow_motion"] is False
    assert params["start_enabled"] is False
    assert core_fields <= set(params)
    Mission2Config(**{name: params[name] for name in core_fields})
    for prefix, config_type in (("bt_", BehaviorTreeConfig),
                                ("kalman_", OpponentFilterConfig),
                                ("mppi_", MPPIConfig),
                                ("lidar_opp_", LidarOpponentConfig)):
        values = {name: params[prefix + name]
                  for name in config_type.__dataclass_fields__}
        config_type(**values)
    assert params["mppi_max_speed_mps"] <= params["max_speed_mps"]


def test_experiment_config_is_conservative_and_has_stable_robot_population():
    path = Path(__file__).resolve().parents[1] / "config" / "mission2_bt_experiment.yaml"
    params = yaml.safe_load(path.read_text(encoding="utf-8"))["mission2_bt_experiment_node"]["ros__parameters"]
    assert params["expected_opponents"] == 3
    assert params["bt_expected_opponents"] == 3
    assert params["mppi_contact_margin_m"] >= 0.10
    assert params["bt_max_carrier_speed_mps"] <= 0.05
