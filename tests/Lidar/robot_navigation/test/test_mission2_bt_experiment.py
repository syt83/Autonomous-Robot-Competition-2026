import math
from pathlib import Path
import sys
import json

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_navigation.mission2_bt_experiment import (  # noqa: E402
    ExperimentObservation,
    Mission2BTExperiment,
    OpponentKalmanTracker,
    OpponentMeasurement,
    OpponentFilterConfig,
    MPPIConfig,
    ShortHorizonMPPI,
    parse_opponent_json,
)


def rival(x, y=0.0, has_cube=None, at=0.0, track_id="r0"):
    del at  # Included at call sites to emphasize synthetic observation timestamps.
    return OpponentMeasurement(track_id, x, y, 0.95, has_cube,
                               0.95 if has_cube is not None else 0.0)


def obs(now=0.0, **changes):
    values = dict(
        now_s=now,
        elapsed_s=now,
        enabled=True,
        scan_age_s=0.0,
        clearances_m=(1.2,) * 8,
        boundary_valid=True,
        boundary_age_s=0.0,
        boundary_distance_m=2.0,
        boundary_bearing_rad=0.0,
        robot_pose_world=(0.0, 0.0, 0.0),
        possession=False,
    )
    values.update(changes)
    return ExperimentObservation(**values)


def rival(x, y=0.0, has_cube=None, at=0.0, track_id="r0"):
    return OpponentMeasurement(track_id, x, y, 0.95, has_cube, 0.95 if has_cube is not None else 0.0)


def test_kalman_tracker_smooths_position_and_predicts_velocity():
    tracker = OpponentKalmanTracker()
    first = tracker.update(0.0, (rival(0.0),))[0]
    second = tracker.update(0.5, (rival(0.5, at=0.5),))[0]
    predicted = tracker.update(0.75, ())[0]
    assert first.track_id == second.track_id == predicted.track_id == "r0"
    assert second.vx_mps > 0.1
    assert predicted.x_m > second.x_m
    assert predicted.age_s == pytest.approx(0.25)


def test_kalman_requires_repeated_confident_cube_carrier_evidence():
    tracker = OpponentKalmanTracker()
    one = tracker.update(0.0, (rival(0.5, has_cube=True),))[0]
    two = tracker.update(0.1, (rival(0.5, has_cube=True, at=0.1),))[0]
    assert one.has_cube is None
    assert two.has_cube is True
    stale = tracker.update(0.8, ())[0]
    assert stale.has_cube is None


def test_kalman_drops_expired_track():
    tracker = OpponentKalmanTracker(OpponentFilterConfig(track_timeout_s=0.4))
    tracker.update(0.0, (rival(0.5),))
    assert tracker.update(0.5, ()) == ()


def test_tracker_rejects_non_monotonic_time():
    tracker = OpponentKalmanTracker()
    tracker.update(1.0, ())
    with pytest.raises(ValueError):
        tracker.update(0.9, ())


def test_runtime_opponent_payload_schema_is_strict_and_time_checked():
    payload = json.dumps({
        "frame_id": "odom",
        "stamp_s": 4.9,
        "tracks": [{"id": "rival-a", "x_m": 0.8, "y_m": -0.2,
                    "confidence": 0.95, "has_cube": None,
                    "has_cube_confidence": 0.0}],
    })
    measurements = parse_opponent_json(payload, now_s=5.0, max_age_s=0.2)
    assert len(measurements) == 1
    assert measurements[0].track_id == "rival-a"
    with pytest.raises(ValueError, match="frame_id"):
        parse_opponent_json(payload.replace('"odom"', '"base_link"'), now_s=5.0)
    with pytest.raises(ValueError, match="stale"):
        parse_opponent_json(payload, now_s=6.0, max_age_s=0.2)


def test_bt_sensor_guard_has_priority_over_cube_and_opponent_behavior():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(scan_age_s=1.0,
                                   cube_range_m=0.5, cube_bearing_rad=0.0,
                                   cube_age_s=0.0, cube_confidence=0.99,
                                   opponent_measurements=(rival(0.6, has_cube=True),)))
    assert decision.action == "SAFE_STOP"
    assert decision.bt_node == "SensorGuard"
    assert decision.linear_mps == decision.angular_rps == 0.0


def test_boundary_escape_preempts_our_grasp_and_uses_inward_mppi_rollout():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(boundary_distance_m=0.22, boundary_bearing_rad=0.0,
                                   possession=True))
    assert decision.action in {"EDGE_ESCAPE", "EDGE_STOP"}
    assert decision.bt_node == "BoundaryEscape"
    if decision.action == "EDGE_ESCAPE":
        assert decision.linear_mps >= 0.0
        assert decision.mppi_cost is not None


def test_bt_holds_when_ownership_is_unknown():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(possession=None,
                                   cube_range_m=0.3, cube_bearing_rad=0.0,
                                   cube_age_s=0.0, cube_confidence=1.0))
    assert decision.action == "VERIFY"
    assert decision.bt_node == "OwnershipGuard"
    assert decision.linear_mps == decision.angular_rps == 0.0


def test_our_confirmed_possession_preempts_cube_chase():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(possession=True,
                                   cube_range_m=0.2, cube_bearing_rad=0.0,
                                   cube_age_s=0.0, cube_confidence=1.0))
    assert decision.action == "DEFEND"
    assert decision.ownership == "OUR_SECURED"
    assert decision.linear_mps == 0.0


def test_conflicting_gripper_and_rival_carrier_claims_stop():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(possession=True,
                                   opponent_measurements=(rival(0.7, has_cube=True),
                                                          rival(0.7, has_cube=True, at=0.0))))
    # First detector frame is intentionally insufficient to confirm a carrier.
    assert decision.action == "DEFEND"
    controller.step(obs(0.1, possession=True,
                        opponent_measurements=(rival(0.7, has_cube=True, at=0.1),)))
    conflict = controller.step(obs(0.2, possession=True,
                                   opponent_measurements=(rival(0.7, has_cube=True, at=0.2),)))
    assert conflict.action == "OWNERSHIP_CONFLICT"
    assert conflict.ownership == "CONTESTED"
    assert conflict.linear_mps == conflict.angular_rps == 0.0


def test_confirmed_opponent_carrier_gets_no_contact_standoff_action():
    controller = Mission2BTExperiment()
    controller.step(obs(opponent_measurements=(rival(0.9, has_cube=True),)))
    decision = controller.step(obs(0.1, opponent_measurements=(rival(0.9, has_cube=True, at=0.1),)))
    assert decision.action in {"OPPONENT_STANDOFF", "OPPONENT_BLOCKED", "OPPONENT_HOLD"}
    assert decision.ownership == "OPPONENT_SECURED"
    assert decision.linear_mps <= controller.cfg.max_carrier_speed_mps


def test_fresh_cube_uses_mppi_with_bounded_slow_command():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(cube_range_m=0.9, cube_bearing_rad=0.0,
                                   cube_age_s=0.0, cube_confidence=0.95))
    assert decision.action in {"CUBE_APPROACH", "CUBE_APPROACH_BLOCKED"}
    if decision.action == "CUBE_APPROACH":
        assert 0.0 <= decision.linear_mps <= controller.cfg.max_cube_speed_mps
        assert decision.mppi_cost is not None


def test_cube_at_standoff_requests_gripper_without_forward_motion():
    decision = Mission2BTExperiment().step(obs(cube_range_m=0.2, cube_bearing_rad=0.0,
                                               cube_age_s=0.0, cube_confidence=0.95))
    assert decision.action == "CAPTURE_REQUEST"
    assert decision.linear_mps == decision.angular_rps == 0.0


def test_close_four_robot_crowd_does_not_spin():
    decision = Mission2BTExperiment().step(obs(clearances_m=(1.0, 0.9, 0.3, 0.8,
                                                            1.0, 0.9, 0.8, 0.9)))
    assert decision.action == "CROWD_HOLD"
    assert decision.linear_mps == decision.angular_rps == 0.0


def test_mppi_returns_no_rollout_when_every_sector_is_unknown():
    planner = ShortHorizonMPPI(MPPIConfig(samples=16, horizon_steps=4, seed=3))
    result = planner.choose((1.0, 0.0), 0.08, (0.0,) * 8,
                            2.0, 0.0)
    assert result is None


def test_mppi_does_not_cross_boundary_or_command_negative_speed():
    planner = ShortHorizonMPPI(MPPIConfig(samples=64, horizon_steps=8, seed=4))
    result = planner.choose((1.0, 0.0), 0.10, (1.0,) * 8,
                           0.30, 0.0)
    assert result is not None
    assert 0.0 <= result.linear_mps <= planner.cfg.max_speed_mps
    assert abs(result.angular_rps) <= planner.cfg.max_turn_rps
    assert result.safe_rollouts > 0


def test_bt_timeout_stops():
    controller = Mission2BTExperiment()
    decision = controller.step(obs(elapsed_s=301.0))
    assert decision.action == "FINISHED"
    assert decision.bt_node == "DisabledOrFinished"
