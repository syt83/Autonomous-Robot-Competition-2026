import dataclasses
import math
import os

import pytest
import yaml
from mission2.behaviors import BehaviorConfig
from mission2.fsm import FsmConfig
from mission2.tracker import TrackerConfig
from mission2.controller import (
    Mission2Config,
    Mission2Controller,
    Mission2Input,
    OpponentTrack,
)


def observation(now=0.0, **changes):
    values = dict(
        now_s=now,
        enabled=True,
        scan_age_s=0.0,
        clearances_m=(1.0,) * 8,
        boundary_valid=True,
        boundary_age_s=0.0,
        boundary_distance_m=2.0,
        boundary_bearing_rad=0.0,
        possession=False,
    )
    values.update(changes)
    return Mission2Input(**values)


def test_stops_before_enable_and_after_match_timer():
    controller = Mission2Controller(Mission2Config(match_duration_s=2.0))
    assert controller.step(observation(enabled=False)).phase == "IDLE"
    controller.step(observation(now=0.0))
    result = controller.step(observation(now=2.0))
    assert result.phase == "FINISHED"
    assert result.linear_mps == result.angular_rps == 0.0


@pytest.mark.parametrize(
    "changes",
    [
        {"scan_age_s": 1.0},
        {"clearances_m": (1.0, 1.0)},
        {"boundary_valid": False},
        {"boundary_age_s": 1.0},
        {"boundary_distance_m": None},
    ],
)
def test_missing_or_stale_safety_sensor_stops(changes):
    result = Mission2Controller().step(observation(**changes))
    assert result.phase == "SAFE_STOP"
    assert result.linear_mps == result.angular_rps == 0.0


def test_fresh_cube_is_approached_with_bounded_speed():
    result = Mission2Controller().step(observation(
        cube_age_s=0.1, cube_range_m=0.8, cube_bearing_rad=0.0, cube_confidence=0.9
    ))
    assert result.phase == "APPROACH"
    assert 0.0 < result.linear_mps <= Mission2Config().max_speed_mps


def test_stale_or_low_confidence_cube_is_not_chased():
    controller = Mission2Controller()
    stale = controller.step(observation(cube_age_s=1.0, cube_range_m=0.4,
                                        cube_bearing_rad=0.0, cube_confidence=1.0))
    uncertain = controller.step(observation(now=0.1, cube_age_s=0.0, cube_range_m=0.4,
                                            cube_bearing_rad=0.0, cube_confidence=0.1))
    assert stale.phase == uncertain.phase == "SEEK"
    assert stale.linear_mps == uncertain.linear_mps == 0.0


def test_obstacle_blocks_direct_approach_and_selects_clear_turn():
    clearances = (0.1, 1.0, 1.0, 1.0, 1.0, 0.1, 0.1, 0.1)
    result = Mission2Controller().step(observation(
        clearances_m=clearances, cube_age_s=0.0, cube_range_m=0.7,
        cube_bearing_rad=0.0, cube_confidence=0.9,
    ))
    assert result.phase == "APPROACH"
    assert result.linear_mps == 0.0  # rotate toward the safe front-left sector first
    assert result.angular_rps > 0.0


def test_edge_escape_overrides_cube_chase():
    result = Mission2Controller().step(observation(
        boundary_distance_m=0.2, boundary_bearing_rad=0.0,
        cube_age_s=0.0, cube_range_m=0.3, cube_bearing_rad=0.0, cube_confidence=1.0,
    ))
    assert result.phase == "EDGE_ESCAPE"
    assert result.linear_mps < 0.0   # line ahead: back straight away instead of pivoting
    assert result.angular_rps == pytest.approx(0.0)


def test_edge_stop_when_all_inward_sectors_are_blocked():
    result = Mission2Controller().step(observation(
        boundary_distance_m=0.2,
        clearances_m=(0.1,) * 8,
    ))
    assert result.phase == "EDGE_STOP"
    assert result.linear_mps == result.angular_rps == 0.0


def test_unknown_possession_holds_still():
    result = Mission2Controller().step(observation(possession=None))
    assert result.phase == "VERIFY"
    assert result.linear_mps == result.angular_rps == 0.0


def test_confirmed_possession_defends_without_chasing():
    controller = Mission2Controller()
    hold = controller.step(observation(possession=True))
    face = controller.step(observation(now=0.1, possession=True,
                                       opponents=(OpponentTrack(0.8, -1.0, 0.9, 0.0),),
                                       cube_age_s=0.0, cube_range_m=0.5,
                                       cube_bearing_rad=1.0, cube_confidence=1.0))
    assert hold.phase == face.phase == "DEFEND"
    assert hold.linear_mps == face.linear_mps == 0.0
    assert face.angular_rps < 0.0


def test_our_gripper_and_opponent_both_claiming_cube_stops_as_contested():
    controller = Mission2Controller()
    result = controller.step(observation(
        possession=True,
        opponents=(OpponentTrack(0.5, 0.2, 0.95, 0.0, has_cube=True),),
    ))
    assert result.phase == "OWNERSHIP_CONFLICT"
    assert controller.ownership_state == "CONTESTED"
    assert result.linear_mps == result.angular_rps == 0.0


def test_opponent_carrier_is_approached_only_to_safe_standoff():
    controller = Mission2Controller()
    track = OpponentTrack(range_m=0.9, bearing_rad=0.0, confidence=0.95,
                          age_s=0.0, has_cube=True)
    approach = controller.step(observation(possession=False, opponents=(track,)))
    assert controller.ownership_state == "OPPONENT_SECURED"
    assert approach.phase == "OPPONENT_CHALLENGE"
    assert 0.0 <= approach.linear_mps <= controller.cfg.opponent_challenge_speed_mps

    close_track = OpponentTrack(range_m=0.3, bearing_rad=0.0, confidence=0.95,
                                age_s=0.0, has_cube=True)
    hold = controller.step(observation(now=0.1, possession=False, opponents=(close_track,)))
    assert hold.phase == "OPPONENT_HOLD"
    assert hold.linear_mps == hold.angular_rps == 0.0


def test_partial_opponent_visibility_does_not_claim_cube_is_free():
    controller = Mission2Controller()
    track = OpponentTrack(range_m=1.0, bearing_rad=0.4, confidence=0.9,
                          age_s=0.0, has_cube=False)
    controller.step(observation(possession=False, opponents=(track,)))
    assert controller.ownership_state == "UNKNOWN"


def test_cube_drop_after_opponent_possession_returns_to_free_and_approach():
    controller = Mission2Controller()
    opponents = tuple(OpponentTrack(1.0 + i * 0.1, 0.2 * i, 0.95, 0.0, False,
                                    track_id=f"rival-{i}")
                      for i in range(3))
    result = controller.step(observation(
        possession=False, opponents=opponents,
        cube_age_s=0.0, cube_range_m=0.7, cube_bearing_rad=0.0, cube_confidence=0.95,
    ))
    assert controller.ownership_state == "FREE"
    assert result.phase == "APPROACH"


def test_duplicate_opponent_track_ids_do_not_claim_all_rivals_clear():
    controller = Mission2Controller()
    duplicates = tuple(OpponentTrack(1.0, 0.1 * i, 0.95, 0.0, False,
                                     track_id="same-rival") for i in range(3))
    controller.step(observation(possession=False, opponents=duplicates))
    assert controller.ownership_state == "UNKNOWN"


def test_our_lost_cube_requires_reacquisition_not_stale_ownership():
    controller = Mission2Controller()
    controller.step(observation(possession=True))
    result = controller.step(observation(
        now=0.1, possession=False,
        cube_age_s=0.0, cube_range_m=0.6, cube_bearing_rad=0.1, cube_confidence=0.95,
    ))
    assert controller.ownership_state == "UNKNOWN"
    assert result.phase == "APPROACH"


def test_multiple_opponents_claiming_cube_is_conflict_not_free():
    controller = Mission2Controller()
    tracks = (
        OpponentTrack(0.7, -0.5, 0.95, 0.0, has_cube=True),
        OpponentTrack(0.8, 0.5, 0.92, 0.0, has_cube=True),
    )
    result = controller.step(observation(possession=False, opponents=tracks))
    assert controller.ownership_state == "CONTESTED"
    assert result.phase == "OWNERSHIP_CONFLICT"
    assert result.linear_mps == result.angular_rps == 0.0


def test_stale_opponent_carrier_track_is_ignored():
    controller = Mission2Controller()
    stale_carrier = OpponentTrack(0.5, 0.0, 0.99, 2.0, has_cube=True)
    result = controller.step(observation(possession=False, opponents=(stale_carrier,)))
    assert controller.ownership_state == "UNKNOWN"
    assert result.phase == "SEEK"


def test_four_robot_crowd_does_not_spin_in_place_near_obstacles():
    controller = Mission2Controller()
    result = controller.step(observation(possession=False,
                                         clearances_m=(1.0, 1.0, 0.3, 1.0,
                                                        1.0, 1.0, 1.0, 1.0)))
    assert result.phase == "CROWD_HOLD"
    assert result.linear_mps == result.angular_rps == 0.0


def test_capture_wait_is_bounded_and_retries_with_safe_backoff():
    controller = Mission2Controller()
    args = dict(cube_age_s=0.0, cube_range_m=0.2, cube_bearing_rad=0.0, cube_confidence=0.9)
    assert controller.step(observation(now=0.0, **args)).phase == "CAPTURE"
    result = controller.step(observation(now=1.3, **args))
    assert result.phase == "CAPTURE_BACKOFF"
    assert result.linear_mps == 0.0  # safe turn before repositioning
    assert result.angular_rps != 0.0


def test_capture_retry_limit_adds_a_cooldown():
    controller = Mission2Controller(Mission2Config(capture_wait_s=0.1, capture_retry_limit=0,
                                                   capture_failure_pause_s=1.0))
    args = dict(cube_age_s=0.0, cube_range_m=0.2, cube_bearing_rad=0.0, cube_confidence=0.9)
    controller.step(observation(now=0.0, **args))
    failed = controller.step(observation(now=0.2, **args))
    during_pause = controller.step(observation(now=0.8, **args))
    assert failed.phase == during_pause.phase == "CAPTURE_FAILED"
    assert during_pause.linear_mps == during_pause.angular_rps == 0.0


def test_stuck_robot_enters_short_recovery_then_pauses():
    controller = Mission2Controller(Mission2Config(stuck_timeout_s=1.0, recovery_duration_s=0.5))
    args = dict(cube_age_s=0.0, cube_range_m=0.8, cube_bearing_rad=0.0,
                cube_confidence=0.9, pose_xy_m=(0.0, 0.0))
    controller.step(observation(now=0.0, **args))
    stuck = controller.step(observation(now=1.1, **args))
    assert stuck.phase == "RECOVERY"
    done = controller.step(observation(now=1.7, **args))
    assert done.phase == "RECOVERY_PAUSE"
    assert done.linear_mps == done.angular_rps == 0.0


def test_in_place_alignment_rotation_counts_as_progress():
    controller = Mission2Controller(Mission2Config(stuck_timeout_s=1.0, stuck_yaw_rad=0.1))
    first = observation(now=0.0, cube_age_s=0.0, cube_range_m=0.8,
                        cube_bearing_rad=0.5, cube_confidence=0.9,
                        pose_xy_m=(0.0, 0.0), pose_yaw_rad=0.0)
    controller.step(first)
    turning = observation(now=2.0, cube_age_s=0.0, cube_range_m=0.8,
                           cube_bearing_rad=0.5, cube_confidence=0.9,
                           pose_xy_m=(0.0, 0.0), pose_yaw_rad=0.2)
    result = controller.step(turning)
    assert result.phase == "APPROACH"


def test_repeated_stuck_recovery_escalates_to_stop():
    controller = Mission2Controller(Mission2Config(stuck_timeout_s=0.1, recovery_duration_s=0.1))
    args = dict(cube_age_s=0.0, cube_range_m=0.8, cube_bearing_rad=0.0,
                cube_confidence=0.9, pose_xy_m=(0.0, 0.0))
    phases = []
    for now in (0.0, 0.11, 0.22, 0.33, 0.44, 0.55, 0.66, 0.77):
        phases.append(controller.step(observation(now=now, **args)).phase)
    assert phases[-1] == "STUCK_STOP"


def test_configuration_rejects_unsafe_threshold_order():
    with pytest.raises(ValueError):
        Mission2Config(edge_danger_m=0.6, edge_recover_m=0.4)


def test_mission2_yaml_matches_config_fields():
    config_path = os.path.join(os.path.dirname(__file__), "..", "config", "mission2.yaml")
    values = yaml.safe_load(open(config_path, encoding="utf-8"))["mission2_node"]["ros__parameters"]
    expected = {field.name for field in dataclasses.fields(Mission2Config)}
    runtime = {"start_enabled", "use_stamped", "frame_id", "rate_hz", "cube_timeout",
               "odom_max_age_s", "gripper_timeout_s", "gripper_retry_s", "gripper_fault_limit",
               "cube_topic", "boundary_topic", "scan_topic", "odom_topic",
               "gripper_open_service", "gripper_close_service", "scan_yaw_deg",
               "scan_direction", "self_filter_range_m", "avoid_cube_commit_m",
               "field_arena_size_m", "field_boundary_inset_m",
               "field_arena_size_y_m", "field_boundary_inset_y_m",
               "field_wall_clear_m", "field_min_threat_center_m",
               "field_axle_ahead_of_lidar_m", "field_min_wall_length_m",
               "gripper_state_topic", "gripper_state_max_age_s"}
    fsm = {"fsm_" + f.name for f in dataclasses.fields(FsmConfig)}
    behavior = {"behavior_" + f.name for f in dataclasses.fields(BehaviorConfig)}
    tracker = {"tracker_" + f.name for f in dataclasses.fields(TrackerConfig)}
    assert set(values) == expected | runtime | fsm | behavior | tracker
    TrackerConfig(**{f.name: values["tracker_" + f.name] for f in dataclasses.fields(TrackerConfig)})
    FsmConfig(**{f.name: values["fsm_" + f.name] for f in dataclasses.fields(FsmConfig)})
    BehaviorConfig(**{f.name: values["behavior_" + f.name] for f in dataclasses.fields(BehaviorConfig)})
    Mission2Config(**{key: values[key] for key in expected})


def test_scan_clearances_apply_mount_transform_and_conservative_unknowns():
    from mission2.controller import sector_clearances

    # 8 beams at 45-degree spacing. A 180-degree mounting yaw swaps front/rear.
    result = sector_clearances([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0],
                               -math.pi, math.pi / 4.0, 0.1, 10.0,
                               scan_yaw_deg=180.0, scan_direction=1.0,
                               self_filter_range=0.12)
    assert len(result) == 8
    assert result[0] == 1.0
    assert result[4] == 5.0


def test_scan_sector_with_only_invalid_ranges_is_blocked():
    from mission2.controller import sector_clearances

    result = sector_clearances([math.inf] * 8, -math.pi, math.pi / 4.0, 0.1, 10.0)
    assert result == (0.0,) * 8


def test_object_inside_avoid_range_moves_robot_away_even_with_cube_in_view():
    controller = Mission2Controller()
    command = controller.step(observation(
        threats=((0.5, 0.0),), boundary_all_round=True,
        cube_age_s=0.0, cube_range_m=1.0, cube_bearing_rad=0.0, cube_confidence=1.0))
    assert command.phase == "AVOID_MOVE"
    assert command.linear_mps < 0.0


def test_object_outside_avoid_range_is_ignored():
    command = Mission2Controller().step(observation(threats=((0.65, 0.0),), boundary_all_round=True))
    assert not command.phase.startswith("AVOID")


def test_avoidance_continues_until_clear_range():
    controller = Mission2Controller()
    controller.step(observation(threats=((0.55, 0.0),), boundary_all_round=True))
    assert controller.step(observation(now=0.05, threats=((0.65, 0.0),),
                                       boundary_all_round=True)).phase == "AVOID_MOVE"
    assert not controller.step(observation(now=0.1, threats=((0.75, 0.0),),
                                           boundary_all_round=True)).phase.startswith("AVOID")


def test_avoidance_never_heads_toward_the_line():
    # Object behind, line ahead: the only way away from the object is toward the line.
    clear = (1.0,) * 8
    command = Mission2Controller().step(observation(
        threats=((0.45, math.pi),), boundary_all_round=True, clearances_m=clear,
        boundary_distance_m=0.4, boundary_bearing_rad=0.0))
    assert command.linear_mps <= 0.0 or abs(command.angular_rps) > 0.0
    assert not (command.linear_mps > 0.0 and abs(command.angular_rps) < 0.1)


def test_no_backing_up_when_only_the_camera_knows_the_line():
    command = Mission2Controller().step(observation(threats=((0.5, 0.0),), boundary_all_round=False))
    assert command.linear_mps >= 0.0


def test_edge_escape_has_priority_over_object_avoidance():
    command = Mission2Controller().step(observation(
        threats=((0.5, math.pi),), boundary_all_round=True,
        boundary_distance_m=0.2, boundary_bearing_rad=0.0))
    assert command.phase.startswith("EDGE_")


def test_cube_commit_suppresses_avoidance():
    command = Mission2Controller().step(observation(threats=((0.5, 0.0),), avoid_suppressed=True))
    assert not command.phase.startswith("AVOID")


def test_blocked_on_every_side_stops():
    command = Mission2Controller().step(observation(
        threats=((0.3, 0.0),), boundary_all_round=True, clearances_m=(0.3,) * 8))
    assert command.phase == "AVOID_BLOCKED"
    assert command.linear_mps == 0.0
