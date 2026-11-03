import pytest
from scenarios import SCENARIOS, run_scenario
from mission2.controller import Mission2Config


@pytest.mark.parametrize("scenario", SCENARIOS, ids=lambda scenario: scenario.name)
def test_mission2_driving_scenario(scenario):
    controller_config = Mission2Config()
    trace = run_scenario(scenario)

    for _, command, _ in trace:
        if command.phase == "EDGE_ESCAPE":
            # backs straight away from a line ahead instead of pivoting (controller._escape_edge)
            assert abs(command.linear_mps) <= controller_config.avoid_speed_mps
        else:
            assert 0.0 <= command.linear_mps <= controller_config.max_speed_mps
        assert abs(command.angular_rps) <= controller_config.max_turn_rps
        if command.phase in {
            "SAFE_STOP", "EDGE_STOP", "CROWD_HOLD", "OWNERSHIP_CONFLICT",
            "OPPONENT_HOLD", "OPPONENT_BLOCKED", "DEFEND_HOLD", "VERIFY",
        }:
            assert command.linear_mps == command.angular_rps == 0.0


def test_scenario_names_are_unique():
    names = [scenario.name for scenario in SCENARIOS]
    assert len(names) == len(set(names))


def test_blocked_rival_approach_turns_in_place_before_advancing():
    scenario = next(item for item in SCENARIOS if item.name == "opponent-path-blocked")
    _, command, _ = run_scenario(scenario)[0]
    assert command.linear_mps == 0.0
    assert command.angular_rps != 0.0
