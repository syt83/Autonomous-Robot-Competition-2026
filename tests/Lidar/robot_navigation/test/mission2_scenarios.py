"""Deterministic Mission 2 controller-driving scenarios.

These are software-in-the-loop input sequences, not Gazebo or hardware tests.
Run from tests/Lidar/robot_navigation with:
    python3 test/mission2_scenarios.py
"""
from dataclasses import dataclass
from pathlib import Path
import sys
from typing import Dict, Optional, Tuple

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from robot_navigation.mission2 import Mission2Controller, Mission2Input, OpponentTrack


@dataclass(frozen=True)
class ScenarioFrame:
    at_s: float
    changes: Dict[str, object]
    expected_phase: str
    expected_ownership: Optional[str] = None


@dataclass(frozen=True)
class Scenario:
    name: str
    purpose: str
    frames: Tuple[ScenarioFrame, ...]


def _base(at_s: float, changes: Dict[str, object]) -> Mission2Input:
    values = dict(
        now_s=at_s,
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


def run_scenario(scenario: Scenario):
    """Drive a fresh strategy instance through one sequence; return phase trace."""
    controller = Mission2Controller()
    trace = []
    for frame in scenario.frames:
        command = controller.step(_base(frame.at_s, frame.changes))
        trace.append((frame.at_s, command, controller.ownership_state))
        if command.phase != frame.expected_phase:
            raise AssertionError(
                f"{scenario.name} at t={frame.at_s}: expected {frame.expected_phase}, "
                f"got {command.phase} ({command.reason})"
            )
        if (frame.expected_ownership is not None
                and controller.ownership_state != frame.expected_ownership):
            raise AssertionError(
                f"{scenario.name} at t={frame.at_s}: expected ownership "
                f"{frame.expected_ownership}, got {controller.ownership_state}"
            )
    return trace


RIVALS_CLEAR = tuple(
    OpponentTrack(range_m=1.0 + i * 0.1, bearing_rad=(i - 1) * 0.3,
                  confidence=0.95, age_s=0.0, has_cube=False, track_id=f"rival-{i}")
    for i in range(3)
)


SCENARIOS = (
    Scenario(
        "free-cube-grab",
        "Approach a visible cube, stop at capture range, then defend after gripper confirmation.",
        (
            ScenarioFrame(0.0, {"cube_age_s": 0.0, "cube_range_m": 0.8,
                                "cube_bearing_rad": 0.0, "cube_confidence": 0.95}, "APPROACH"),
            ScenarioFrame(0.1, {"cube_age_s": 0.0, "cube_range_m": 0.2,
                                "cube_bearing_rad": 0.0, "cube_confidence": 0.95}, "CAPTURE"),
            ScenarioFrame(0.2, {"possession": True}, "DEFEND", "OUR_SECURED"),
        ),
    ),
    Scenario(
        "opponent-grabs-then-drops",
        "Approach a confirmed rival carrier only to standoff, then reacquire after all rivals are seen empty.",
        (
            ScenarioFrame(0.0, {"opponents": (OpponentTrack(0.9, 0.0, 0.95, 0.0, True, "rival-0"),)},
                          "OPPONENT_CHALLENGE", "OPPONENT_SECURED"),
            ScenarioFrame(1.0, {"opponents": RIVALS_CLEAR, "cube_age_s": 0.0,
                                "cube_range_m": 0.7, "cube_bearing_rad": 0.0,
                                "cube_confidence": 0.95}, "APPROACH", "FREE"),
        ),
    ),
    Scenario(
        "opponent-carrier-standoff",
        "Hold a no-contact buffer when a cube-carrying rival is already close.",
        (
            ScenarioFrame(0.0, {"opponents": (OpponentTrack(0.3, 0.0, 0.95, 0.0,
                                                            True, "rival-0"),)},
                          "OPPONENT_HOLD", "OPPONENT_SECURED"),
        ),
    ),
    Scenario(
        "opponent-path-blocked",
        "Turn toward a clear sector before approaching a rival carrier; never drive through a close return.",
        (
            ScenarioFrame(0.0, {"clearances_m": (0.2, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8, 0.8),
                                "opponents": (OpponentTrack(0.9, 0.0, 0.95, 0.0,
                                                            True, "rival-0"),)},
                          "OPPONENT_CHALLENGE", "OPPONENT_SECURED"),
        ),
    ),
    Scenario(
        "our-grab-then-loss",
        "Switch from secured to unknown ownership after the gripper reports a loss and a cube is visible again.",
        (
            ScenarioFrame(0.0, {"possession": True}, "DEFEND", "OUR_SECURED"),
            ScenarioFrame(0.5, {"possession": False, "cube_age_s": 0.0,
                                "cube_range_m": 0.6, "cube_bearing_rad": 0.1,
                                "cube_confidence": 0.95}, "APPROACH", "UNKNOWN"),
        ),
    ),
    Scenario(
        "simultaneous-ownership-claims",
        "Stop when our gripper and an opponent tracker both claim possession.",
        (
            ScenarioFrame(0.0, {"possession": True,
                                "opponents": (OpponentTrack(0.6, -0.2, 0.95, 0.0,
                                                            True, "rival-1"),)},
                          "OWNERSHIP_CONFLICT", "CONTESTED"),
        ),
    ),
    Scenario(
        "duplicate-rival-detections",
        "Do not infer a free cube from repeated detections of fewer than three distinct opponents.",
        (
            ScenarioFrame(0.0, {"opponents": tuple(
                OpponentTrack(1.0, i * 0.1, 0.95, 0.0, False, "same-rival")
                for i in range(3))}, "SEEK", "UNKNOWN"),
        ),
    ),
    Scenario(
        "four-robot-crowd",
        "Do not spin in place when a nearby robot or obstacle is within the rotation clearance.",
        (
            ScenarioFrame(0.0, {"clearances_m": (1.0, 0.8, 0.3, 0.7, 0.9, 0.8, 0.7, 0.9)},
                          "CROWD_HOLD"),
            ScenarioFrame(0.5, {"clearances_m": (0.8,) * 8}, "SEEK"),
        ),
    ),
    Scenario(
        "edge-overrides-cube-pursuit",
        "Escape inward rather than chase when the elimination line is dangerously close.",
        (
            ScenarioFrame(0.0, {"boundary_distance_m": 0.2, "boundary_bearing_rad": 0.0,
                                "cube_age_s": 0.0, "cube_range_m": 0.3,
                                "cube_bearing_rad": 0.0, "cube_confidence": 0.95}, "EDGE_ESCAPE"),
        ),
    ),
    Scenario(
        "sensor-dropout",
        "Fail stopped when scan or boundary information is stale.",
        (
            ScenarioFrame(0.0, {"scan_age_s": 1.0, "cube_age_s": 0.0,
                                "cube_range_m": 0.4, "cube_bearing_rad": 0.0,
                                "cube_confidence": 0.95}, "SAFE_STOP"),
            ScenarioFrame(0.1, {"scan_age_s": 0.0, "boundary_age_s": 1.0}, "SAFE_STOP"),
        ),
    ),
)


def main():
    for scenario in SCENARIOS:
        trace = run_scenario(scenario)
        phases = " -> ".join(command.phase for _, command, _ in trace)
        print(f"PASS {scenario.name}: {phases}")


if __name__ == "__main__":
    main()
