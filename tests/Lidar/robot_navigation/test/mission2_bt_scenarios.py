"""Synthetic multi-robot scenario runner for the isolated BT/Kalman/MPPI experiment.

No ROS, Gazebo, motors, or existing Mission 1 modules are imported.
Run from tests/Lidar/robot_navigation:
    python3 test/mission2_bt_scenarios.py
"""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'mission2'))  # mission2.controller

from robot_navigation.mission2_bt_experiment import (  # noqa: E402
    ExperimentObservation,
    Mission2BTExperiment,
    OpponentMeasurement,
)


def frame(t, **changes):
    values = dict(
        now_s=t,
        elapsed_s=t,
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


def run():
    scenarios = []

    bt = Mission2BTExperiment()
    scenarios.append(("stale-sensor-guard", bt,
                      [frame(0.0, scan_age_s=1.0, cube_range_m=0.5,
                             cube_bearing_rad=0.0, cube_age_s=0.0, cube_confidence=0.9)],
                      ["SAFE_STOP"]))

    bt = Mission2BTExperiment()
    scenarios.append(("edge-priority", bt,
                      [frame(0.0, boundary_distance_m=0.22, boundary_bearing_rad=0.0,
                             cube_range_m=0.3, cube_bearing_rad=0.0,
                             cube_age_s=0.0, cube_confidence=0.9)],
                      ["EDGE_ESCAPE"]))

    bt = Mission2BTExperiment()
    scenarios.append(("rival-cube-track-kalman", bt,
                      [frame(0.0, opponent_measurements=(OpponentMeasurement(
                          "rival-a", 1.0, 0.0, 0.95, True, 0.95),)),
                       frame(0.2, opponent_measurements=(OpponentMeasurement(
                          "rival-a", 0.92, 0.0, 0.95, True, 0.95),))],
                      ["SEARCH", "OPPONENT_STANDOFF"]))

    bt = Mission2BTExperiment()
    scenarios.append(("our-possession-defend", bt,
                      [frame(0.0, possession=True, cube_range_m=0.5,
                             cube_bearing_rad=0.0, cube_age_s=0.0, cube_confidence=1.0)],
                      ["DEFEND"]))

    bt = Mission2BTExperiment()
    rivals_free = tuple(OpponentMeasurement(f"rival-{i}", 1.0 + i * 0.1,
                                            1.0 + i * 0.1, 0.95, False, 0.95)
                        for i in range(3))
    scenarios.append(("opponent-drop-reacquire", bt,
                      [frame(0.0, opponent_measurements=(OpponentMeasurement(
                          "rival-a", 1.0, 0.0, 0.95, True, 0.95),)),
                       frame(0.2, opponent_measurements=(OpponentMeasurement(
                          "rival-a", 0.9, 0.0, 0.95, True, 0.95),)),
                       frame(0.6, opponent_measurements=rivals_free,
                             cube_range_m=0.7, cube_bearing_rad=0.0,
                             cube_age_s=0.0, cube_confidence=0.95)],
                      ["SEARCH", "OPPONENT_BLOCKED", "CUBE_APPROACH"]))

    bt = Mission2BTExperiment()
    scenarios.append(("crowded-arena-hold", bt,
                      [frame(0.0, clearances_m=(1.0, 0.8, 0.3, 0.8, 1.0, 0.8, 0.8, 0.8))],
                      ["CROWD_HOLD"]))

    bt = Mission2BTExperiment()
    scenarios.append(("cube-approach-with-obstacle", bt,
                      [frame(0.0, clearances_m=(1.0,) * 8,
                             cube_range_m=0.9, cube_bearing_rad=0.1,
                             cube_age_s=0.0, cube_confidence=0.95)],
                      ["CUBE_APPROACH"]))

    bt = Mission2BTExperiment()
    scenarios.append(("cube-capture-standoff", bt,
                      [frame(0.0, cube_range_m=0.20, cube_bearing_rad=0.0,
                             cube_age_s=0.0, cube_confidence=0.95)],
                      ["CAPTURE_REQUEST"]))

    for name, controller, observations, expected in scenarios:
        actual = []
        for observation in observations:
            decision = controller.step(observation)
            actual.append(decision.action)
        if actual != expected:
            raise AssertionError(f"{name}: expected {expected}, got {actual}")
        print(f"PASS {name}: {' -> '.join(actual)}")


if __name__ == "__main__":
    run()
