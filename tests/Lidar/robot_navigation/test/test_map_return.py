import collections
import copy
import dataclasses
import math
import os
import random

import pytest
import sim
import yaml
from robot_navigation.gap_follower import GapConfig
from robot_navigation.homing import HomingConfig
from robot_navigation.map_return import GridMap, MapConfig, astar
from robot_navigation.mission import Mission, MissionConfig
from robot_navigation.wall_follower import WallConfig

import numpy as np

DT = 0.1
CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'drive.yaml')
CLASSES = (GapConfig, WallConfig, MissionConfig, MapConfig, HomingConfig)


def test_parameter_names_are_unique_across_config_classes():
    # drive_node는 설정 dataclass 필드를 모두 ROS 파라미터로 선언한다. 이름이 겹치면 노드가 시작하지 못한다.
    names = collections.Counter(f.name for cls in CLASSES for f in dataclasses.fields(cls))
    assert [k for k, v in names.items() if v > 1] == []


def test_drive_yaml_only_sets_known_parameters():
    params = yaml.safe_load(open(CONFIG))['drive_node']['ros__parameters']
    known = {f.name for cls in CLASSES for f in dataclasses.fields(cls)}
    known |= {'planner', 'use_stamped', 'start_enabled', 'scan_timeout', 'frame_id'}
    assert sorted(set(params) - known) == []


def test_map_return_is_off_by_default():
    assert MissionConfig().map_return == 0.0


def test_grid_map_marks_free_and_occupied_cells():
    # 로봇 정면 1 m에 벽 하나. 가는 길은 빈 칸, 벽 위치는 장애물이어야 한다.
    grid = GridMap(MapConfig(), (0.0, 0.0))
    angles = np.linspace(-0.3, 0.3, 40)
    for _ in range(3):
        grid.update((0.0, 0.0, 0.0), angles, np.full(40, 1.0), 3.0)
    ix, iy = grid.cell(0.5, 0.0)
    assert grid.L[iy, ix] < -0.2                      # 지나간 칸: 비어 있음
    ix, iy = grid.cell(1.0, 0.0)
    assert grid.L[iy:iy + 2, ix - 1:ix + 2].max() > 0.3   # 끝 칸: 장애물
    ix, iy = grid.cell(2.0, 0.0)
    assert grid.L[iy, ix] == 0.0                      # 벽 뒤: 모름


def test_astar_goes_around_obstacle_and_reports_no_path():
    trav = np.ones((10, 10), bool)
    trav[2:8, 5] = False                              # x=5에 세로 벽 (위아래 끝은 열림)
    extra = np.zeros((10, 10))
    path = astar(trav, extra, (1, 5), (8, 5))
    assert path[0] == (1, 5) and path[-1] == (8, 5)
    assert all(trav[y][x] for x, y in path)
    assert any(y in (0, 1, 8, 9) for x, y in path)    # 벽 끝을 돌아서 간다
    trav[:, 5] = False
    assert astar(trav, extra, (1, 5), (8, 5)) is None


def test_falls_back_to_wall_return_when_there_is_no_path():
    # 출발 위치가 지도에서 본 적 없는 곳(벽 너머)이면 경로가 없다. 벽 따라가기 복귀(제자리 회전부터)로 바뀌어야 한다.
    mission = Mission(GapConfig(), WallConfig(), MissionConfig(map_return=1.0), MapConfig())
    mission.start((0.2, 0.2, 0.0), 0.0)
    pose = (1.2, 0.2, 0.0)
    mission.start_return(pose)
    assert mission.phase == 'MAP_RETURN'
    world = sim.box(0, 0, 2.0, 0.4) + [((0.6, 0.0), (0.6, 0.4))]      # x=0.6 벽 때문에 출발 위치가 안 보인다
    cmd = mission.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, 0.0, DT)
    assert mission.phase == 'TURN'
    assert mission.fallback_reason == '경로 없음'
    assert cmd.linear == 0.0 and cmd.angular > 0.0


def noisy(ranges, rng):
    return [0.0 if rng.random() < 0.2 else r + rng.gauss(0, 0.01) for r in ranges]


def explore_to_center(n, seed, level=0):
    """오른쪽 벽 따라가기로 미로 중앙(큐브 자리)까지 탐색한다. 닿은 상태를 돌려준다."""
    world, graph = sim.maze(n, 0.4, seed, 0.0)
    scan = sim.FastScan(world)
    nb = sorted(graph[(0, 0)])[0]
    true = (0.2, 0.2, math.atan2(nb[1], nb[0]))
    odom = sim.DriftOdometry(true, level, seed)
    mission = Mission(GapConfig(), WallConfig(), MissionConfig(map_return=1.0), MapConfig())
    mission.start(odom.pose, 0.0)
    rng = random.Random(seed)
    target = ((n // 2 + 0.5) * 0.4,) * 2
    for i in range(3000):
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, i * DT, DT)
        new = sim.move(true, cmd.linear, cmd.angular, DT)
        odom.move(math.hypot(new[0] - true[0], new[1] - true[1]), math.atan2(math.sin(new[2] - true[2]),
                                                                              math.cos(new[2] - true[2])))
        true = new
        if math.hypot(true[0] - target[0], true[1] - target[1]) < 0.3:
            return world, scan, mission, odom, true
    pytest.skip('벽 따라가기 탐색이 중앙에 닿지 못한 미로')


def run_return(state, use_map, max_t=300.0):
    world, scan, mission, odom, true = state
    mission, odom = copy.deepcopy(mission), copy.deepcopy(odom)
    if not use_map:
        mission.mapret = None
    rng = random.Random(99)
    mission.start_return(odom.pose)
    t, closest, moving_hits = 0.0, math.inf, 0
    while t < max_t and mission.phase != 'DONE':
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        if mission.phase == 'DONE':
            break
        v = max(-0.25, min(0.25, cmd.linear))
        new = sim.move(true, v, cmd.angular, DT)
        odom.move(math.hypot(new[0] - true[0], new[1] - true[1]),
                  math.atan2(math.sin(new[2] - true[2]), math.cos(new[2] - true[2])))
        true = new
        t += DT
        closest = min(closest, sim.wall_distance(world, true[0], true[1]))
        if abs(v) > 0.02 and sim.body_hits(world, true):
            moving_hits += 1
    err = math.hypot(true[0] - 0.2, true[1] - 0.2)
    return dict(done=mission.phase == 'DONE', t=t, closest=closest, moving_hits=moving_hits, err=err,
                fallback=mission.fallback_reason)


@pytest.mark.parametrize('n,seed,factor', [(4, 1, 0.8), (4, 3, 1.15)])
def test_map_return_is_not_slower_than_retracing_and_is_safe(n, seed, factor):
    # 같은 탐색 상태에서 두 방식으로 돌아온다. 24개 미로 평균 시간은 벽 되짚기의 0.91배였다 (2026-10-27).
    # (4, 1)은 갔던 길이 돌아가는 미로라 지도 방식이 0.65배, (4, 3)은 길이 하나뿐이라 두 방식이 비슷한 미로.
    state = explore_to_center(n, seed)
    wall, via_map = run_return(state, False), run_return(state, True)
    assert wall['done']
    assert via_map['done'] and not via_map['fallback']
    assert via_map['err'] < 0.011                                  # 출발 스캔 맞추기로 실제 도착 오차 2~4 mm
    assert via_map['moving_hits'] == 0                             # 이동 중 몸체가 벽에 닿지 않음
    assert via_map['closest'] > sim.ROBOT_HALF_WIDTH + 0.03
    assert via_map['t'] <= wall['t'] * factor + 1.0
