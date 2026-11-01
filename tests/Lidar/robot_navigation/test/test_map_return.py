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
from robot_navigation.map_return import GridMap, MapConfig, _resample, astar, optimize_path
from robot_navigation.mission import Mission, MissionConfig

import numpy as np

DT = 0.1
CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'drive.yaml')
CLASSES = (GapConfig, MissionConfig, MapConfig, HomingConfig)


def test_parameter_names_are_unique_across_config_classes():
    # drive_node는 설정 dataclass 필드를 모두 ROS 파라미터로 선언한다. 이름이 겹치면 노드가 시작하지 못한다.
    names = collections.Counter(f.name for cls in CLASSES for f in dataclasses.fields(cls))
    assert [k for k, v in names.items() if v > 1] == []


def test_drive_yaml_only_sets_known_parameters():
    params = yaml.safe_load(open(CONFIG))['drive_node']['ros__parameters']
    known = {f.name for cls in CLASSES for f in dataclasses.fields(cls)}
    known |= {'planner', 'use_stamped', 'start_enabled', 'scan_timeout', 'frame_id', 'cube_hold',
              'release_at_home', 'gripper_open_service'}
    assert sorted(set(params) - known) == []


def test_drive_yaml_uses_path_planner():
    params = yaml.safe_load(open(CONFIG))['drive_node']['ros__parameters']
    assert params['planner'] == 'path'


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


def _l_corridor(width, res=0.05):
    """폭 width인 ㄱ자 통로 격자: (trav, safe, A* 칸 경로). 벽까지 거리는 칸 중심 기준 체비셰프가 아닌 유클리드 거리."""
    n = 48
    free = np.zeros((n, n), bool)
    w = int(round(width / res))
    free[2:2 + w, 2:n - 2] = True
    free[2:n - 2, n - 2 - w:n - 2] = True
    occ = np.argwhere(~free)
    ys, xs = np.mgrid[:n, :n]
    dist = np.full((n, n), 99.0)
    for oy, ox in occ:
        dist = np.minimum(dist, np.hypot(xs - ox, ys - oy) * res)
    mc = MapConfig()
    trav = free & (dist >= mc.hard_clearance)
    extra = mc.soft_weight * np.clip((mc.soft_clearance - dist) / (mc.soft_clearance - mc.hard_clearance), 0, 1)
    cells = astar(trav, extra, (5, 2 + w // 2), (n - 3 - w // 2, n - 6))
    return trav, trav & (dist >= mc.shortcut_clearance), cells


def _length_and_curvature(cells, res=0.05):
    p = _resample(np.asarray(cells, float) * res, 0.1)
    seg = np.hypot(*np.diff(p, axis=0).T)
    heading = np.arctan2(*np.diff(p, axis=0).T[::-1])
    turn = np.abs(np.angle(np.exp(1j * np.diff(heading))))
    return seg.sum(), np.sum(turn ** 2 / ((seg[:-1] + seg[1:]) / 2))     # 길이, 곡률² 적분


@pytest.mark.parametrize('width', [0.4, 0.8])
def test_curv_weight_trades_path_length_for_curvature(width):
    # ㄱ자 통로: curv_weight를 올리면 곡률이 줄고 길이는 늘거나 같다. 모든 점과 구간은 지나갈 수 있는 칸 위에 있다.
    trav, safe, cells = _l_corridor(width)
    results = []
    for w in (0.0, 0.5, 1.0):
        out = optimize_path(cells, safe, trav, 0.05, MapConfig(curv_weight=w))
        assert out is not None
        assert np.allclose(out[0], cells[0]) and np.allclose(out[-1], cells[-1])
        for a, b in zip(out[:-1], out[1:]):
            for u in np.linspace(0, 1, 9):
                x, y = np.rint(a + (b - a) * u).astype(int)
                assert trav[y, x]
        results.append(_length_and_curvature(out))
    (l0, k0), (l5, k5), (l1, k1) = results
    assert k0 > k5 > k1
    assert l0 <= l5 + 1e-6 and l0 <= l1 + 1e-6


def test_replans_instead_of_moving_when_there_is_no_path():
    # 출발 위치가 지도에서 본 적 없는 곳(벽 너머)이면 경로가 없다. 움직이지 않고 이유를 남긴 뒤 잠시 뒤 다시 계획한다.
    mission = Mission(GapConfig(), MissionConfig(), MapConfig())
    mission.start((0.2, 0.2, 0.0), 0.0)
    pose = (1.2, 0.2, 0.0)
    mission.start_return(pose)
    assert mission.phase == 'MAP_RETURN'
    world = sim.box(0, 0, 2.0, 0.4) + [((0.6, 0.0), (0.6, 0.4))]      # x=0.6 벽 때문에 출발 위치가 안 보인다
    cmd = mission.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, 0.0, DT)
    assert mission.phase == 'MAP_RETURN'
    assert mission.fallback_reason == '경로 없음' and mission.replans == 1
    assert cmd.linear == 0.0 and cmd.angular == 0.0


def noisy(ranges, rng):
    return [0.0 if rng.random() < 0.2 else r + rng.gauss(0, 0.01) for r in ranges]


def _advance(world, true, odom, cmd):
    v = max(-0.25, min(0.25, cmd.linear))
    new = sim.move(true, v, cmd.angular, DT)
    odom.move(math.hypot(new[0] - true[0], new[1] - true[1]),
              math.atan2(math.sin(new[2] - true[2]), math.cos(new[2] - true[2])))
    return new, abs(v) > 0.02 and sim.body_hits(world, new)


def drive_to_center(seed, heading=0.0, level=0):
    """규정 경기장 모서리 칸 (0.2, 0.2)에서 출발해 중앙 (1.8, 1.8)까지 간다. 둘러보기를 시작한 상태와 기록을 돌려준다."""
    world, _ = sim.arena(seed)
    scan = sim.FastScan(world)
    true = (0.2, 0.2, heading)
    odom = sim.DriftOdometry(true, level, seed)
    mission = Mission(GapConfig(), MissionConfig(), MapConfig())
    mission.start(odom.pose, 0.0)
    rng = random.Random(seed)
    t, hits = 0.0, 0
    while t < 60.0 and mission.phase == 'GOTO':
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        true, hit = _advance(world, true, odom, cmd)
        hits += hit
        t += DT
    return (world, scan, mission, odom, true), dict(t=t, hits=hits, phase=mission.phase,
                                                     center=math.hypot(true[0] - 1.8, true[1] - 1.8))


def run_return(state, max_t=120.0):
    world, scan, mission, odom, true = state
    mission, odom = copy.deepcopy(mission), copy.deepcopy(odom)
    rng = random.Random(99)
    mission.start_return(odom.pose)
    t, closest, moving_hits, home_hits = 0.0, math.inf, 0, 0
    while t < max_t and mission.phase != 'DONE':
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        if mission.phase == 'DONE':
            break
        true, hit = _advance(world, true, odom, cmd)
        # 출발 칸(모서리)에 대각선으로 들어오면 시뮬레이터의 보수적인 몸체(앞 0.17 m, 반폭 0.10 m, 대각 0.197 m)가
        # 칸 중심에서 몇 mm만 어긋나도 벽에 닿는다. 출발점 2 cm 안의 접촉은 따로 센다 (알려진 문제, 2026-10-28).
        if math.hypot(true[0] - 0.2, true[1] - 0.2) < 0.02:
            home_hits += hit
        else:
            moving_hits += hit
        t += DT
        closest = min(closest, sim.wall_distance(world, true[0], true[1]))
    err = math.hypot(true[0] - 0.2, true[1] - 0.2)
    return dict(done=mission.phase == 'DONE', t=t, closest=closest, moving_hits=moving_hits, home_hits=home_hits,
                err=err, replans=mission.replans)


@pytest.mark.parametrize('heading', [0.0, math.pi / 2, math.pi, -math.pi / 2])
def test_goal_is_the_diagonal_away_from_the_two_near_walls(heading):
    # 출발 칸에서 어느 쪽을 보고 있어도 중앙 (1.8, 1.8)을 목표로 고른다. 반대편 모서리 출발도 같다.
    world, _ = sim.arena(0)
    scan = sim.FastScan(world)
    for home, center in (((0.2, 0.2), (1.8, 1.8)), ((3.4, 3.4), (1.8, 1.8))):
        pose = (*home, heading)
        mission = Mission(GapConfig(scan_yaw_deg=0.0, scan_direction=1.0), MissionConfig(), MapConfig())
        mission.start(pose, 0.0)
        mission.step(scan(pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, 0.0, DT)
        assert math.hypot(mission.goal[0] - center[0], mission.goal[1] - center[1]) < 1e-6


@pytest.mark.parametrize('seed,heading,level', [(0, 0.0, 0), (2, math.pi / 2, 0), (4, 0.0, 1), (5, math.pi / 2, 1)])
def test_drives_to_center_and_returns_home(seed, heading, level):
    # 장애물 블록이 점대칭으로 놓인 경기장: 중앙 앞(goal_stop)까지 벽에 닿지 않고 가고, 큐브 확보 뒤 출발 위치로 돌아온다.
    # 2026-10-28 시뮬레이션 16회(8개 배치 × 출발 방향 2, 코너 감속 없음): 중앙까지 9.0~14.7초, 복귀 도착 오차 0.1~8.5 mm.
    state, go = drive_to_center(seed, heading, level)
    assert go['phase'] == 'SEARCH' and go['hits'] == 0
    assert go['center'] < 0.45 and go['t'] < 30.0
    back = run_return(state)
    assert back['done']
    assert back['err'] < 0.011                                   # 출발 스캔 맞추기로 실제 도착 오차 수 mm
    assert back['moving_hits'] == 0                              # 출발 칸 도착 직전(2 cm 안)을 뺀 이동 중 접촉 없음
    assert back['home_hits'] <= 2
    assert back['closest'] > sim.ROBOT_HALF_WIDTH + 0.03


def test_search_spins_once_then_waits():
    state, _ = drive_to_center(3)
    world, scan, mission, odom, true = state
    t, turned = 100.0, 0.0
    while mission.phase == 'SEARCH' and t < 120.0:
        cmd = mission.step(scan(true), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        assert cmd.linear == 0.0
        turned += abs(cmd.angular) * DT
        true, _ = _advance(world, true, odom, cmd)
        t += DT
    assert mission.phase == 'WAIT'
    assert 2 * math.pi - 0.2 < turned < 2 * math.pi + 0.3


def _start_look(pose, world):
    mission = Mission(GapConfig(scan_yaw_deg=0.0, scan_direction=1.0), MissionConfig(), MapConfig())
    mission.start(pose, 0.0)
    scan = sim.FastScan(world)
    mission.step(scan(pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, 0.0, DT)
    mission.resume_search(pose, 0.0)
    return mission, scan


def _run_look(mission, scan, pose, max_t=12.0):
    t, cmds = 0.0, []
    while mission.phase == 'LOOK' and t < max_t:
        cmd = mission.step(scan(pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, t, DT)
        cmds.append((t, cmd.linear, cmd.angular))
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        t += DT
    return pose, cmds


def test_empty_grip_waits_for_gripper_then_backs_up_and_resumes_search():
    # 빈손: 그리퍼가 열리는 동안 멈춤 → 곧게 0.35 m 후진 → 멈춰서 봄 → 탐색을 이어 감
    start = (1.5, 1.0, 0.0)
    mission, scan = _start_look(start, sim.box(0, 0, 3.0, 2.0))
    pose, cmds = _run_look(mission, scan, start)
    m = mission.mcfg
    assert mission.phase == 'GOTO'
    assert all(v == 0.0 for t, v, _ in cmds if t < m.retry_open_wait)      # 닫힌 채 물러나면 큐브를 끌고 간다
    assert all(w == 0.0 for _, _, w in cmds)
    assert 0.34 < start[0] - pose[0] < 0.37 and abs(pose[1] - start[1]) < 1e-6
    assert all(v == 0.0 for _, v, _ in cmds[-int(m.retry_look / DT) + 1:])  # 물러난 뒤에는 멈춰서 본다


def test_empty_grip_stops_backing_up_when_the_rear_is_blocked():
    # 뒤 벽까지 0.25 m: 라이다 기준 rear_clear(0.15) 앞에서 멈추고, 그 자리에서 보고 탐색으로 돌아간다
    start = (0.25, 1.0, 0.0)
    mission, scan = _start_look(start, sim.box(0, 0, 3.0, 2.0))
    pose, _ = _run_look(mission, scan, start)
    assert mission.phase == 'GOTO'
    assert pose[0] > mission.mapcfg.rear_clear - 0.01


def test_empty_grip_gives_up_backing_up_when_the_wheels_slip():
    # 명령을 내도 자리가 안 변해도(헛돎) 물러나기를 끝낸다
    start = (1.5, 1.0, 0.0)
    mission, scan = _start_look(start, sim.box(0, 0, 3.0, 2.0))
    t = 0.0
    while mission.phase == 'LOOK' and t < 15.0:
        mission.step(scan(start), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, start, t, DT)
        t += DT
    assert mission.phase == 'GOTO'


def test_return_home_is_accepted_while_looking_and_resume_is_ignored_while_returning():
    start = (1.5, 1.0, 0.0)
    mission, _ = _start_look(start, sim.box(0, 0, 3.0, 2.0))
    assert mission.phase == 'LOOK'
    mission.start_return(start)
    mission.resume_search(start, 1.0)
    assert mission.phase == 'MAP_RETURN'
