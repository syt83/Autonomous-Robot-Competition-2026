"""grid_nav.py 시험. 출발 격자 맞추기, 칸 지도 경로, 가상 경기장(tests/sim) 전체 임무."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest
import sim
from robot_navigation.gap_follower import GapConfig
from robot_navigation.grid_nav import BLOCKED, CellMap, GridNav, GridNavConfig, fit_start

SIM_DIR = Path(__file__).resolve().parents[3] / 'sim'
sys.path.insert(0, str(SIM_DIR))
import arena  # noqa: E402
import mission1_sim  # noqa: E402


def robot_points(blocks, pose, seed=0, scans=5):
    """로봇 기준 라이다 점 (정면 0, 왼쪽 +). 잡음 1 cm."""
    rng = np.random.default_rng(seed)
    fs = sim.FastScan(arena.walls(blocks), 430)
    out = []
    for _ in range(scans):
        r = np.array(fs(pose, max_range=4.0)) + rng.normal(0, 0.01, len(fs.rel))
        ok = (r > 0.12) & (r < 3.95)
        out.append(np.column_stack([np.cos(fs.rel[ok]) * r[ok], np.sin(fs.rel[ok]) * r[ok]]))
    return np.vstack(out)


@pytest.mark.parametrize('start', [arena.START_A, arena.START_B])
@pytest.mark.parametrize('dth', [-10.0, 0.0, 7.0])
def test_fit_start_example(start, dth):
    """규정 그림 1 배치, 출발 방향 ±10도, 칸 가운데에서 몇 cm 어긋나도 경기장 좌표 자세가 맞는다."""
    cx, cy = arena.cell_center(start)
    base = -math.pi / 2 if start == arena.START_A else math.pi / 2
    pose = (cx + 0.03, cy - 0.02, base + math.radians(dth))
    est = fit_start(robot_points(arena.EXAMPLE, pose), GridNavConfig())
    assert est is not None
    # 경기장 좌표의 정답: 원점은 출발 모서리, u·v는 오른손 (mission1_sim.World와 같은 규칙)
    w = mission1_sim.World(arena.EXAMPLE, start, seed=0)
    ex, ey, eth = w.arena_pose_to_world(est)
    assert math.hypot(ex - pose[0], ey - pose[1]) < 0.02
    assert abs(math.degrees(math.atan2(math.sin(eth - pose[2]), math.cos(eth - pose[2])))) < 1.0


def test_fit_start_corridor_tie():
    """바깥 벽과 장애물 줄 사이 400 mm 통로에서 출발해도(너머가 안 보임) 뒤·오른쪽 벽을 바깥 벽으로 고른다."""
    blocks = [(c, 8) for c in range(1, 9)] + [(c, 2) for c in range(2, 10)]
    pose = (0.2, 3.42, -math.pi / 2)
    est = fit_start(robot_points(blocks, pose), GridNavConfig())
    w = mission1_sim.World(blocks, arena.START_A, seed=0)
    ex, ey, _ = w.arena_pose_to_world(est)
    assert math.hypot(ex - pose[0], ey - pose[1]) < 0.02


def test_cellmap_plan_and_symmetry():
    cm = CellMap(GridNavConfig())
    path = cm.plan((0, 0), (4, 4))
    assert path[0] == (0, 0) and path[-1] == (4, 4) and len(path) == 5      # 모르는 칸은 빈칸: 대각선 직행
    cm.force_block(1, 1)
    path = cm.plan((0, 0), (4, 4))
    assert (1, 1) not in path
    assert cm.state[7, 7] != BLOCKED        # 못 움직여 막은 칸은 점대칭으로 퍼뜨리지 않는다
    cm.L[2, 3] = 5.0                         # 라이다로 확정한 칸은 점대칭 칸도 막는다
    cm._decide()
    assert cm.state[2, 3] == BLOCKED and cm.state[6, 5] == BLOCKED


def test_random_layouts_symmetric_and_reachable():
    for seed in range(30):
        b = set(arena.random_layout(seed))
        assert all(arena.mirror(c) in b for c in b)
        assert not b & {arena.START_A, arena.START_B, arena.GOAL}
        assert arena.reachable(b, arena.START_A, arena.GOAL)


class Args:
    layout, start, odom, random_heading = 'random', 'random', 1.0, False


@pytest.mark.parametrize('layout,seed', [('example', 0), ('example', 4), ('random', 19), ('random', 28), ('random', 42)])
def test_mission_in_virtual_arena(layout, seed):
    """가상 경기장에서 출발 → 큐브 집기 → 출발 칸 복귀까지 충돌 없이 10분 안에 끝난다."""
    args = Args()
    args.layout = layout
    run = mission1_sim.build(args, seed)
    while run.step() is None:
        pass
    assert run.result == '성공', (run.result, run.log)
    assert run.w.collisions == 0
    assert run.t < 120.0


def test_resume_search_backs_up_then_looks_without_limit():
    """빈손으로 닫히면 물러나 멈춰서 본다. 큐브가 보여 다시 빈손이 돼도 횟수로 포기하지 않는다."""
    nav = GridNav(GapConfig(), GridNavConfig())
    nav.pose, nav.goal, nav.phase = (1.4, 1.6, 0.8), (4, 4), 'SEARCH'
    for k in range(10):
        nav.resume_search(10.0 * k)
        assert nav.phase == 'LOOK' and nav.look_until > nav.backup_until > 10.0 * k


def test_tour_widens_from_cube_and_does_not_repeat():
    """둘레 칸을 먼 쪽부터 돌고, 다 보면 더 먼 칸으로 넓힌다. 지금 칸과 이미 본 칸은 다시 가지 않는다."""
    nav = GridNav(GapConfig(), GridNavConfig())
    nav.pose, nav.goal, nav.phase = (1.4, 1.8, 0.0), (4, 4), 'LOOK'     # 칸 (3, 4)
    nav.cells.state[4, 5] = BLOCKED
    seen = []
    for _ in range(3):
        assert nav._next_tour() and nav.phase == 'GO'
        seen.append(nav.tour_cell)
    assert seen[0] == (5, 4) and seen[1] == (4, 3)      # 지금 칸 (3, 4)와 막힌 칸 (4, 5)는 뺀다
    assert abs(seen[2][0] - 4) + abs(seen[2][1] - 4) == 2
    assert len(set(seen)) == 3


def test_tour_starts_over_after_seeing_everything():
    """모든 칸을 봤으면 처음부터 다시 돈다."""
    nav = GridNav(GapConfig(), GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    nav.pose, nav.goal, nav.phase = (0.2, 0.2, 0.0), (2, 2), 'LOOK'
    cells = set()
    for _ in range(30):
        assert nav._next_tour()
        cells.add(nav.tour_cell)
    assert {(1, 2), (3, 2), (2, 1), (2, 3)} <= cells


def test_tour_passes_cube_cell_only_when_no_other_way():
    """큐브 칸은 다른 길이 있으면 피하고, 유일한 길이면 지나간다."""
    nav = GridNav(GapConfig(), GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    nav.pose, nav.goal, nav.phase, nav.tour_cell = (0.6, 1.0, 0.0), (2, 2), 'GO', (3, 2)    # 칸 (1, 2)에서 (3, 2)로
    assert nav._plan() and (2, 2) not in nav.path_cells
    for j in (0, 1, 3, 4):
        nav.cells.state[2, j] = BLOCKED                  # 큐브 칸이 있는 줄을 막아 큐브 칸만 남긴다
    assert nav._plan() and (2, 2) in nav.path_cells


def test_search_does_not_hold_while_touring():
    """찾으러 다닐 때는 기다리지 않고 바로 돈다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(search_hold=3.0))
    nav.goal, nav.phase, nav.search_face, nav.tour_cell = (4, 4), 'SEARCH', True, (5, 4)
    nav.pose = (2.2, 1.8, 0.0)
    ranges, inc = _scan_with_wall_at(gap, 1.0)
    assert nav.step(ranges, -math.pi, inc, 0.1, 10.0).angular != 0.0


def test_time_limit_returns_home_empty():
    """search_time_limit이 지나면 큐브를 못 잡았어도 복귀한다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(search_time_limit=100.0))
    nav.pose, nav.goal, nav.phase = (1.4, 1.8, 0.0), (4, 4), 'LOOK'
    nav.backup_until = nav.look_until = 1000.0
    ranges, inc = _scan_with_wall_at(gap, 1.0)
    nav.step(ranges, -math.pi, inc, 0.1, 0.0)
    assert nav.phase == 'LOOK'
    nav.step(ranges, -math.pi, inc, 0.1, 101.0)
    assert nav.phase == 'RETURN' and nav.goal == (0, 0)


def test_start_clears_previous_run():
    """다시 출발하면 전 판의 지도·자세·다시 찾기 횟수를 비우고 격자 맞추기부터 한다 (같은 노드로 여러 판)."""
    nav = GridNav(GapConfig(), GridNavConfig())
    nav.cells.state[2, 3] = BLOCKED
    nav.pose, nav.goal, nav.phase, nav.retries = (1.4, 1.6, 0.8), (4, 4), 'DONE', 2
    nav.start()
    assert nav.phase == 'FIT' and nav.pose is None and nav.goal is None and nav.retries == 0
    assert not (nav.cells.state == BLOCKED).any()


def test_corner_keeps_cell_center_with_side_offset():
    """꺾이는 칸 중심 앞에서 옆으로 2 cm 치우쳐도 그 중심을 지나 돈다 (2026-10-30 실기: 중심을 건너뛰어 대각선으로 갔다)."""
    nav = GridNav(GapConfig(), GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    for i in range(3):
        nav.cells.state[i, 1] = BLOCKED
    nav.pose, nav.phase, nav.goal = (1.22, 0.22, 0.0), 'GO', (2, 2)
    assert nav._plan()
    assert nav.path_cells[:2] == [(3, 0), (3, 1)]
    assert nav.path[1] == pytest.approx((1.4, 0.2))
    nav.pose = (1.4, 0.28, 1.57)      # 다음 칸 쪽으로 8 cm 지났으면 건너뛴다
    assert nav._plan() and nav.path[1] == pytest.approx((1.4, 0.6))


def _scan_with_wall_at(gap, wall_y):
    """로봇 왼쪽 wall_y(m)에 앞뒤로 긴 벽, 나머지 방향은 멀리 비어 있는 스캔 (실제 라이다 순서)."""
    from robot_navigation.homing import scan_points
    n, inc = 430, 2 * math.pi / 430
    ang, _ = scan_points([1.0] * n, -math.pi, inc, 0.1, gap, max_range=4.0)
    ranges = [3.0] * n
    for i, a in enumerate(ang):
        if math.sin(a) > 0.05:
            ranges[i] = min(3.0, wall_y / math.sin(a))
    return ranges, inc


@pytest.mark.parametrize('wall_y,backs', [(0.186, True), (0.30, False)])
def test_return_backs_up_only_when_no_room_to_turn(wall_y, backs):
    """큐브를 잡고 복귀할 때 몸체 모서리가 지나가는 원 안에 벽이 있으면 후진하고, 여유가 있으면 후진하지 않는다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig())
    nav.pose, nav.phase = (1.8, 1.7, 0.0), 'SEARCH'
    nav.start_return()
    ranges, inc = _scan_with_wall_at(gap, wall_y)
    cmd = nav.step(ranges, -math.pi, inc, 0.1, 10.0)
    assert (cmd.linear < 0.0) == backs
    assert (nav.clear_from is not None) == backs


@pytest.mark.parametrize('wall_y,pivots', [(0.186, False), (1.0, True)])
def test_corner_goes_to_cell_center_first_when_walls_are_close(wall_y, pivots):
    """모퉁이 칸 중심 앞에서 목표가 크게 틀어져도, 벽이 가까우면 제자리로 돌지 않고 칸 중심까지 간다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    nav.pose, nav.phase, nav.goal, nav.stop_cell = (1.36, 0.26, 0.0), 'GO', (2, 2), (3, 2)
    nav.path, nav.next_plan, nav.plan_version = [(1.0, 0.2), (1.4, 0.2), (1.4, 0.6)], 99.0, nav.cells.version
    ranges, inc = _scan_with_wall_at(gap, wall_y)
    cmd = nav.step(ranges, -math.pi, inc, 0.1, 10.0)
    assert (nav.pivot != 0.0) == pivots
    assert (cmd.linear == 0.0) == pivots


def test_search_holds_facing_cube_before_spinning():
    """SEARCH에서 큐브 쪽을 보면 search_hold 동안 멈춰 기다린 뒤에 돈다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(search_hold=3.0))
    nav.goal, nav.phase, nav.search_face = (4, 4), 'SEARCH', True
    nav.pose = (1.8, 1.4, math.pi / 2)        # 중앙 칸 바로 앞에서 중앙을 본다
    ranges, inc = _scan_with_wall_at(gap, 1.0)
    assert nav.step(ranges, -math.pi, inc, 0.1, 10.0).angular == 0.0
    assert nav.step(ranges, -math.pi, inc, 0.1, 12.9).angular == 0.0
    assert nav.step(ranges, -math.pi, inc, 0.1, 13.1).angular != 0.0
