"""grid_nav.py 시험. 출발 격자 맞추기, 칸 지도 경로, 가상 경기장(src/mission1/mission1/sim) 전체 임무."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

MISSION1 = Path(__file__).resolve().parents[1]
NAV = MISSION1.parent / 'robot_navigation'
sys.path[:0] = [str(MISSION1 / 'sim'), str(MISSION1), str(NAV), str(NAV / 'test')]
import arena  # noqa: E402
import sim  # noqa: E402
from mission1.grid_nav import BLOCKED, CellMap, GridNav, GridNavConfig, fit_start  # noqa: E402
from robot_navigation.gap_follower import GapConfig  # noqa: E402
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


@pytest.mark.parametrize('wall_y,backs', [(0.165, True), (0.30, False)])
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


@pytest.mark.parametrize('wall_y,pivots', [(0.165, False), (1.0, True)])
def test_corner_goes_to_cell_center_first_when_walls_are_close(wall_y, pivots):
    """모퉁이 칸 중심 앞에서 목표가 크게 틀어져도, 벽이 가까우면 제자리로 돌지 않고 칸 중심까지 간다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    nav.pose, nav.phase, nav.goal, nav.stop_cell = (1.327, 0.26, 0.0), 'GO', (2, 2), (3, 2)    # 바퀴 축은 칸 중심 4 cm 앞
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


def test_plan_does_not_go_back_to_cell_center_behind():
    """칸 중심이 로봇 뒤에 있으면 경로에 넣지 않는다. 앞에 있으면 지난다 (2026-10-31 실기: 출발하자마자 130도 돌았다)."""
    nav = GridNav(GapConfig(), GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0))
    nav.cells.state[1, 1] = BLOCKED                  # (0, 1) 쪽으로 가는 경로가 된다
    nav.phase, nav.goal = 'GO', (2, 2)
    nav.pose = (0.27, 0.24, 0.0)                     # 칸 중심 (0.2, 0.2)가 뒤에 있다
    assert nav._plan() and nav.path_cells[1] == (0, 1)
    assert (0.2, 0.2) not in [tuple(round(x, 3) for x in p) for p in nav.path]
    nav.pose = (0.27, 0.24, math.pi)                 # 같은 자리에서 칸 중심 쪽을 보고 있다
    assert nav._plan() and nav.path[1] == pytest.approx((0.2, 0.2))


def test_fit_puts_all_fit_scans_into_map(monkeypatch):
    """격자를 맞춘 스캔을 모두 지도에 넣는다. 1장만 넣으면 바로 옆 벽을 모른 채 경로를 짠다."""
    gap = GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0)
    nav = GridNav(gap, GridNavConfig(fit_scans=5.0))
    monkeypatch.setattr('mission1.grid_nav.fit_start', lambda pts, cfg: (0.2, 0.2, 0.0))
    calls = []
    monkeypatch.setattr(nav.cells, 'update', lambda pose, a, d: calls.append(pose))
    nav.start()
    monkeypatch.setattr(nav.cells, 'update', lambda pose, a, d: calls.append(pose))
    ranges, inc = _scan_with_wall_at(gap, 0.3)
    for _ in range(5):
        nav.observe(ranges, -math.pi, inc, 0.1, (0.0, 0.0, 0.0))
    assert nav.phase == 'GO' and len(calls) == 5


def test_blocked_move_is_given_up_without_blocking_cells():
    """앞이 막히면 그 이동만 포기하고 다른 길로 간다. 칸은 막지 않아 중앙 칸으로 가는 길이 남는다."""
    nav = GridNav(GapConfig(), GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0, blocked_time=1.0))
    nav.goal, nav.phase, nav.pose = (2, 2), 'GO', (0.6, 0.6, 0.78)     # 칸 (1, 1)
    nav.path_cells, nav.stop_cell = [(1, 1), (2, 2)], (1, 1)
    from robot_navigation.gap_follower import DriveCommand
    cmd = DriveCommand(0.0, 0.0, 0.0, 0.17, True)
    nav._check_stuck(cmd, 10.0)
    nav._check_stuck(cmd, 11.5)
    assert ((1, 1), (2, 2)) in nav.cells.banned and nav.cells.state[2, 2] != BLOCKED
    assert nav.backup_until > 11.5
    path = nav.cells.plan((1, 1), (2, 2))
    assert path[-1] == (2, 2) and len(path) > 2          # 대각선 대신 칸을 거쳐 간다
    assert nav.cells.clear_forced() and not nav.cells.banned


def _mini_cfg(**kw):
    return GridNavConfig(grid_size=5.0, goal_cell=2.0, symmetric=0.0, **kw)


def test_offset_block_face_does_not_block_next_cell():
    """격자에서 8 cm 어긋난 면이 다른 격자선과 만나는 곳의 점으로 옆 칸을 막지 않는다 (2026-10-31 실기)."""
    cells = CellMap(_mini_cfg())
    # 로봇 (u=1.40, v=0.70, yaw=0)에서 본 u=1.28의 면. 면 방향은 v축이고, v=1.2 격자선을 지난다
    v = np.linspace(0.85, 1.25, 41)
    du, dv = 1.28 - 1.40, v - 0.70
    ang, dist = np.arctan2(dv, du), np.hypot(du, dv)
    for _ in range(10):
        cells.update((1.40, 0.70, 0.0), ang, dist)
    assert cells.state[3, 3] != BLOCKED


def test_grid_aligned_face_still_blocks():
    """격자선 위에 있는 진짜 면은 그대로 막힌 칸이 된다."""
    cells = CellMap(_mini_cfg())
    u = np.linspace(0.45, 0.75, 31)        # v=1.2 격자선 위의 세로 면, 로봇은 v=0.6
    du, dv = u - 0.6, 1.2 - 0.6
    ang, dist = np.arctan2(dv, du), np.hypot(du, dv)
    for _ in range(5):
        cells.update((0.6, 0.6, 0.0), ang, dist)
    assert cells.state[1, 3] == BLOCKED


def test_blocked_cell_is_released_only_with_strong_free_evidence():
    cells = CellMap(_mini_cfg())
    cells.L[3, 3] = 5.0
    cells._decide()
    assert cells.state[3, 3] == BLOCKED
    cells.L[3, 3] = -3.0                   # 빈칸 쪽이지만 아직 약하다
    cells._decide()
    assert cells.state[3, 3] == BLOCKED
    cells.L[3, 3] = -4.5
    cells._decide()
    assert cells.state[3, 3] != BLOCKED


def test_return_does_not_fail_when_no_path():
    """복귀 중 길이 없어도 멈춰 끝내지 않는다. 약한 칸을 풀어 다시 계획한다."""
    gap = GapConfig()
    nav = GridNav(gap, _mini_cfg())
    nav.pose = (0.6, 0.6, 0.0)
    nav.start_return()
    nav.clear_from = None
    for c in ((0, 1), (1, 1), (2, 1), (2, 0)):
        nav.cells.state[c] = BLOCKED       # 출발 칸으로 가는 길을 막는다. 증거 L은 0이라 약하다
    ranges, inc = _scan_with_wall_at(gap, 1.0)
    nav.step(ranges, -math.pi, inc, 0.1, 1.0)
    assert nav.phase == 'RETURN'
    assert nav.cells.plan((1, 1), (0, 0)) is not None


def test_return_treats_center_cell_by_lidar():
    """큐브를 집은 뒤에는 중앙 칸에 장애물 증거가 있으면 막힌 칸이 된다. 집기 전에는 비어 있다고 본다."""
    nav = GridNav(GapConfig(), _mini_cfg())
    nav.pose = (0.6, 1.0, 0.0)
    nav.cells.L[2, 2] = 6.0
    nav.cells._decide()
    assert nav.cells.state[2, 2] != BLOCKED
    nav.start_return()
    nav.cells._decide()
    assert nav.cells.state[2, 2] == BLOCKED


def test_search_does_not_spin_next_to_wall():
    """옆 12 cm에 벽이 있으면 큐브 쪽으로 돌지 않고 다른 칸으로 간다. 25 cm면 돈다."""
    gap = GapConfig()
    for wall_y, turns in ((0.12, False), (0.25, True)):
        nav = GridNav(gap, _mini_cfg())
        nav.pose, nav.goal, nav.phase, nav.search_face = (1.4, 1.0, math.pi / 2), (2, 2), 'SEARCH', True
        ranges, inc = _scan_with_wall_at(gap, wall_y)
        cmd = nav.step(ranges, -math.pi, inc, 0.1, 1.0)
        assert (abs(cmd.angular) > 0.0) == turns
        assert nav.phase == ('SEARCH' if turns else 'GO')


def test_search_ignores_single_noisy_lidar_point():
    """벽은 20 cm인데 한 점만 16 cm로 튀면 도는 것을 막지 않는다."""
    gap = GapConfig()
    nav = GridNav(gap, _mini_cfg())
    ranges, inc = _scan_with_wall_at(gap, 0.25)
    i = min(range(len(ranges)), key=lambda k: ranges[k])
    ranges[i] = 0.16
    assert not nav._turn_blocked(ranges, -math.pi, inc, 0.1, nav.ncfg.search_clear)


def test_plan_keeps_current_path_when_new_one_is_similar():
    """비슷한 길이면 지금 경로를 유지한다. 칸 경계에서 두 길을 번갈아 고르지 않게 한다."""
    nav = GridNav(GapConfig(), _mini_cfg())
    nav.goal, nav.phase, nav.pose = (4, 4), 'RETURN', (0.2, 0.2, 0.0)
    longer = [(0, 0), (0, 1), (1, 2), (2, 3), (3, 4), (4, 4)]      # 대각선 직행보다 약간 길다
    nav.full_cells = longer
    nav._plan()
    assert nav.full_cells == longer
    nav.cells.state[1, 2] = BLOCKED
    nav._plan()
    assert nav.full_cells != longer and nav.cells.path_ok(nav.full_cells)


def test_keep_path_switches_when_new_path_is_much_shorter():
    nav = GridNav(GapConfig(), _mini_cfg(plan_keep=0.5))
    nav.goal, nav.phase, nav.pose = (0, 4), 'RETURN', (0.2, 0.2, 0.0)
    detour = [(0, 0), (1, 0), (2, 0), (3, 0), (3, 1), (3, 2), (3, 3), (3, 4), (2, 4), (1, 4), (0, 4)]
    nav.full_cells = detour
    nav._plan()
    assert nav.full_cells != detour and len(nav.full_cells) == 5


def test_going_back_over_visited_cells_costs_more():
    """지나온 칸을 되짚는 길보다 같은 길이의 새 길을 고른다."""
    cells = CellMap(_mini_cfg())
    cells.state[:] = -1                        # 전부 아는 빈칸
    cells.state[2, 2] = BLOCKED
    free = cells.plan((2, 1), (2, 3))
    visited = set(free[1:-1])
    other = cells.plan((2, 1), (2, 3), visited=visited)
    assert not set(other[1:-1]) & visited


def test_spinning_in_place_counts_as_stuck():
    """방향이 계속 바뀌어도 위치가 그대로면 막힌 것으로 보고 물러나며 그 이동을 포기한다."""
    from robot_navigation.gap_follower import DriveCommand
    nav = GridNav(GapConfig(), _mini_cfg(spin_time=5.0))
    nav.goal, nav.phase = (2, 2), 'GO'
    nav.path_cells, nav.stop_cell = [(1, 0), (1, 1), (2, 1)], (2, 1)
    cmd = DriveCommand(0.0, 1.5, 1.0, 1.0, False)
    for i in range(70):
        nav.pose = (0.6, 0.2, 0.5 * i)         # 제자리에서 돈다
        nav._check_stuck(cmd, 10.0 + 0.1 * i)
        if nav.backup_until > 0.0:
            break
    assert nav.backup_until > 0.0 and 15.0 <= 10.0 + 0.1 * i < 15.5
    assert ((1, 0), (1, 1)) in nav.cells.banned


def test_normal_pivot_is_not_stuck():
    """제자리 회전을 마치고 움직이면 막힌 것으로 보지 않는다."""
    from robot_navigation.gap_follower import DriveCommand
    nav = GridNav(GapConfig(), _mini_cfg(spin_time=5.0))
    nav.goal, nav.phase = (2, 2), 'GO'
    nav.path_cells, nav.stop_cell = [(1, 0), (1, 1)], (1, 1)
    cmd = DriveCommand(0.0, 1.5, 1.0, 1.0, False)
    for i in range(30):
        nav.pose = (0.6, 0.2, 0.15 * i)
        nav._check_stuck(cmd, 10.0 + 0.1 * i)
    for i in range(30):
        nav.pose = (0.6 + 0.02 * i, 0.2, 0.0)
        nav._check_stuck(cmd, 13.0 + 0.1 * i)
    assert nav.backup_until == 0.0


def test_pivot_backs_to_cell_center_when_near_wall():
    """벽이 가까운 칸 경계에서 등 뒤로 돌아야 하면 칸 중심으로 후진한 뒤 돈다."""
    gap = GapConfig()
    nav = GridNav(gap, _mini_cfg())
    nav.goal, nav.phase, nav.pose = (0, 0), 'RETURN', (0.6, 0.76, math.pi / 2)  # 칸 (1, 1) 중심 16 cm 앞
    nav.next_plan = 99.0
    nav.path = [(0.6, 0.76), (0.6, 0.6), (0.2, 0.6)]
    nav.path_cells, nav.full_cells, nav.stop_cell = [(1, 1), (0, 1)], [(1, 1), (0, 1)], (0, 1)
    nav.plan_version = nav.cells.version
    ranges, inc = _scan_with_wall_at(gap, 0.165)
    cmd = nav.step(ranges, -math.pi, inc, 0.1, 1.0)
    assert cmd.linear < 0.0 and nav.pivot == 0.0


@pytest.mark.parametrize('yaw_deg,side', [(-6.0, 0.03), (6.0, -0.03), (0.0, 0.05), (84.0, 0.02), (-174.0, -0.03)])
def test_return_backup_comes_back_to_lane_center(yaw_deg, side):
    """큐브를 잡고 후진할 때 방향 오차가 있어도 옆으로 밀리지 않고 통로 중앙으로 돌아온다."""
    nav = GridNav(GapConfig(), _mini_cfg())
    th = math.radians(yaw_deg)
    axis = round(th / (math.pi / 2)) * math.pi / 2
    cu, cv = 1.0, 1.0                                      # 칸 (2, 2) 중심
    u, v = cu - side * math.sin(axis), cv + side * math.cos(axis)
    u, v = u + 0.15 * math.cos(axis), v + 0.15 * math.sin(axis)
    for _ in range(30):                                    # 0.1초씩 3초, 0.36 m 후진
        nav.pose = (u, v, th)
        nav.cell_of = lambda *_: (2, 2)
        w = nav._backup_steer()
        th += w * 0.1
        u -= 0.12 * 0.1 * math.cos(th)
        v -= 0.12 * 0.1 * math.sin(th)
    assert abs(-(u - cu) * math.sin(axis) + (v - cv) * math.cos(axis)) < 0.015


def _corridor_points(length):
    """뒤·좌·우가 막힌 400 mm 통로 끝에서 출발. 앞쪽 먼 벽까지 안쪽 길이가 length (2026-11-01 실물 미니맵과 같은 모양)."""
    pts = [(-0.19, y) for y in np.arange(-0.18, 0.22, 0.004)]
    pts += [(x, -0.18) for x in np.arange(-0.19, length - 0.19, 0.004)]
    pts += [(x, 0.22) for x in np.arange(-0.19, length - 0.19, 0.004)]
    pts += [(length - 0.19, y) for y in np.arange(-0.18, 0.22, 0.0015)]
    return np.array(pts)


@pytest.mark.parametrize('tol,fits', [(0.05, False), (0.15, True)])
def test_fit_accepts_far_wall_beyond_nominal_size(tol, fits):
    """먼 벽이 규격보다 9.5 cm 멀어도 fit_far_tol 안이면 출발 격자를 맞춘다."""
    cfg = _mini_cfg(fit_far_tol=tol)
    pose = fit_start(_corridor_points(2.095), cfg)
    assert (pose is not None) == fits
    if fits:
        assert pose[0] == pytest.approx(0.19, abs=0.02) and pose[1] == pytest.approx(0.18, abs=0.02)


def test_fit_still_rejects_points_far_beyond_tolerance():
    cfg = _mini_cfg(fit_far_tol=0.15)
    assert fit_start(_corridor_points(2.4), cfg) is None
