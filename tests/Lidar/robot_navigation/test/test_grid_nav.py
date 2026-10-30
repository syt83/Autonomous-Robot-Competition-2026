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


def test_resume_search_backs_up_then_goes_again():
    """빈손으로 닫히면 물러난 뒤 GO로 돌아가고, max_retries를 넘으면 실패한다."""
    nav = GridNav(GapConfig(), GridNavConfig(max_retries=2))
    nav.pose, nav.goal, nav.phase = (1.4, 1.6, 0.8), (4, 4), 'SEARCH'
    nav.resume_search(10.0)
    assert nav.phase == 'GO' and nav.backup_until > 10.0
    nav.resume_search(20.0)
    assert nav.phase == 'GO'
    nav.resume_search(30.0)
    assert nav.phase == 'FAILED'
