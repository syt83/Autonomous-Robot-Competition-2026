import math

import pytest
import sim
from robot_navigation.gap_follower import GapConfig
from robot_navigation.mission import Mission, MissionConfig
from robot_navigation.wall_follower import WallConfig, WallFollower

DT = 0.1


def drive(world, pose, steps, follower):
    """follower.step으로 steps번 움직인다. (마지막 자세, 벽과의 최소 거리, 자세 기록)."""
    poses = [pose]
    closest = math.inf
    for _ in range(steps):
        cmd = follower.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, DT)
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
        poses.append(pose)
    return pose, closest, poses


def laps(poses, cx, cy):
    """중심 (cx, cy) 둘레를 돈 각도 (rad, 부호 있음)."""
    total, prev = 0.0, None
    for x, y, _ in poses:
        a = math.atan2(y - cy, x - cx)
        if prev is not None:
            total += math.atan2(math.sin(a - prev), math.cos(a - prev))
        prev = a
    return total


def test_follows_right_wall_around_ring_without_reversing():
    # 폭 40 cm 고리 통로 (경기장 격자 통로 폭). 오른쪽 벽을 따라 한 방향으로 계속 돌아야 한다.
    # gap 방식은 이런 곳에서 갔다가 돌아서서 되돌아오기를 반복했다 (2026-10-26).
    world = sim.ring(2.0, 0.4)
    follower = WallFollower(GapConfig(), WallConfig(), side=-1.0)
    pose, closest, poses = drive(world, (1.0, 0.2, 0.0), 600, follower)   # 60초
    assert closest > sim.ROBOT_HALF_WIDTH                                  # 충돌 없음
    turned = laps(poses, 1.0, 1.0)
    assert abs(turned) > 2 * math.pi                                       # 60초에 한 바퀴 이상
    # 되돌아가지 않음: 2초 단위로 본 진행 방향이 거꾸로 간 적이 없다.
    for i in range(0, len(poses) - 20, 20):
        assert laps(poses[i:i + 21], 1.0, 1.0) * turned >= -0.05


def test_left_wall_retraces_right_wall_path_backwards():
    # 오른쪽 벽을 따라 간 길에서 180도 돌아 왼쪽 벽을 따라가면 같은 벽을 거꾸로 따라간다 (복귀 원리).
    world = sim.ring(2.0, 0.4)
    right = drive(world, (1.0, 0.2, 0.0), 300, WallFollower(GapConfig(), WallConfig(), -1.0))
    left = drive(world, (1.0, 0.2, math.pi), 300, WallFollower(GapConfig(), WallConfig(), +1.0))
    assert left[1] > sim.ROBOT_HALF_WIDTH
    assert laps(right[2], 1.0, 1.0) * laps(left[2], 1.0, 1.0) < 0     # 반대 방향으로 돈다


def test_dead_end_corridor_turns_and_keeps_following():
    # 막다른 ㄷ자 통로: 끝에서 돌아 나와 계속 벽을 따라간다 (충돌 없음).
    world = [((0, 0), (1.5, 0)), ((1.5, 0), (1.5, 0.4)), ((1.5, 0.4), (0, 0.4)), ((0, 0.4), (0, 0))]
    follower = WallFollower(GapConfig(), WallConfig(), side=-1.0)
    pose, closest, poses = drive(world, (0.3, 0.2, 0.0), 300, follower)
    assert closest > sim.ROBOT_HALF_WIDTH
    assert max(p[0] for p in poses) > 1.0                                  # 끝 쪽까지 갔다
    assert min(p[0] for p in poses[150:]) < 0.8                            # 돌아 나왔다


def test_mission_explores_then_returns_home():
    # 고리 통로에서 20초 오른쪽 벽 따라가기 후 출발 위치로 돌아와 멈춘다.
    world = sim.ring(2.0, 0.4)
    mission = Mission(GapConfig(), WallConfig(), MissionConfig(explore_time=20.0))
    pose = (1.0, 0.2, 0.0)
    mission.start(pose, 0.0)
    closest = math.inf
    far = 0.0
    t = 0.0
    for _ in range(1200):                                                  # 최대 120초
        cmd = mission.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, t, DT)
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        t += DT
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
        far = max(far, math.hypot(pose[0] - 1.0, pose[1] - 0.2))
        if mission.phase == 'DONE':
            break
    assert mission.phase == 'DONE'
    assert closest > sim.ROBOT_HALF_WIDTH
    assert far > 1.0                                                       # 실제로 멀리 갔다 왔다
    assert math.hypot(pose[0] - 1.0, pose[1] - 0.2) < MissionConfig().home_tolerance + 0.02


def test_mission_waits_before_start():
    mission = Mission(GapConfig(), WallConfig(), MissionConfig())
    cmd = mission.step(sim.scan(sim.ring(), (1.0, 0.2, 0.0)), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN,
                       (1.0, 0.2, 0.0), 0.0, DT)
    assert cmd.linear == 0.0 and cmd.angular == 0.0


def serpentine():
    """400 mm 격자 지그재그 미로 (1.6 m × 1.6 m). 끝(오른쪽 아래)은 막혀 있다."""
    return sim.box(0, 0, 1.6, 1.6) + [((0.4, 0), (0.4, 1.2)), ((0.8, 0.4), (0.8, 1.6)),
                                       ((1.2, 0), (1.2, 1.2))]


def run_mission(world, pose, explore_time, max_steps, noisy=False, seed=0):
    import random
    rng = random.Random(seed)
    mission = Mission(GapConfig(), WallConfig(), MissionConfig(explore_time=explore_time))
    home = pose
    mission.start(pose, 0.0)
    closest, far, t = math.inf, 0.0, 0.0
    cells = set()
    for _ in range(max_steps):
        ranges = sim.scan(world, pose)
        if noisy:
            # 2026-10-25 실측: 스캔마다 약 30%가 무효(0), 거리 오차 약 1 cm
            ranges = [0.0 if rng.random() < 0.3 else r + rng.gauss(0, 0.01) for r in ranges]
        cmd = mission.step(ranges, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, t, DT)
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        t += DT
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
        far = max(far, math.hypot(pose[0] - home[0], pose[1] - home[1]))
        if mission.phase == 'EXPLORE':
            cells.add((int(pose[0] / 0.4), int(pose[1] / 0.4)))
        if mission.phase == 'DONE':
            break
    return mission, pose, closest, len(cells), t


@pytest.mark.parametrize('explore_time,min_cells', [(25.0, 9), (60.0, 16)])
@pytest.mark.parametrize('noisy,seed', [(False, 0), (True, 0), (True, 1)])
def test_mission_in_serpentine_maze(explore_time, min_cells, noisy, seed):
    # 400 mm 격자 지그재그 미로(16칸)에서 오른쪽 벽을 따라 탐색한 뒤 같은 길을 되짚어 돌아온다.
    # 노이즈: 2026-10-25 실측처럼 스캔마다 30% 무효값, 거리 오차 1 cm.
    # 처음 버전은 모서리에서 반대편 벽을 막힘으로 보고 되돌아가 4칸밖에 못 갔다.
    mission, pose, closest, cells, t = run_mission(
        serpentine(), (0.2, 0.2, math.pi / 2), explore_time, 3000, noisy, seed)
    assert mission.phase == 'DONE', f'{t:.0f}초에 {mission.phase}'
    assert closest > sim.ROBOT_HALF_WIDTH
    assert cells >= min_cells
    assert math.hypot(pose[0] - 0.2, pose[1] - 0.2) < MissionConfig().home_tolerance + 0.05


@pytest.mark.parametrize('noisy,seed', [(False, 0), (True, 0), (True, 1)])
def test_mission_in_ring(noisy, seed):
    mission, pose, closest, cells, t = run_mission(sim.ring(2.0, 0.4), (1.0, 0.2, 0.0), 60.0, 3000,
                                                   noisy, seed)
    assert mission.phase == 'DONE', f'{t:.0f}초에 {mission.phase}'
    assert closest > sim.ROBOT_HALF_WIDTH
    assert cells >= 12
    assert math.hypot(pose[0] - 1.0, pose[1] - 0.2) < MissionConfig().home_tolerance + 0.05
