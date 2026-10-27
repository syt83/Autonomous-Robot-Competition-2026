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


def run_until_signal(world, pose, signal_at, max_steps, noisy=False, seed=0):
    """explore_time 기본값(0)으로 출발해 signal_at초에 start_return()(큐브 확보 신호)을 부른다."""
    import random
    rng = random.Random(seed)
    mission = Mission(GapConfig(), WallConfig(), MissionConfig())
    home = pose
    mission.start(pose, 0.0)
    closest, t, phases = math.inf, 0.0, []
    for _ in range(max_steps):
        ranges = sim.scan(world, pose)
        if noisy:
            ranges = [0.0 if rng.random() < 0.3 else r + rng.gauss(0, 0.01) for r in ranges]
        if t >= signal_at and mission.phase == 'EXPLORE':
            mission.start_return(pose)
        cmd = mission.step(ranges, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, pose, t, DT)
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        t += DT
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
        if not phases or phases[-1] != mission.phase:
            phases.append(mission.phase)
        if mission.phase == 'DONE':
            break
    return mission, pose, closest, home, phases


def test_default_does_not_return_by_timer():
    # explore_time 기본값 0: 신호가 없으면 몇 분이 지나도 계속 탐색한다 (큐브를 잡을 때까지).
    assert MissionConfig().explore_time == 0.0
    mission, pose, closest, home, phases = run_until_signal(sim.ring(2.0, 0.4), (1.0, 0.2, 0.0),
                                                            signal_at=1e9, max_steps=3000)
    assert phases == ['EXPLORE']                                           # 300초 동안 복귀하지 않음
    assert closest > sim.ROBOT_HALF_WIDTH


@pytest.mark.parametrize('signal_at', [15.0, 37.0])
@pytest.mark.parametrize('noisy,seed', [(False, 0), (True, 0)])
def test_returns_home_when_cube_captured_signal_arrives(signal_at, noisy, seed):
    # 신호(~/return_home)가 온 순간부터 180도 돌아 왼쪽 벽을 따라 출발 위치로 돌아와 멈춘다.
    mission, pose, closest, home, phases = run_until_signal(
        sim.ring(2.0, 0.4), (1.0, 0.2, 0.0), signal_at, 3000, noisy, seed)
    assert phases[:3] == ['EXPLORE', 'TURN', 'RETURN']
    assert mission.phase == 'DONE'
    assert closest > sim.ROBOT_HALF_WIDTH
    assert math.hypot(pose[0] - home[0], pose[1] - home[1]) < MissionConfig().home_tolerance + 0.05


def test_returns_home_from_serpentine_when_signal_arrives():
    mission, pose, closest, home, phases = run_until_signal(
        serpentine(), (0.2, 0.2, math.pi / 2), 25.0, 3000)
    assert mission.phase == 'DONE'
    assert closest > sim.ROBOT_HALF_WIDTH
    assert math.hypot(pose[0] - home[0], pose[1] - home[1]) < MissionConfig().home_tolerance + 0.05


def spin_share(world, pose, corner_start, steps=600):
    """오른쪽 벽 탐색 중 제자리 회전(전진 0, 회전 > 0) 비율."""
    follower = WallFollower(GapConfig(), WallConfig(corner_start=corner_start), side=-1.0)
    spin, closest = 0, math.inf
    for _ in range(steps):
        cmd = follower.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, DT)
        if cmd.linear < 0.01 and abs(cmd.angular) > 0.05:
            spin += 1
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
    return spin / steps, closest


def test_corner_pre_turn_reduces_stop_and_spin():
    # 코너 앞에서 멈췄다가 도는 대신 감속하면서 미리 돌기 시작한다. 제자리 회전 시간이 줄어야 하고
    # 벽과의 거리는 기존과 비슷해야 한다 (2026-10-27 시뮬레이션: 미로 60초에 제자리 회전 약 10% → 3%).
    world, pose = serpentine(), (0.2, 0.2, math.pi / 2)
    before, closest_before = spin_share(world, pose, 0.0)
    after, closest_after = spin_share(world, pose, WallConfig().corner_start)
    assert after < before * 0.6
    assert closest_after > sim.ROBOT_HALF_WIDTH + 0.04
    assert closest_after > closest_before - 0.02


def test_corner_pre_turn_still_explores_whole_maze():
    # 바깥 모서리를 막 돈 직후 앞벽을 안쪽 모서리로 착각하면 미로 끝에 닿지 못하고 4~5칸에 갇혔다.
    follower = WallFollower(GapConfig(), WallConfig(), side=-1.0)
    pose, closest, poses = drive(serpentine(), (0.2, 0.2, math.pi / 2), 600, follower)
    cells = {(int(x / 0.4), int(y / 0.4)) for x, y, _ in poses}
    assert len(cells) >= 16
    assert closest > sim.ROBOT_HALF_WIDTH


def test_default_arrival_tolerance_is_one_centimeter():
    assert MissionConfig().home_tolerance == 0.01


@pytest.mark.parametrize('noisy,seed', [(False, 0), (True, 0), (True, 1)])
@pytest.mark.parametrize('world_name', ['ring', 'serpentine'])
def test_arrives_within_one_centimeter(world_name, noisy, seed):
    # 출발 위치가 벽에서 0.2 m 떨어져 있으면 도착 직전 정면 벽이 정지 거리와 같아진다.
    # 이를 막힘으로 보면 접근을 취소하고 맴돌아 1 cm 허용 오차에 닿지 못했다.
    world, pose = (sim.ring(2.0, 0.4), (1.0, 0.2, 0.0)) if world_name == 'ring' else (
        serpentine(), (0.2, 0.2, math.pi / 2))
    mission, end, closest, home, phases = run_until_signal(world, pose, 25.0, 3000, noisy, seed)
    assert mission.phase == 'DONE', phases
    assert math.hypot(end[0] - home[0], end[1] - home[1]) < 0.011
    assert closest > sim.ROBOT_HALF_WIDTH


def right_opening_course(width, length=1.6, wall_end=1.0):
    """북쪽으로 가는 폭 0.4 m 통로. 오른쪽(동쪽) 벽이 wall_end에서 끝나고 그 위가 동쪽으로 열린 통로(폭 width). 정면 벽이 입구 바로 위."""
    top = wall_end + width
    return [((0, 0), (0, top)), ((0, top), (length + 0.4, top)), ((0.4, 0), (0.4, wall_end)),
            ((0.4, wall_end), (length + 0.4, wall_end)), ((length + 0.4, wall_end), (length + 0.4, top)),
            ((0, 0), (0.4, 0))]


@pytest.mark.parametrize('heading_offset', [0.0, 0.2, -0.2, 0.35])
@pytest.mark.parametrize('seed', [0, 1])
@pytest.mark.parametrize('width', [0.4, 0.45])
def test_takes_right_opening_next_to_front_wall(width, seed, heading_offset):
    # 2026-10-27 실기: 오른쪽 벽이 끝나는 입구가 정면 벽 바로 앞(0.3 m)에 있었다. 옆(90도) 광선은 로봇 방향이 통로에서
    # 틀어져 있으면 벽 끝을 늦게 알아채서, 큰 호로 돌기 전에 정면이 막혀 INNER(왼쪽)로 되돌아가 같은 입구에서 반복했다.
    import random
    rng = random.Random(seed)
    world = right_opening_course(width)
    scan = sim.FastScan(world)
    follower = WallFollower(GapConfig(scan_yaw_deg=0.0), WallConfig(), side=-1.0)
    pose = (0.2, 0.3, math.pi / 2 + heading_offset)
    closest, entered = math.inf, False
    for _ in range(400):
        ranges = [0.0 if rng.random() < 0.2 else r + rng.gauss(0, 0.01) for r in scan(pose)]
        cmd = follower.step(ranges, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, DT)
        pose = sim.move(pose, cmd.linear, cmd.angular, DT)
        closest = min(closest, sim.wall_distance(world, pose[0], pose[1]))
        if pose[0] > 1.2 and 1.0 < pose[1] < 1.0 + width:
            entered = True
            break
    assert entered
    assert closest > sim.ROBOT_HALF_WIDTH + 0.03


def test_steers_toward_the_right_wall_when_drifting_away():
    # 오른쪽 벽에서 0.35 m 떨어져 있으면 벽 쪽(오른쪽, 음수)으로 조향해야 한다. 코너 선회 코드가 기본 조향을
    # max(rot, ramp)로 잘라서 ramp가 0일 때 오른쪽 조향이 0이 되었다 (실기 녹화: 전진 중 오른쪽 조향 4%, 왼쪽 44%).
    world = sim.box(0, 0, 3.0, 1.0)
    follower = WallFollower(GapConfig(scan_yaw_deg=0.0), WallConfig(), side=-1.0)
    # 아래쪽(오른쪽) 벽 y=0까지 0.35 m, 동쪽을 향함. 앞은 멀다
    pose = (0.5, 0.35, 0.0)
    for _ in range(3):
        cmd = follower.step(sim.scan(world, pose), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, DT)
    assert cmd.angular < -0.05


def test_wall_end_distance_is_found_from_the_scan():
    from robot_navigation.gap_follower import prepare_scan
    world = right_opening_course(0.4)
    follower = WallFollower(GapConfig(scan_yaw_deg=0.0), WallConfig(), side=-1.0)
    cfg = GapConfig(scan_yaw_deg=0.0)
    for y, expected in ((0.7, 0.3), (0.9, 0.1), (1.05, 0.0)):
        ranges = sim.scan(world, (0.2, y, math.pi / 2))
        angles, dists, _, _ = prepare_scan(ranges, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, cfg, cfg.max_range)
        a = 0.2
        s_end = follower._wall_end(angles, dists, a)
        assert s_end is not None and abs(s_end - expected) < 0.06
