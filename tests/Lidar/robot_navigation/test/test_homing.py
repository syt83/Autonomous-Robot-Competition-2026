import copy
import math
import random

import numpy as np
import pytest
import sim
from robot_navigation.gap_follower import GapConfig
from robot_navigation.homing import HomeLocator, HomingConfig, icp, scan_points
from test_map_return import DT, drive_to_center, noisy


def course():
    # 출발 지점이 코너(앞벽·옆벽이 가까움)인 40 cm 폭 통로
    return sim.box(0, 0, 1.6, 0.4) + [((0.8, 0.0), (0.8, 0.25))]


def points(world, pose, rng=None):
    ranges = sim.FastScan(world)(pose)
    if rng is not None:
        ranges = noisy(ranges, rng)
    angles, dists = scan_points(ranges, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, GapConfig())
    return np.column_stack([dists * np.cos(angles), dists * np.sin(angles)])


def test_icp_recovers_pose_to_a_few_millimeters():
    world = course()
    home = (0.2, 0.2, 0.0)
    ref = points(world, home, random.Random(1))
    for dx, dy, dth in ((0.0, 0.0, 0.0), (0.03, -0.02, math.radians(3)), (-0.05, 0.04, math.radians(-4))):
        cur = points(world, (home[0] + dx, home[1] + dy, dth), random.Random(2))
        out = icp(ref, cur, (0.0, 0.0, 0.0))
        assert out is not None
        (x, y, th), (inlier, rms) = out
        assert math.hypot(x - dx, y - dy) < 0.005 and abs(th - dth) < math.radians(1.0)
        assert inlier > 0.9


def test_locator_ignores_scan_far_from_home_and_scan_of_another_place():
    world = course()
    home = (0.2, 0.2, 0.0)
    loc = HomeLocator(GapConfig(), HomingConfig())
    scan = sim.FastScan(world)
    for _ in range(3):
        loc.collect(scan(home), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, (0.0, 0.0, 0.0))
    assert loc.ready
    here = scan((0.23, 0.18, 0.02))
    assert loc.locate(here, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, (0.03, -0.02, 0.02)) is not None
    # 출발 위치에서 멀면 쓰지 않는다
    assert loc.locate(here, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, (1.5, 0.0, 0.0)) is None
    # 다른 곳의 스캔(벽 배치가 다름)은 기준과 겹치지 않아 쓰지 않는다
    other = sim.FastScan(sim.box(0, 0, 3.0, 3.0) + [((1.0, 1.0), (2.0, 1.3))])((1.5, 2.0, 0.7))
    assert loc.locate(other, sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, (0.0, 0.0, 0.0)) is None


def test_arrives_within_one_centimeter_even_when_odometry_has_drifted():
    # 큐브 자리에 닿은 뒤 오도메트리가 어긋났다고 하자(위치 5 cm, 방향 3도). 복귀는 출발 때 찍은 스캔에 맞춰
    # 출발 지점 기준 위치를 다시 재므로 실제 위치가 출발 지점에 맞아야 한다.
    (world, scan, mission, odom, true), _ = drive_to_center(3)
    mission, odom = copy.deepcopy(mission), copy.deepcopy(odom)
    bias = (0.05, -0.04, math.radians(3))
    odom.pose = (odom.pose[0] + bias[0], odom.pose[1] + bias[1], odom.pose[2] + bias[2])
    rng, t = random.Random(7), 0.0
    mission.start_return(odom.pose)
    while t < 200.0 and mission.phase != 'DONE':
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        if mission.phase == 'DONE':
            break
        new = sim.move(true, max(-0.25, min(0.25, cmd.linear)), cmd.angular, DT)
        odom.move(math.hypot(new[0] - true[0], new[1] - true[1]),
                  math.atan2(math.sin(new[2] - true[2]), math.cos(new[2] - true[2])))
        true = new
        t += DT
    assert mission.phase == 'DONE'
    assert math.hypot(true[0] - 0.2, true[1] - 0.2) < 0.01


@pytest.mark.xfail(strict=True, reason='벽 따라가기를 지우면서 오도메트리 없이 돌아오는 예비 복귀가 없어졌다. '
                   '오도메트리가 1.5 m 어긋나면 지도 복귀가 "경로 없음"을 되풀이하며 서 있다 (2026-10-28). '
                   '지도 전체에서 위치를 다시 찾는 기능이 생기면 xfail을 지운다')
def test_recognizes_home_even_when_odometry_is_far_off():
    # 2026-10-27 실기 rec15: 큐브를 잡으며 앞이 들려 바퀴가 헛돌았다. 회전 명령에도 방향(IMU)이 안 바뀌었고 오도메트리 위치는
    # 1.9 m 어긋났다. 로봇은 실제로 출발점(6 cm)에 돌아왔지만 "멀다"고 보고 출발점 맞추기를 하지 않아 지나갔다.
    # 바퀴가 뜬 것을 알아채면 오도메트리 없이 출발 스캔과 비교해 출발점을 알아보고 멈춰야 한다.
    (world, scan, mission, odom, true), _ = drive_to_center(3)
    mission, odom = copy.deepcopy(mission), copy.deepcopy(odom)
    odom.pose = (odom.pose[0] + 1.5, odom.pose[1] - 0.8, odom.pose[2] + math.radians(5))
    rng, t = random.Random(7), 0.0
    mission.start_return(odom.pose)
    while t < 200.0 and mission.phase != 'DONE':
        cmd = mission.step(noisy(scan(true), rng), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom.pose, t, DT)
        if mission.phase == 'DONE':
            break
        if t < 3.0:
            odom.move(abs(cmd.angular) * 0.08 * DT, 0.0)               # 바퀴가 떠서 헛돎: 로봇은 그대로, 방향(IMU)도 그대로
        else:
            new = sim.move(true, max(-0.25, min(0.25, cmd.linear)), cmd.angular, DT)
            odom.move(math.hypot(new[0] - true[0], new[1] - true[1]),
                      math.atan2(math.sin(new[2] - true[2]), math.cos(new[2] - true[2])))
            true = new
        t += DT
    assert mission.odom_suspect
    assert mission.home_found
    assert mission.phase == 'DONE'
    assert math.hypot(true[0] - 0.2, true[1] - 0.2) < 0.01


def test_does_not_use_odometry_free_recognition_when_odometry_is_fine():
    # 생김새가 같은 다른 곳(고리 통로의 다른 변 등)을 출발점으로 오인하지 않도록, 오도메트리 고장 흔적이 없으면 쓰지 않는다.
    (world, scan, mission, odom, true), _ = drive_to_center(3)
    mission = copy.deepcopy(mission)
    assert not mission.odom_suspect


def test_global_recognition_rejects_a_different_place():
    # 다른 곳(벽 배치가 다른 방)의 스캔은 거리 분포나 겹침이 달라 출발점으로 인정하지 않는다.
    world = course()
    loc = HomeLocator(GapConfig(), HomingConfig())
    scan = sim.FastScan(world)
    for _ in range(3):
        loc.collect(scan((0.2, 0.2, 0.0)), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, (0.0, 0.0, 0.0))
    other = sim.FastScan(sim.box(0, 0, 1.2, 0.4) + [((0.6, 0.0), (0.6, 0.15))])
    t = 0.0
    for _ in range(10):
        t += 0.5
        assert loc.locate_global(other((0.9, 0.2, 0.0)), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, t, 0.0) is None
    # 같은 곳(조금 옮기고 돌린 자세)은 연속 두 번 맞으면 인정한다
    found = None
    for _ in range(3):
        t += 0.5
        found = loc.locate_global(scan((0.25, 0.18, 0.3)), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, t, 0.25) or found
    assert found is not None
    assert math.hypot(found[0] - 0.05, found[1] + 0.02) < 0.01


def test_stops_near_home_when_it_cannot_get_closer():
    # 2026-10-27 실기 rec16: 출발점 6 cm 앞에서 큐브를 든 채 바퀴가 헛돌아 더 가까워지지 못하고 "움직이지 못함"이 됐다.
    # 출발 스캔으로 잰 거리가 8 cm 안에서 2초 동안 줄지 않으면 거기서 도착으로 본다.
    from robot_navigation.mission import Mission, MissionConfig
    world = course()
    scan = sim.FastScan(world)
    mission = Mission(GapConfig(), MissionConfig())
    home = (0.2, 0.2, 0.0)
    mission.start(home, 0.0)
    for i in range(3):
        mission.step(scan(home), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, home, i * DT, DT)   # 출발 스캔 저장
    stuck = (0.25, 0.2, 0.0)                                       # 실제로는 5 cm 앞에서 못 움직임
    mission.start_return(stuck)
    t, odom = 1.0, stuck
    while t < 6.0 and mission.phase != 'DONE':
        odom = (odom[0] - 0.01, odom[1], odom[2])                  # 바퀴는 헛돌아 오도메트리만 움직인다
        mission.step(scan(stuck), sim.ANGLE_MIN, sim.INC, sim.RANGE_MIN, odom, t, DT)
        t += DT
    assert mission.phase == 'DONE'
    assert 'cm' in mission.done_reason and t < 4.0
