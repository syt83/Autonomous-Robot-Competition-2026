import copy
import math
import random

import numpy as np
import sim
from robot_navigation.gap_follower import GapConfig
from robot_navigation.homing import HomeLocator, HomingConfig, icp, scan_points
from test_map_return import DT, explore_to_center, noisy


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
    # 큐브 자리에 닿은 뒤 오도메트리가 어긋났다고 하자(위치 5 cm, 방향 3도). 벽 따라가기 복귀도
    # 출발 때 찍은 스캔에 맞춰 출발 지점 기준 위치를 다시 재므로 실제 위치가 출발 지점에 맞아야 한다.
    world, scan, mission, odom, true = explore_to_center(4, 3)
    mission, odom = copy.deepcopy(mission), copy.deepcopy(odom)
    mission.mapret = None                                          # 벽 따라가기 복귀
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
