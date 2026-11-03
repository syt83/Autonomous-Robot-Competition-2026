"""직사각형 연습장 (config/arena_practice.yaml) 시험."""
from dataclasses import fields
import math
import os

import numpy as np
import pytest
import yaml

from mission2.behaviors import BehaviorConfig
from mission2.controller import Mission2Config
from mission2.field import FieldConfig, estimate_field
from mission2.free_spot import FreeSpotPlanner
from mission2.fsm import FsmConfig

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config')


def params(arena):
    base = yaml.safe_load(open(os.path.join(CONFIG, 'mission2.yaml'), encoding='utf-8'))
    over = yaml.safe_load(open(os.path.join(CONFIG, f'arena_{arena}.yaml'), encoding='utf-8'))
    values = dict(base['mission2_node']['ros__parameters'])
    values.update(over['mission2_node']['ros__parameters'])
    return values


def build(values, config_type, prefix=''):
    names = {f.name for f in fields(config_type)}
    return config_type(**{k[len(prefix):]: v for k, v in values.items()
                          if k.startswith(prefix) and k[len(prefix):] in names})


@pytest.mark.parametrize('arena', ['competition', 'practice'])
def test_arena_overlay_builds_valid_configs(arena):
    values = params(arena)
    over = yaml.safe_load(open(os.path.join(CONFIG, f'arena_{arena}.yaml'), encoding='utf-8'))
    assert set(over['mission2_node']['ros__parameters']) <= set(
        yaml.safe_load(open(os.path.join(CONFIG, 'mission2.yaml'), encoding='utf-8'))['mission2_node']['ros__parameters'])
    build(values, Mission2Config)
    build(values, FsmConfig, 'fsm_')
    build(values, BehaviorConfig, 'behavior_')
    build(values, FieldConfig, 'field_')


def box_scan(x, y, yaw, width, height, n=430):
    """(x, y)에서 yaw로 본 width × height 벽 상자의 LiDAR 점 (로봇 기준)."""
    pts = []
    for k in range(n):
        a = yaw + 2 * math.pi * k / n
        dx, dy = math.cos(a), math.sin(a)
        t = min(((width - x) / dx if dx > 1e-9 else -x / dx if dx < -1e-9 else math.inf),
                ((height - y) / dy if dy > 1e-9 else -y / dy if dy < -1e-9 else math.inf))
        pts.append((t * math.cos(a - yaw), t * math.sin(a - yaw)))
    return np.array(pts)


@pytest.mark.parametrize('yaw_deg', [0.0, 30.0, 90.0, 200.0])
def test_practice_box_is_recognised_with_per_axis_inset(yaw_deg):
    cfg = build(params('practice'), FieldConfig, 'field_')
    w, h = cfg.arena_size_m, cfg.arena_size_y_m        # 짧은 쪽 x, 긴 쪽 y
    ix, iy = cfg.boundary_inset_m, cfg.boundary_inset_y_m
    x, y = 0.45, 0.30                                   # 로봇 축 위치 (왼쪽 벽, 아래 벽에서)
    est = estimate_field(box_scan(x - cfg.axle_ahead_of_lidar_m * math.cos(math.radians(yaw_deg)),
                                  y - cfg.axle_ahead_of_lidar_m * math.sin(math.radians(yaw_deg)),
                                  math.radians(yaw_deg), w, h), cfg)
    assert est.valid
    dists = sorted(d for d, _ in est.boundary_lines)
    expected = sorted([x - ix, w - x - ix, y - iy, h - y - iy])
    assert dists == pytest.approx(expected, abs=0.03)
    assert est.boundary_distance_m == pytest.approx(expected[0], abs=0.03)


def test_competition_config_rejects_practice_box():
    cfg = build(params('competition'), FieldConfig, 'field_')
    assert not estimate_field(box_scan(0.45, 0.30, 0.0, 1.4, 1.6), cfg).valid


def test_square_arena_unchanged():
    cfg = FieldConfig()
    est = estimate_field(box_scan(0.6, 0.6, math.radians(45.0), 3.6, 3.6), cfg)
    assert est.valid
    assert est.boundary_distance_m == pytest.approx(0.2, abs=0.04)


def test_practice_free_spots_and_centre_fit_the_tape_rectangle():
    beh = build(params('practice'), BehaviorConfig, 'behavior_')
    fsm = build(params('practice'), FsmConfig, 'fsm_')
    planner = FreeSpotPlanner(beh)
    assert planner.center == pytest.approx((fsm.center_x_m, fsm.center_y_m), abs=0.01)
    assert planner.to_arena((0.0, 0.0))[0] == pytest.approx((0.20, 0.20), abs=0.01)   # 출발 자리
    ab = planner.to_arena(planner._grid)
    assert ab[:, 0].min() >= beh.park_line_m - 1e-9 and ab[:, 0].max() <= 1.00 - beh.park_line_m + 1e-9
    assert ab[:, 1].min() >= beh.park_line_m - 1e-9 and ab[:, 1].max() <= 1.48 - beh.park_line_m + 1e-9
    spots = beh.park_spots()
    assert {tuple(np.round(planner.to_arena(s)[0], 3)) for s, _ in spots} == {
        (0.18, 0.18), (0.82, 0.18), (0.18, 1.30), (0.82, 1.30)}


def test_tiny_cluster_right_next_to_lidar_is_not_a_threat():
    cfg = build(params('practice'), FieldConfig, 'field_')
    pts = box_scan(0.45, 0.30, 0.0, cfg.arena_size_m, cfg.arena_size_y_m)
    near = np.array([[-0.14, 0.05 + 0.01 * k] for k in range(6)])      # 우리 몸 뒤 0.15 m
    robot = np.array([[0.30 + 0.02 * math.cos(a), 0.40 + 0.15 * math.sin(a)]
                      for a in np.linspace(-1.2, 1.2, 12)])             # 0.5 m 앞 상대
    est = estimate_field(np.vstack([pts, near, robot]), cfg)
    assert est.valid
    assert len(est.threats) == 1 and est.threats[0][0] > 0.3


def test_rush_does_not_take_cube_origin_while_launching():
    from mission2.fsm import FsmInput, Mission2Fsm, State
    fsm = Mission2Fsm(FsmConfig(contest_cube=True))
    fsm.start(0.0)
    # 돌진 중 흔들린 위치, 돌진 뒤 실제 위치는 0.4 m 떨어져 있다
    assert fsm.step(FsmInput(now_s=0.2, pose_xy=(0.0, 0.0), cube_xy=(0.6, 0.4), launching=True)) is State.RUSH
    assert fsm.step(FsmInput(now_s=1.0, pose_xy=(0.1, 0.0), cube_xy=(0.6, 0.0))) is State.RUSH
    assert fsm.step(FsmInput(now_s=2.0, pose_xy=(0.2, 0.0), cube_xy=(0.62, 0.02))) is State.RUSH
    # 돌진 뒤 기준에서 정말 움직이면 여전히 알아챈다
    assert fsm.step(FsmInput(now_s=3.0, pose_xy=(0.2, 0.0), cube_xy=(0.6, 0.45))) is State.ROAM
