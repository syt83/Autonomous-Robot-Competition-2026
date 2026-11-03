"""HOLD 빈 곳(behavior_hold_spot: free)과 큐브 포기 안 함(fsm_contest_cube) 시험."""
import math

import pytest

from mission2.behaviors import BehaviorConfig, Behaviors
from mission2.controller import Mission2Controller, Mission2Input
from mission2.free_spot import FreeSpotPlanner
from mission2.fsm import FsmConfig, FsmInput, Mission2Fsm, State
from mission2.tracker import Opponent

# 출발 칸 중심에서 중앙을 보고 출발한 오도메트리 (fsm.py FsmConfig.center_x_m)
CENTER = (1.70, 0.0)


def opp(x, y, vx=0.0, vy=0.0):
    return Opponent(1, x, y, vx, vy, True, 0.0, 10)


def planner(**kw):
    return FreeSpotPlanner(BehaviorConfig(hold_spot='free', **kw))


def observation(**kw):
    base = dict(now_s=1.0, enabled=True, scan_age_s=0.0, clearances_m=(2.0,) * 8,
                boundary_valid=True, boundary_age_s=0.0, boundary_distance_m=1.0,
                boundary_bearing_rad=math.pi)
    base.update(kw)
    return Mission2Input(**base)


# --- 경기장 좌표 ---

def test_arena_frame_matches_park_spot_and_centre():
    p = planner()
    assert p.to_arena((0.35, 0.0))[0] == pytest.approx((0.45, 0.45))
    assert p.center == pytest.approx(CENTER, abs=0.01)
    for spot, _ in BehaviorConfig().park_spots():
        assert p.line_distance(spot)[0] == pytest.approx(0.45)


def test_candidates_stay_inside_lines_and_out_of_the_centre():
    p = planner()
    assert min(p.line_distance(p._grid)) >= 0.45 - 1e-9
    assert min(math.hypot(x - p.center[0], y - p.center[1]) for x, y in p._grid) >= 0.7


# --- 빈 곳 고르기 ---

def test_after_grabbing_in_the_centre_leaves_the_centre_but_not_far():
    p = planner()
    gx, gy = p.plan((1.6, 0.1, 0.0), [], 0.2, 0.8)
    d = math.hypot(gx - p.center[0], gy - p.center[1])
    assert 0.7 <= d <= 1.0


def test_avoids_the_side_where_opponents_are():
    p = planner()
    # 중앙 바로 옆에서 잡았고 왼쪽(+y)에 상대가 있다
    gx, gy = p.plan((1.6, 0.0, 0.0), [opp(1.6, 0.8)], 0.2, 0.8)
    assert gy < 0.0


def test_keeps_goal_unless_clearly_better():
    p = planner()
    first = p.update(0.0, (1.6, 0.1, 0.0), [], 1.0, 0.2, 0.8)
    assert p.update(0.5, (1.6, 0.1, 0.0), [opp(0.0, 1.5)], 1.0, 0.2, 0.8) == first   # 간격 전
    assert p.update(1.5, (1.6, 0.1, 0.0), [], 1.0, 0.2, 0.8) == first                 # 그대로면 유지


def test_opponent_from_the_centre_does_not_push_goal_into_our_corner():
    p = planner()
    me = (1.0, 0.0, math.pi)            # 출발 구석 쪽 빈 곳 (두 선에서 약 0.9 m)
    before = p.line_distance(me[:2])[0]
    goal = p.plan(me, [opp(1.5, 0.0, vx=-0.3)], 0.22, 0.8)
    # 상대 정반대(구석)로 0.3 m 넘게 물러나지 않는다
    assert p.line_distance(goal)[0] > before - 0.3


# --- Behaviors (hold_spot: free) ---

def free_behaviors(**kw):
    return Behaviors(Mission2Controller(), BehaviorConfig(hold_spot='free', **kw))


def test_corner_is_still_the_default():
    assert Behaviors(Mission2Controller()).free is None


def test_free_return_drives_to_planned_spot_then_parks_facing_out():
    b = free_behaviors()
    b.reset_park()
    pose = (1.6, 0.1, 0.0)
    cmd = b.return_to_park(observation(now_s=0.0), pose, ())
    assert cmd.phase.startswith('RETURN')
    goal = b.free.goal
    face = b.free.face(goal)
    at = (goal[0], goal[1], face)
    assert b.return_to_park(observation(now_s=0.1), at, ()).phase == 'RETURN_ARRIVED'
    assert b.at_park
    assert b.park(observation(now_s=0.2), at, ()).phase == 'PARK_WAIT'


def test_free_choose_park_is_always_available():
    b = free_behaviors()
    assert b.choose_park((1.0, 0.0, 0.0), [opp(1.2, 0.0)], 'farthest_corner')


def test_free_escape_moves_away_from_far_threat():
    b = free_behaviors()
    pose = (1.0, 0.0, math.pi)
    cmd = b.escape(observation(now_s=0.0), pose, [opp(1.9, 0.0, vx=-0.3)])
    assert cmd.phase.startswith('ESCAPE_FREE') or cmd.phase == 'ESCAPE_HOLD'


def test_free_escape_shields_from_opponent_about_to_hit():
    b = free_behaviors()
    # 구석 쪽 빈 곳에서 중앙을 보고 있고, 정면(중앙 쪽) 0.4 m에서 상대가 다가온다
    pose = (1.0, 0.0, 0.0)
    cmd = b.escape(observation(now_s=0.0), pose, [opp(1.4, 0.05, vx=-0.3)])
    assert cmd.phase.startswith('ESCAPE_SHIELD')
    heading = b._shield_heading(pose, [opp(1.4, 0.05, vx=-0.3)])
    # 상대 반대쪽(구석, 180도)이 아니라 옆으로 비킨다: 상대 반대 + 중앙 쪽이 서로 상쇄되어 옆 방향
    assert abs(math.cos(heading)) < 0.5


def test_free_config_rejects_bad_values():
    with pytest.raises(ValueError):
        BehaviorConfig(hold_spot='middle')
    with pytest.raises(ValueError):
        BehaviorConfig(free_center_min_m=1.0)      # 중앙과 탈락선 사이에 자리가 없다
    with pytest.raises(ValueError):
        BehaviorConfig(free_w_threat=-1.0)


# --- 큐브 포기 안 함 (fsm_contest_cube) ---

def contest(**cfg):
    fsm = Mission2Fsm(FsmConfig(contest_cube=True, **cfg))
    fsm.start(0.0)
    return fsm


def step(fsm, t, **kw):
    kw.setdefault('pose_xy', (0.0, 0.0))
    return fsm.step(FsmInput(now_s=t, **kw))


def test_contest_rush_ignores_rival_moved_cube_and_timeout():
    fsm = contest()
    assert step(fsm, 1.0, threats_xy=[(1.9, 0.2)]) is State.RUSH
    step(fsm, 1.5, cube_xy=(1.7, 0.0))
    assert step(fsm, 2.0, cube_xy=(1.7, 0.4)) is State.RUSH
    assert step(fsm, 30.0) is State.RUSH
    assert step(fsm, 31.0, gripper='HOLDING') is State.HOLD


def test_contest_still_leaves_rush_on_empty_grasp():
    fsm = contest()
    assert step(fsm, 3.0, capture_failed=True) is State.ROAM


def test_contest_roam_goes_for_cube_next_to_a_robot():
    fsm = contest()
    fsm._go(State.ROAM, 5.0, 'test')
    assert step(fsm, 5.1, cube_xy=(1.0, 0.0), threats_xy=[(1.1, 0.0)]) is State.APPROACH
    # 상대가 먼저 붙어 있어도 물러나지 않는다
    assert step(fsm, 5.2, pose_xy=(0.5, 0.0), cube_xy=(1.0, 0.0), threats_xy=[(1.05, 0.0)]) is State.APPROACH


def test_default_fsm_still_gives_up():
    fsm = Mission2Fsm()
    fsm.start(0.0)
    assert fsm.step(FsmInput(now_s=1.0, pose_xy=(0.0, 0.0), threats_xy=[(1.9, 0.2)])) is State.ROAM
