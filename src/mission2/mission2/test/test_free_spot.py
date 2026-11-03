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


def test_contest_rush_ignores_rival_near_cube():
    fsm = contest()
    assert step(fsm, 1.0, threats_xy=[(1.9, 0.2)]) is State.RUSH
    assert step(fsm, 2.0, gripper='HOLDING') is State.HOLD


def test_contest_rush_still_hands_over_to_roam_when_cube_is_carried_off():
    # 큐브가 안 보이는 채 중앙으로만 돌진하지 않게 (경기 시뮬레이션에서 5분 내내 RUSH에 갇혔다)
    fsm = contest()
    step(fsm, 1.5, cube_xy=(1.7, 0.0))
    assert step(fsm, 2.0, cube_xy=(1.7, 0.4)) is State.ROAM
    # 큐브가 보이면 상대가 들고 있어도 바로 다시 간다
    assert step(fsm, 2.1, cube_xy=(1.7, 0.4), threats_xy=[(1.7, 0.6)]) is State.APPROACH


def test_contest_rush_times_out_to_roam():
    fsm = contest(rush_timeout_s=15.0)
    assert step(fsm, 15.0) is State.ROAM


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


# --- ROAM 감시 자리 ---

def test_roam_moves_to_a_watch_spot_near_the_cube():
    b = Behaviors(Mission2Controller())
    pose = (0.0, 0.0, 0.0)                       # 출발 자리, 큐브(중앙)는 1.7 m 앞
    cmd = b.roam(observation(now_s=0.0), pose, CENTER)
    assert cmd.phase in ('ROAM_MOVE', 'ROAM_TURN')
    gx, gy = b.roam_spot.goal
    assert math.hypot(gx - CENTER[0], gy - CENTER[1]) == pytest.approx(0.9, abs=0.2)


def test_roam_watches_the_cube_once_there():
    b = Behaviors(Mission2Controller())
    b.roam(observation(now_s=0.0), (0.0, 0.0, 0.0), CENTER)
    gx, gy = b.roam_spot.goal
    look = math.atan2(CENTER[1] - gy, CENTER[0] - gx)
    cmd = b.roam(observation(now_s=0.1), (gx, gy, look), CENTER)
    assert cmd.phase == 'ROAM_WATCH' and cmd.linear_mps == 0.0 and cmd.angular_rps == 0.0


def test_roam_watches_last_seen_cube_instead_of_centre():
    b = Behaviors(Mission2Controller())
    cube = (1.2, 0.9)
    b.roam(observation(now_s=0.0), (0.0, 0.0, 0.0), CENTER, (), cube)
    gx, gy = b.roam_spot.goal
    assert math.hypot(gx - cube[0], gy - cube[1]) == pytest.approx(0.9, abs=0.25)


def test_roam_moves_away_from_robot_at_watch_spot():
    b = Behaviors(Mission2Controller())
    first = b.roam_spot.plan((0.0, 0.0, 0.0), [], 0.2, 0.8, watch=CENTER)
    b.roam_spot.reset()
    # 그 감시 자리에 상대가 서 있다
    other = b.roam_spot.plan((0.0, 0.0, 0.0), [opp(*first)], 0.2, 0.8, watch=CENTER)
    assert math.hypot(other[0] - first[0], other[1] - first[1]) > 0.25


# --- AVOID: 다가오는 로봇만 ---

from mission2.controller import Mission2Config  # noqa: E402
from mission2.tracker import avoid_flags  # noqa: E402


def test_avoid_flags_skip_still_and_receding_robots():
    here = (0.0, 0.0)
    points = [(0.5, 0.0), (0.0, 0.5), (-0.5, 0.0), (0.0, -0.5)]
    opponents = [opp(0.5, 0.0, vx=-0.3),        # 다가옴
                 opp(0.0, 0.5),                 # 멈춤
                 opp(-0.5, 0.0, vx=-0.3)]       # 멀어짐
    # 넷째 점은 짝지을 확정 상대가 없다 (막 나타남) → 피한다
    assert avoid_flags(points, opponents, here, 0.1, 0.35) == (True, False, False, True)


def test_avoid_ignores_still_robot_when_approaching_only():
    ctrl = Mission2Controller(Mission2Config(avoid_approaching_only=True))
    still = observation(threats=((0.4, 0.0),), avoid_threats=())
    assert ctrl.override(still) is None
    coming = observation(threats=((0.4, 0.0),), avoid_threats=((0.4, 0.0),))
    assert ctrl.override(coming).phase.startswith('AVOID')


def test_avoid_uses_all_threats_without_filter():
    ctrl = Mission2Controller()
    assert ctrl.override(observation(threats=((0.4, 0.0),))).phase.startswith('AVOID')


def test_rush_timeout_does_not_cut_creep():
    for cfg in (dict(), dict(contest_cube=True)):
        fsm = Mission2Fsm(FsmConfig(rush_timeout_s=15.0, **cfg))
        fsm.start(0.0)
        assert step(fsm, 15.5, approach_committed=True) is State.RUSH
        assert step(fsm, 16.0, approach_committed=True, cube_xy=(1.7, 0.5)) is State.RUSH
        assert step(fsm, 16.5) is State.ROAM



def test_shield_backs_away_turning_the_cube_away_from_opponent_in_front():
    # 상대가 왼쪽 앞(약 25도) 0.4 m에서 다가오고, 비키는 방향은 뒤쪽이다
    b = free_behaviors()
    cmd = b.escape(observation(now_s=0.0), (0.6, 0.0, math.pi), [opp(0.24, -0.17, vx=0.3)])
    assert cmd.phase == 'ESCAPE_SHIELD_BACK_TURN'
    assert cmd.linear_mps < 0.0                                       # 후진하면서
    assert cmd.angular_rps == pytest.approx(-b.cfg.free_shield_turn_rps)  # 상대(왼쪽) 반대인 오른쪽으로 돈다


def test_shield_turns_the_other_way_for_opponent_on_the_right():
    b = free_behaviors()
    cmd = b.escape(observation(now_s=0.0), (0.6, 0.0, math.pi), [opp(0.24, 0.17, vx=0.3)])
    assert cmd.phase == 'ESCAPE_SHIELD_BACK_TURN'
    assert cmd.angular_rps == pytest.approx(b.cfg.free_shield_turn_rps)


def test_shield_from_behind_does_not_use_the_turning_back_off():
    b = free_behaviors()
    cmd = b.escape(observation(now_s=0.0), (1.0, 0.0, 0.0), [opp(0.6, 0.05, vx=0.3)])   # 뒤에서 다가옴
    assert cmd.phase.startswith('ESCAPE_SHIELD') and cmd.phase != 'ESCAPE_SHIELD_BACK_TURN'


# --- 큐브 감추기 (등 돌리기) ---

def test_park_turns_its_back_to_a_nearby_opponent():
    b = free_behaviors()
    b.reset_park()
    b.return_to_park(observation(now_s=0.0), (1.6, 0.1, 0.0), ())
    goal = b.free.goal
    at = (goal[0], goal[1], b.free.face(goal))
    b.return_to_park(observation(now_s=0.1), at, ())
    # 상대가 바로 앞 1 m에 섰다: 등을 돌려야 하므로 크게 돈다
    o = opp(goal[0] + 1.0 * math.cos(at[2]), goal[1] + 1.0 * math.sin(at[2]))
    cmd = b.park(observation(now_s=0.2), at, [o])
    assert cmd.phase == 'PARK_TURN'
    # 등을 돌린 뒤에는 기다린다
    away = math.atan2(goal[1] - o.y, goal[0] - o.x)
    assert b.park(observation(now_s=0.3), (goal[0], goal[1], away), [o]).phase == 'PARK_WAIT'


def test_free_escape_turns_to_drive_forward_instead_of_showing_the_cube():
    b = free_behaviors()
    pose = (1.0, 0.0, 0.0)
    b.free.goal = (0.4, 0.0)                     # 빈 곳이 뒤쪽
    b.free._planned_at = 1e9                     # 다시 고르지 않게
    cmd = b.escape(observation(now_s=0.0), pose, [opp(1.9, 0.0)])   # 상대는 앞 0.9 m, 멈춰 있음
    assert cmd.phase == 'ESCAPE_FREE_TURN' and cmd.linear_mps == 0.0


def test_free_escape_backs_off_when_opponent_is_too_close_to_turn():
    b = free_behaviors()
    pose = (1.0, 0.0, 0.0)
    b.free.goal = (0.4, 0.0)
    b.free._planned_at = 1e9
    cmd = b.escape(observation(now_s=0.0), pose, [opp(1.5, 0.0)])   # 0.5 m: 돌 시간이 없다
    assert cmd.phase != 'ESCAPE_FREE_TURN'
