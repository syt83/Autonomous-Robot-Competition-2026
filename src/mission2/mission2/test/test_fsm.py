"""FSM 상태 전환 시험 (docs/architecture/mission2/fsm.md 3절의 표와 같은 순서)."""
import math

import pytest

from mission2.behaviors import BehaviorConfig, Behaviors
from mission2.controller import Mission2Controller, Mission2Input
from mission2.fsm import FsmConfig, FsmInput, Mission2Fsm, State, to_odom

CENTER = (1.70, 0.0)
START = (0.0, 0.0)


def started(**cfg):
    fsm = Mission2Fsm(FsmConfig(**cfg))
    fsm.start(0.0)
    return fsm


def step(fsm, t, **kw):
    kw.setdefault('pose_xy', START)
    return fsm.step(FsmInput(now_s=t, **kw))


def to_state(fsm, state, t=0.0):
    """시험용으로 원하는 상태로 바로 보낸다."""
    fsm._go(state, t, 'test')
    return fsm


# --- 출발과 RUSH ---

def test_idle_until_started():
    fsm = Mission2Fsm()
    assert fsm.step(FsmInput(now_s=1.0, pose_xy=START, gripper='HOLDING')) is State.IDLE
    fsm.start(2.0)
    assert fsm.state is State.RUSH


def test_rush_keeps_going_with_nobody_near():
    fsm = started()
    for t in (0.1, 2.0, 5.0):
        assert step(fsm, t, threats_xy=[(0.5, 1.2)]) is State.RUSH


def test_rush_to_hold_when_gripper_holds():
    fsm = started()
    assert step(fsm, 4.0, gripper='HOLDING') is State.HOLD


def test_rush_aborts_when_opponent_is_closer_to_cube():
    fsm = started()
    # 큐브(중앙)에서 0.3 m, 우리는 1.7 m
    assert step(fsm, 1.0, threats_xy=[(1.9, 0.2)]) is State.ROAM
    assert '상대가 먼저' in fsm.reason


def test_rush_does_not_abort_for_opponent_farther_than_us():
    fsm = started()
    # 우리가 큐브에서 0.2 m, 상대는 0.45 m
    assert step(fsm, 3.0, pose_xy=(1.5, 0.0), threats_xy=[(1.7, 0.45)]) is State.RUSH


def test_rush_uses_seen_cube_position_over_centre():
    fsm = started()
    step(fsm, 0.5, cube_xy=(1.6, 0.2))
    # 상대가 중앙 근처지만 실제 큐브에서는 0.55 m 떨어져 있다
    assert step(fsm, 1.0, cube_xy=(1.6, 0.2), threats_xy=[(2.0, -0.2)]) is State.RUSH


def test_rush_aborts_when_cube_moves_away():
    fsm = started()
    step(fsm, 0.5, cube_xy=(1.7, 0.0))
    assert step(fsm, 1.0, cube_xy=(1.7, 0.35)) is State.ROAM
    assert '움직임' in fsm.reason


def test_rush_times_out():
    fsm = started(rush_timeout_s=15.0)
    assert step(fsm, 14.9) is State.RUSH
    assert step(fsm, 15.0) is State.ROAM


def test_rush_to_roam_on_empty_grasp():
    fsm = started()
    assert step(fsm, 6.0, capture_failed=True) is State.ROAM


def test_rush_ignores_rivals_while_creeping_onto_cube():
    fsm = started()
    assert step(fsm, 6.0, pose_xy=(1.5, 0.0), approach_committed=True,
                threats_xy=[(1.75, 0.1)]) is State.RUSH


# --- HOLD ---

@pytest.mark.parametrize('gripper', ['LOST', 'EMPTY', 'OPEN'])
def test_hold_to_roam_when_cube_is_gone(gripper):
    fsm = to_state(started(), State.HOLD)
    assert step(fsm, 10.0, gripper=gripper) is State.ROAM


@pytest.mark.parametrize('gripper', [None, 'MOVING', 'UNKNOWN', 'HOLDING'])
def test_hold_stays_on_unknown_gripper_state(gripper):
    fsm = to_state(started(), State.HOLD)
    assert step(fsm, 10.0, gripper=gripper) is State.HOLD


# --- ROAM, SCAN ---

def test_roam_to_approach_when_cube_is_free():
    fsm = to_state(started(), State.ROAM)
    assert step(fsm, 20.0, cube_xy=CENTER, threats_xy=[(0.5, 1.5)]) is State.APPROACH


def test_roam_ignores_cube_with_robot_next_to_it():
    fsm = to_state(started(), State.ROAM)
    # 큐브 옆 0.3 m에 상대 (상대가 들고 있을 수도 있다). 우리 근처에도 상대가 있어 SCAN도 안 한다
    assert step(fsm, 20.0, cube_xy=CENTER, threats_xy=[(1.7, 0.3), (0.5, 0.0)]) is State.ROAM


def test_roam_to_scan_only_when_quiet():
    fsm = to_state(started(), State.ROAM)
    assert step(fsm, 20.0, threats_xy=[(0.6, 0.0)]) is State.ROAM
    assert step(fsm, 20.1, threats_xy=[(1.2, 0.0)]) is State.SCAN


def test_scan_to_roam_when_done_and_waits_interval():
    fsm = to_state(started(scan_interval_s=8.0), State.ROAM)
    assert step(fsm, 20.0) is State.SCAN
    assert step(fsm, 24.0, scan_done=True) is State.ROAM
    assert step(fsm, 30.0) is State.ROAM          # 끝난 지 6초
    assert step(fsm, 32.0) is State.SCAN          # 8초


def test_scan_breaks_off_when_opponent_comes():
    fsm = to_state(started(), State.SCAN)
    assert step(fsm, 21.0, threats_xy=[(0.7, 0.0)]) is State.ROAM


def test_scan_to_approach_when_cube_is_free():
    fsm = to_state(started(), State.SCAN)
    assert step(fsm, 21.0, cube_xy=CENTER) is State.APPROACH


# --- APPROACH ---

def test_approach_to_hold():
    fsm = to_state(started(), State.APPROACH)
    assert step(fsm, 30.0, gripper='HOLDING') is State.HOLD


def test_approach_to_roam_on_empty_grasp():
    fsm = to_state(started(), State.APPROACH)
    assert step(fsm, 30.0, capture_failed=True) is State.ROAM


def test_approach_to_roam_when_opponent_reaches_cube_first():
    fsm = to_state(started(), State.APPROACH)
    assert step(fsm, 30.0, pose_xy=(0.8, 0.0), cube_xy=CENTER, threats_xy=[(1.8, 0.2)]) is State.ROAM


def test_approach_keeps_cube_briefly_out_of_view():
    fsm = to_state(started(approach_lost_s=2.0), State.APPROACH, t=30.0)
    step(fsm, 30.0, cube_xy=CENTER)
    assert step(fsm, 31.5) is State.APPROACH
    assert step(fsm, 32.1) is State.ROAM


def test_approach_ignores_lost_view_while_creeping():
    fsm = to_state(started(), State.APPROACH, t=30.0)
    step(fsm, 30.0, cube_xy=CENTER)
    assert step(fsm, 35.0, approach_committed=True) is State.APPROACH


def test_history_records_every_transition():
    fsm = started()
    step(fsm, 1.0, threats_xy=[(1.8, 0.1)])
    step(fsm, 2.0)
    assert [(h.source, h.target) for h in fsm.history] == [
        (State.IDLE, State.RUSH), (State.RUSH, State.ROAM), (State.ROAM, State.SCAN)]


def test_config_rejects_bad_values():
    with pytest.raises(ValueError):
        FsmConfig(rush_timeout_s=0.0)


def test_to_odom_rotates_robot_frame():
    x, y = to_odom((1.0, 1.0, math.pi / 2), 0.5, 0.0)
    assert x == pytest.approx(1.0) and y == pytest.approx(1.5)


# --- 안전 규칙과 동작 ---

def observation(**kw):
    base = dict(now_s=1.0, enabled=True, scan_age_s=0.0, clearances_m=(2.0,) * 8,
                boundary_valid=True, boundary_age_s=0.0, boundary_distance_m=1.0,
                boundary_bearing_rad=math.pi)
    base.update(kw)
    return Mission2Input(**base)


def test_override_is_none_when_safe():
    assert Mission2Controller().override(observation()) is None


@pytest.mark.parametrize('kw, phase', [
    (dict(scan_age_s=5.0), 'SAFE_STOP'),
    (dict(boundary_distance_m=0.2, boundary_bearing_rad=0.0), 'EDGE_ESCAPE'),
    (dict(threats=((0.4, 0.0),)), 'AVOID_MOVE'),
])
def test_override_priority_rules(kw, phase):
    assert Mission2Controller().override(observation(**kw)).phase == phase


def test_edge_beats_avoid():
    command = Mission2Controller().override(observation(
        boundary_distance_m=0.2, boundary_bearing_rad=0.0, threats=((0.4, math.pi / 2),)))
    assert command.phase == 'EDGE_ESCAPE'


def test_rush_drives_at_rush_speed_beyond_max_speed():
    controller = Mission2Controller()
    behaviors = Behaviors(controller, BehaviorConfig(rush_speed_mps=0.26))
    command = behaviors.rush(observation(), (0.0, 0.0, 0.0), CENTER)
    assert command.phase == 'RUSH'
    assert command.linear_mps == pytest.approx(0.26)
    assert command.linear_mps > controller.cfg.max_speed_mps


def test_scan_finishes_after_full_turn():
    behaviors = Behaviors(Mission2Controller())
    behaviors.start_scan()
    yaw = 0.0
    for _ in range(40):
        command = behaviors.scan(observation(), (0.0, 0.0, yaw))
        if behaviors.scan_done:
            break
        yaw += 0.2
    assert behaviors.scan_done and command.phase == 'SCAN_DONE'
    assert 6.2 < yaw < 6.8


def test_scan_aborts_next_to_obstacle():
    behaviors = Behaviors(Mission2Controller())
    behaviors.start_scan()
    behaviors.scan(observation(clearances_m=(0.2,) + (2.0,) * 7), (0.0, 0.0, 0.0))
    assert behaviors.scan_done


# --- HOLD: RETURN → PARK → ESCAPE ---

from mission2.fsm import HoldPhase  # noqa: E402
from mission2.tracker import Opponent  # noqa: E402

PARK = (0.35, 0.0)


def opp(x, y, vx=0.0, vy=0.0):
    return Opponent(1, x, y, vx, vy, True, 0.0, 10)


def holding():
    fsm = to_state(started(), State.HOLD, t=10.0)
    assert fsm.hold_phase is HoldPhase.RETURN
    return fsm


def test_hold_starts_by_returning_then_parks():
    fsm = holding()
    assert step(fsm, 11.0, pose_xy=(1.0, 0.0)) is State.HOLD and fsm.hold_phase is HoldPhase.RETURN
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    assert fsm.hold_phase is HoldPhase.PARK


def test_park_goes_back_to_return_when_pushed_off():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    step(fsm, 15.0, pose_xy=(0.6, 0.0), at_park=False)
    assert fsm.hold_phase is HoldPhase.RETURN


def test_park_escapes_from_approaching_opponent():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    # 0.7 m 앞에서 0.3 m/s로 다가옴
    step(fsm, 15.0, pose_xy=PARK, at_park=True, opponents=[opp(1.05, 0.0, vx=-0.3)])
    assert fsm.state is State.HOLD and fsm.hold_phase is HoldPhase.ESCAPE


def test_park_ignores_still_opponent_outside_contact_range():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    step(fsm, 15.0, pose_xy=PARK, at_park=True, opponents=[opp(1.05, 0.0)])
    assert fsm.hold_phase is HoldPhase.PARK


def test_park_escapes_from_opponent_right_next_to_us():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    step(fsm, 15.0, pose_xy=PARK, at_park=True, opponents=[opp(0.75, 0.0)])
    assert fsm.hold_phase is HoldPhase.ESCAPE


def test_park_ignores_opponent_passing_by():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    # 0.78 m 거리에서 다가오지만 옆 0.6 m로 지나간다
    step(fsm, 15.0, pose_xy=PARK, at_park=True, opponents=[opp(0.85, 0.6, vx=-0.35)])
    assert fsm.hold_phase is HoldPhase.PARK


def test_park_escapes_early_from_opponent_heading_at_us():
    fsm = holding()
    step(fsm, 14.0, pose_xy=PARK, at_park=True)
    # 1.2 m 밖이지만 곧장 온다 (2.5초 안에 닿음)
    step(fsm, 15.0, pose_xy=PARK, at_park=True, opponents=[opp(1.55, 0.0, vx=-0.5)])
    assert fsm.hold_phase is HoldPhase.ESCAPE


def test_return_also_escapes():
    fsm = holding()
    step(fsm, 11.0, pose_xy=(1.0, 0.0), opponents=[opp(1.5, 0.0, vx=-0.4)])
    assert fsm.hold_phase is HoldPhase.ESCAPE


def test_escape_returns_after_opponents_stay_away():
    fsm = holding()
    step(fsm, 11.0, pose_xy=(1.0, 0.0), opponents=[opp(1.4, 0.0, vx=-0.4)])
    assert fsm.hold_phase is HoldPhase.ESCAPE
    step(fsm, 12.0, pose_xy=(1.0, 1.0), opponents=[opp(2.5, 1.0)])     # 1.5 m: 멀어짐 시작
    step(fsm, 13.5, pose_xy=(1.0, 1.0), opponents=[opp(2.5, 1.0)])
    assert fsm.hold_phase is HoldPhase.ESCAPE
    step(fsm, 14.1, pose_xy=(1.0, 1.0), opponents=[opp(2.5, 1.0)])     # 2초 넘음
    assert fsm.hold_phase is HoldPhase.RETURN


def test_escape_clear_timer_restarts_when_opponent_comes_back():
    fsm = holding()
    step(fsm, 11.0, pose_xy=(1.0, 0.0), opponents=[opp(1.4, 0.0, vx=-0.4)])
    step(fsm, 12.0, pose_xy=(1.0, 1.0))
    step(fsm, 13.0, pose_xy=(1.0, 1.0), opponents=[opp(1.4, 1.0)])     # 0.4 m: 다시 붙음
    step(fsm, 14.5, pose_xy=(1.0, 1.0))
    assert fsm.hold_phase is HoldPhase.ESCAPE


def test_escape_keeps_going_when_return_is_disabled():
    fsm = Mission2Fsm(FsmConfig(after_escape='roam'))
    fsm.start(0.0)
    to_state(fsm, State.HOLD, t=10.0)
    step(fsm, 11.0, pose_xy=(1.0, 0.0), opponents=[opp(1.4, 0.0, vx=-0.4)])
    step(fsm, 20.0, pose_xy=(1.0, 1.0))
    assert fsm.hold_phase is HoldPhase.ESCAPE


def test_cube_lost_during_escape_goes_to_roam():
    fsm = holding()
    step(fsm, 11.0, pose_xy=(1.0, 0.0), opponents=[opp(1.4, 0.0, vx=-0.4)])
    assert step(fsm, 12.0, gripper='LOST') is State.ROAM
    assert fsm.hold_phase is None


# --- 대기 자리 동작 ---

def park_obs(lines=(), **kw):
    if lines:
        d, b = min(lines)
        kw.setdefault('boundary_distance_m', d)
        kw.setdefault('boundary_bearing_rad', b)
    return observation(boundary_all_round=bool(lines), boundary_lines=tuple(lines), **kw)


def test_park_target_uses_odometry_when_far():
    b = Behaviors(Mission2Controller())
    (tx, ty), face = b.park_target(park_obs(), (1.35, 0.0, 0.0))
    assert (tx, ty) == pytest.approx((-1.0, 0.0)) and abs(face) == pytest.approx(math.pi)
    assert b.park_source == 'odom'


def test_park_target_uses_lidar_lines_near_the_corner():
    b = Behaviors(Mission2Controller(), BehaviorConfig(park_line_m=0.45))
    # 뒤쪽 탈락선 0.55 m, 오른쪽 탈락선 0.50 m → 대기 자리는 뒤로 0.10, 오른쪽으로 0.05
    lines = [(0.55, math.pi), (0.50, -math.pi / 2), (2.6, 0.0), (2.6, math.pi / 2)]
    (tx, ty), face = b.park_target(park_obs(lines), (0.3, 0.05, 0.0))
    assert b.park_source == 'lidar'
    assert (tx, ty) == pytest.approx((-0.10, -0.05), abs=1e-9)
    assert face == pytest.approx(-3 * math.pi / 4)                     # 두 선 사이 구석


def test_park_target_skips_parallel_camera_point():
    b = Behaviors(Mission2Controller())
    # 카메라 점(0.52 m, 거의 같은 방향)이 섞여도 수직인 두 선을 고른다
    lines = [(0.50, -math.pi / 2), (0.52, -math.pi / 2 + 0.05), (0.55, math.pi)]
    (tx, ty), _ = b.park_target(park_obs(lines), (0.3, 0.05, 0.0))
    assert (tx, ty) == pytest.approx((-0.10, -0.05), abs=1e-9)


def test_return_drives_toward_park_even_near_a_line():
    controller = Mission2Controller()
    b = Behaviors(controller)
    # 대기 자리가 앞 0.3 m, 앞쪽 탈락선 0.5 m (edge_recover 0.55 안이라 drive_toward는 이 방향을 막는다)
    obs = park_obs([(0.5, 0.0)])
    pose = (0.05, 0.0, 0.0)
    command = b.return_to_park(obs, pose)
    assert command.phase == 'RETURN' and command.linear_mps > 0.0
    assert controller.drive_toward(obs, 0.0, 0.2, 'X', '').linear_mps == 0.0


def test_return_arrives_then_park_turns_to_corner_and_waits():
    b = Behaviors(Mission2Controller())
    obs = park_obs()
    assert b.return_to_park(obs, (0.33, 0.0, 0.0)).phase == 'RETURN_ARRIVED' and b.at_park
    assert b.park(obs, (0.33, 0.0, 0.0)).phase == 'PARK_TURN'
    assert b.park(obs, (0.33, 0.0, math.radians(175))).phase == 'PARK_WAIT'


def test_park_reports_being_pushed_off():
    b = Behaviors(Mission2Controller())
    obs = park_obs()
    b.return_to_park(obs, (0.35, 0.0, math.pi))
    assert b.park(obs, (0.45, 0.0, math.pi)).phase == 'PARK_WAIT'       # 0.10 m: 아직 대기 (park_leave 0.15)
    assert b.park(obs, (0.55, 0.0, math.pi)).phase == 'PARK_LEFT' and not b.at_park


def test_return_stops_when_blocked():
    b = Behaviors(Mission2Controller())
    obs = park_obs(clearances_m=(0.2,) + (2.0,) * 7)
    assert b.return_to_park(obs, (0.0, 0.0, 0.0)).phase == 'RETURN_BLOCKED'



# --- 출발 돌진 ---

def test_launch_turns_at_full_rate_then_drives_at_full_speed():
    b = Behaviors(Mission2Controller())
    b.start_launch(0.0)
    turn = b.launch((0.0, 0.0, math.pi / 2.0), CENTER, 0.1)       # 중앙이 오른쪽 90도
    assert turn.phase == 'LAUNCH_TURN' and turn.linear_mps == 0.0
    assert turn.angular_rps == pytest.approx(-b.cfg.launch_turn_rps)
    go = b.launch((0.0, 0.0, 0.0), CENTER, 1.0)
    assert go.phase == 'LAUNCH' and go.linear_mps == pytest.approx(b.cfg.rush_speed_mps)


def test_launch_ends_after_distance_or_timeout():
    b = Behaviors(Mission2Controller())
    b.start_launch(0.0)
    assert b.launch((0.0, 0.0, 0.0), CENTER, 0.1) is not None
    assert b.launch((0.49, 0.0, 0.0), CENTER, 1.9) is not None
    assert b.launch((0.5, 0.0, 0.0), CENTER, 2.0) is None and not b.launching
    b.start_launch(10.0)
    b.launch((0.0, 0.0, 0.0), CENTER, 10.1)
    assert b.launch((0.1, 0.0, 0.0), CENTER, 14.0) is None


def test_launch_does_nothing_unless_started():
    assert Behaviors(Mission2Controller()).launch((0.0, 0.0, 0.0), CENTER, 0.0) is None


# --- APPROACH 대치 탈출 ---

CUBE = (1.0, 0.0)


def approaching(**cfg):
    fsm = started(contest_cube=True, **cfg)
    return to_state(fsm, State.APPROACH, t=10.0)


def test_approach_backs_off_when_stuck_in_front_of_a_holder():
    fsm = approaching()
    for t in range(10, 18):
        assert step(fsm, float(t), pose_xy=(0.4, 0.0), cube_xy=CUBE) is State.APPROACH
    assert step(fsm, 18.0, pose_xy=(0.4, 0.0), cube_xy=CUBE) is State.ROAM
    assert '진전 없음' in fsm.reason


def test_approach_keeps_going_while_getting_closer():
    fsm = approaching()
    for i in range(20):                     # 2초마다 0.15 m씩 다가감
        assert step(fsm, 10.0 + i, pose_xy=(0.15 * (i // 2) - 2.0, 0.0), cube_xy=CUBE) is State.APPROACH


def test_approach_does_not_stall_out_while_creeping():
    fsm = approaching()
    for t in range(10, 30):
        assert step(fsm, float(t), pose_xy=(0.88, 0.0), cube_xy=CUBE, approach_committed=True) is State.APPROACH
    # 서행이 끝나 다시 정렬해도 바로 끊지 않는다
    assert step(fsm, 30.0, pose_xy=(0.88, 0.0), cube_xy=CUBE) is State.APPROACH


def test_after_backing_off_the_cube_is_ignored_for_a_while():
    fsm = approaching()
    step(fsm, 10.0, pose_xy=(0.4, 0.0), cube_xy=CUBE)
    step(fsm, 18.0, pose_xy=(0.4, 0.0), cube_xy=CUBE)
    assert fsm.state is State.ROAM
    assert step(fsm, 27.0, pose_xy=(0.0, 0.0), cube_xy=CUBE, threats_xy=[(0.5, 0.5)]) is State.ROAM
    assert step(fsm, 28.1, pose_xy=(0.0, 0.0), cube_xy=CUBE, threats_xy=[(0.5, 0.5)]) is State.APPROACH


def test_relative_to_puts_start_pose_at_origin_facing_centre():
    # 2026-11-04 대회: ready 뒤 로봇을 169도 돌려 놓아 오도메트리 yaw 169도에서 출발했다.
    # 출발 자세를 기준으로 바꾸면 원점에서 +x(중앙)를 본다
    from mission2.fsm import relative_to
    anchor = (0.0, 0.0, math.radians(169.4))
    x, y, yaw = relative_to(anchor, anchor)
    assert abs(x) < 1e-9 and abs(y) < 1e-9 and abs(yaw) < 1e-9
    # 출발 자세 정면으로 0.5 m 가면 기준 좌표로 (0.5, 0)
    fx, fy = 0.5 * math.cos(anchor[2]), 0.5 * math.sin(anchor[2])
    x, y, yaw = relative_to((fx, fy, anchor[2]), anchor)
    assert abs(x - 0.5) < 1e-9 and abs(y) < 1e-9


def test_relative_to_without_anchor_is_identity():
    from mission2.fsm import relative_to
    assert relative_to((1.0, 2.0, 0.3), None) == (1.0, 2.0, 0.3)
