import math
from types import SimpleNamespace

from cube_perception.approach import (
    CUBE_NONE,
    CUBE_TRACKING,
    Approach,
    ApproachConfig,
    scan_points,
)

DT = 0.05


def see(cube_xy, pose, fov_deg=27.0, near_m=0.18):
    """카메라 흉내: 큐브가 시야 안이고 near_m보다 멀면 TRACKING, 아니면 NONE."""
    px, py, yaw = pose
    dx, dy = cube_xy[0] - px, cube_xy[1] - py
    x = dx * math.cos(yaw) + dy * math.sin(yaw)
    y = -dx * math.sin(yaw) + dy * math.cos(yaw)
    if x < near_m or abs(math.degrees(math.atan2(y, x))) > fov_deg:
        return SimpleNamespace(state=CUBE_NONE, x=0.0, y=0.0, confidence=0.0)
    return SimpleNamespace(state=CUBE_TRACKING, x=x, y=y, confidence=1.0)


def run(cube_xy, pose=(0.0, 0.0, 0.0), points=(), steps=600, cfg=None):
    captured = []
    ap = Approach(cfg or ApproachConfig(), on_captured=lambda: captured.append(True))
    ap.start()
    phases = []
    for i in range(steps):
        cmd = ap.step(see(cube_xy, pose), pose, list(points), i * DT)
        phases.append(ap.phase)
        if cmd is not None:
            x, y, yaw = pose
            pose = (x + cmd.linear * math.cos(yaw) * DT, y + cmd.linear * math.sin(yaw) * DT,
                    yaw + cmd.angular * DT)
        if captured and not ap.finished:
            ap.finish()  # 노드가 그리퍼를 닫고 복귀를 요청한 것으로 본다
        if ap.phase == 'DONE':
            break
    return ap, pose, phases, captured


def test_far_cube_is_ignored():
    ap = Approach(ApproachConfig())
    ap.start()
    far = SimpleNamespace(state=CUBE_TRACKING, x=2.0, y=0.0, confidence=1.0)
    assert ap.step(far, (0, 0, 0), [], 0.0) is None
    assert ap.phase == 'SEARCH'


def test_idle_until_started():
    ap = Approach(ApproachConfig())
    cube = SimpleNamespace(state=CUBE_TRACKING, x=0.5, y=0.0, confidence=1.0)
    assert ap.step(cube, (0, 0, 0), [], 0.0) is None


def test_reaches_side_cube_and_captures():
    cube = (0.8, 0.3)
    ap, pose, phases, captured = run(cube)
    assert ap.phase == 'DONE' and captured == [True]
    assert 'ALIGN' in phases and 'APPROACH' in phases and 'CREEP' in phases
    # 서행이 끝난 자리에서 큐브는 로봇 정면 가까이에 있다
    x, y, yaw = pose
    dx, dy = cube[0] - x, cube[1] - y
    fwd = dx * math.cos(yaw) + dy * math.sin(yaw)
    side = -dx * math.sin(yaw) + dy * math.cos(yaw)
    assert abs(side) < 0.03 and -0.05 < fwd < 0.10


def test_keeps_going_when_camera_loses_cube_up_close():
    # near_m 안에서는 카메라가 못 보지만 저장한 위치로 서행까지 간다
    ap, _, phases, captured = run((0.6, 0.0))
    assert captured == [True] and 'CREEP' in phases


def test_obstacle_in_front_hands_back_to_navigation():
    wall = [(0.4, y / 100) for y in range(-10, 11)]  # 큐브(0.9 m)보다 앞의 벽
    ap = Approach(ApproachConfig())
    ap.start()
    cube = SimpleNamespace(state=CUBE_TRACKING, x=0.9, y=0.0, confidence=1.0)
    cmd = ap.step(cube, (0, 0, 0), wall, 0.0)
    assert ap.phase == 'SEARCH' and cmd.linear == 0.0
    # 잠시 동안은 다시 잡지 않는다
    assert ap.step(cube, (0, 0, 0), [], 1.0) is None


def test_lost_cube_returns_to_search():
    cfg = ApproachConfig(memory_s=1.0)
    ap = Approach(cfg)
    ap.start()
    seen = SimpleNamespace(state=CUBE_TRACKING, x=0.9, y=0.4, confidence=1.0)
    gone = SimpleNamespace(state=CUBE_NONE, x=0.0, y=0.0, confidence=0.0)
    ap.step(seen, (0, 0, 0), [], 0.0)
    assert ap.phase == 'ALIGN'
    ap.step(gone, (0, 0, 0), [], 2.0)
    assert ap.phase == 'SEARCH'


def test_scan_points_follow_drive_yaml_convention():
    # scan_yaw 180, direction -1: 스캔 각도 0의 점은 로봇 뒤
    pts = scan_points([1.0, 0.05, float('inf')], 0.0, math.pi / 2, 0.0, 180.0, -1.0, 0.12)
    assert len(pts) == 1
    assert abs(pts[0][0] + 1.0) < 1e-9 and abs(pts[0][1]) < 1e-9


def test_captured_holds_until_finish_or_timeout():
    cfg = ApproachConfig(captured_hold_s=0.5, captured_timeout_s=6.0)
    ap = Approach(cfg)
    ap.start()
    ap._set('CAPTURED', 0.0)
    assert ap.step(None, (0, 0, 0), [], 3.0).linear == 0.0  # 그리퍼가 닫히는 동안 제어를 쥐고 정지
    ap.finish()
    assert ap.step(None, (0, 0, 0), [], 3.1) is None and ap.phase == 'DONE'
    ap2 = Approach(cfg)
    ap2.start()
    ap2._set('CAPTURED', 0.0)
    assert ap2.step(None, (0, 0, 0), [], 6.5) is None and ap2.reason == '확보 처리 시간 초과'


def test_missed_goes_back_to_search_after_retry():
    ap = Approach(ApproachConfig(retry_s=3.0))
    ap.start()
    ap._set('CAPTURED', 0.0)
    ap.missed(1.0)
    assert ap.phase == 'SEARCH' and ap.cube_odom is None
    near = SimpleNamespace(state=CUBE_TRACKING, x=0.5, y=0.0, confidence=1.0)
    assert ap.step(near, (0, 0, 0), [], 2.0) is None          # 3초 동안은 다시 잡지 않는다
    assert ap.step(near, (0, 0, 0), [], 4.5) is not None and ap.phase in ('ALIGN', 'APPROACH')


def test_fast_approach_still_slows_down_for_the_last_part():
    # 2026-10-29: 주행 속도(0.24)로 다가가고 서행 단계도 빠르게 가되, 마지막 creep_final_m은 creep_speed로 들어간다.
    cfg = ApproachConfig(fast_speed=0.24, slow_speed=0.24, creep_start_m=0.25, creep_speed=0.05,
                         creep_fast_speed=0.24, creep_final_m=0.10, creep_distance_m=0.24)
    captured = []
    ap = Approach(cfg, on_captured=lambda: captured.append(True))
    ap.start()
    pose, speeds, t = (0.0, 0.0, 0.0), [], 0.0
    cube = (0.9, 0.1)
    while not captured and t < 20.0:
        cmd = ap.step(see(cube, pose), pose, [], t)
        if cmd is not None:
            if ap.phase == 'CREEP':
                sx, sy = ap.creep_from
                speeds.append((ap.creep_len - math.hypot(pose[0] - sx, pose[1] - sy), cmd.linear))
            x, y, yaw = pose
            pose = (x + cmd.linear * math.cos(yaw) * DT, y + cmd.linear * math.sin(yaw) * DT, yaw + cmd.angular * DT)
        t += DT
    assert captured
    assert t < 7.0                                                         # 예전 설정은 약 11초
    assert max(v for left, v in speeds if left > 0.11) == 0.24             # 서행 앞부분은 빠르게
    assert all(v == 0.05 for left, v in speeds if left <= 0.10)            # 마지막 10 cm는 천천히
    x, y, yaw = pose
    fwd = (cube[0] - x) * math.cos(yaw) + (cube[1] - y) * math.sin(yaw)
    assert -0.05 < fwd < 0.10                                              # 잡는 자리는 예전 시험과 같은 범위


def test_camera_latency_is_compensated_when_remembering_the_cube():
    # 촬영 뒤 cam_latency_s 동안 로봇이 간 만큼 큐브가 더 앞에 있다고 저장되지 않게, 촬영 순간 자세로 계산한다.
    ap = Approach(ApproachConfig(cam_latency_s=0.1))
    ap.last_linear = 0.2
    ap._remember(SimpleNamespace(x=0.5, y=0.0), (1.0, 0.0, 0.0), 0.0)
    assert abs(ap.cube_odom[0] - 1.48) < 1e-9                              # 0.2 m/s × 0.1 s = 2 cm 뒤에서 본 것


def test_first_try_creeps_off_axis_but_retry_aligns_first():
    # 큐브가 가깝고 10도 틀어졌을 때: 첫 시도는 지금처럼 바로 서행하고, 빈손 뒤에는 제자리에서 먼저 맞춘다.
    cfg = ApproachConfig(retry_s=0.0, creep_start_m=0.25, align_tol_deg=5.0, realign_deg=20.0)
    off = SimpleNamespace(state=CUBE_TRACKING, x=0.2 * math.cos(math.radians(10)), y=0.2 * math.sin(math.radians(10)),
                          confidence=1.0)
    ap = Approach(cfg)
    ap.start()
    ap.step(off, (0, 0, 0), [], 1.0)
    assert ap.phase == 'CREEP'

    ap = Approach(cfg)
    ap.start()
    ap.missed(0.0)
    cmd = ap.step(off, (0, 0, 0), [], 1.0)
    assert ap.phase == 'ALIGN' and cmd.linear == 0.0 and cmd.angular > 0.0
    front = SimpleNamespace(state=CUBE_TRACKING, x=0.2, y=0.0, confidence=1.0)
    ap.step(front, (0, 0, 0), [], 1.1)
    assert ap.phase == 'CREEP'


def _near_off_axis(y, cfg, t=0.0, ap=None):
    """큐브가 서행 거리 안, 옆으로 y만큼 어긋난 상태에서 한 번 갱신한다."""
    ap = ap or Approach(cfg)
    if ap.phase == 'IDLE':
        ap.start()
    cube = SimpleNamespace(state=CUBE_TRACKING, x=0.20, y=y, confidence=1.0)
    return ap, ap.step(cube, (0.0, 0.0, 0.0), [], t)


def test_creep_waits_until_lateral_error_is_small():
    """옆 오차가 집게 여유를 넘으면 서행하지 않고 제자리에서 맞춘다."""
    cfg = ApproachConfig(creep_y_tol_m=0.012)
    ap, cmd = _near_off_axis(0.03, cfg)
    assert ap.phase != 'CREEP' and cmd.linear == 0.0 and cmd.angular > 0.0
    ap, cmd = _near_off_axis(-0.03, cfg)
    assert ap.phase != 'CREEP' and cmd.linear == 0.0 and cmd.angular < 0.0
    ap, cmd = _near_off_axis(0.005, cfg)
    assert ap.phase == 'CREEP' and cmd.linear > 0.0


def test_lateral_align_turns_at_least_min_rate():
    cfg = ApproachConfig(creep_y_tol_m=0.012, creep_align_min_w=0.15)
    _, cmd = _near_off_axis(0.013, cfg)
    assert cmd.angular == 0.15


def test_lateral_align_gives_up_after_timeout():
    """실물에서 미세 회전이 안 먹어도 멈춰 있지 않고 그대로 서행한다."""
    cfg = ApproachConfig(creep_y_tol_m=0.012, creep_align_timeout_s=1.5)
    ap, _ = _near_off_axis(0.03, cfg, t=0.0)
    ap, _ = _near_off_axis(0.03, cfg, t=1.4, ap=ap)
    assert ap.phase != 'CREEP'
    ap, cmd = _near_off_axis(0.03, cfg, t=1.5, ap=ap)
    assert ap.phase == 'CREEP' and cmd.linear > 0.0


def test_lateral_check_is_off_by_default():
    ap, _ = _near_off_axis(0.03, ApproachConfig())
    assert ap.phase == 'CREEP'


def test_empty_grip_waits_miss_retry_s_before_engaging_again():
    # 주행 노드가 물러나는 동안 큐브가 보여도 들어가지 않는다. 막혔을 때의 retry_s와는 따로다
    cfg = ApproachConfig(retry_s=3.0, miss_retry_s=5.0)
    cube = SimpleNamespace(state=CUBE_TRACKING, x=0.4, y=0.0, confidence=1.0)
    ap = Approach(cfg)
    ap.start()
    ap.missed(0.0)
    assert ap.step(cube, (0, 0, 0), [], 4.9) is None and ap.phase == 'SEARCH'
    ap.step(cube, (0, 0, 0), [], 5.1)
    assert ap.phase != 'SEARCH'


def test_miss_retry_defaults_to_retry_s():
    ap = Approach(ApproachConfig(retry_s=3.0))
    ap.start()
    ap.missed(0.0)
    assert ap.retry_until == 3.0


def _engage_then_miss(ap, cube, t):
    """큐브에 들어가면(SEARCH를 벗어나면) 바로 빈손 처리한다. 들어갔으면 True."""
    ap.step(cube, (0, 0, 0), [], t)
    if ap.phase == 'SEARCH':
        return False
    ap.missed(t)
    return True


def test_gives_up_after_max_retries_then_tries_again_later():
    # 첫 시도 + 다시 3번 = 4번 닫은 뒤에는 큐브가 계속 보여도 30초 동안 들어가지 않는다. 그 뒤에는 다시 4번 시도한다
    cfg = ApproachConfig(retry_s=3.0, miss_retry_s=5.0, max_retries=3.0, give_up_s=30.0)
    cube = SimpleNamespace(state=CUBE_TRACKING, x=0.4, y=0.0, confidence=1.0)
    ap = Approach(cfg)
    ap.start()
    t, tries = 0.0, []
    while t < 100.0:
        if _engage_then_miss(ap, cube, t):
            tries.append(round(t))
        t += 0.1
    assert tries[:4] == [0, 5, 10, 15]
    assert tries[4] == 45                                 # 15 + give_up_s
    assert tries[5:8] == [50, 55, 60]


def test_give_up_reason_is_logged_and_start_resets_the_count():
    cfg = ApproachConfig(miss_retry_s=1.0, max_retries=1.0, give_up_s=30.0)
    ap = Approach(cfg)
    ap.start()
    ap.missed(0.0)
    assert '1번째' in ap.reason and ap.retry_until == 1.0
    ap.missed(1.0)
    assert '큐브 무시' in ap.reason and ap.retry_until == 31.0
    ap.misses = 1
    ap.start()
    assert ap.misses == 0


def test_no_retry_limit_by_default():
    ap = Approach(ApproachConfig(retry_s=3.0))
    ap.start()
    for i in range(10):
        ap.missed(float(i))
    assert ap.retry_until == 12.0
