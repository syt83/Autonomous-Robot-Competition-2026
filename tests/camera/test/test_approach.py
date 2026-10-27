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
