import math

from cube_detector import Candidate
from cube_detector.gate import GateConfig, check, load_gate
from cube_detector.geometry import CUBE_SIZE_MM, CameraModel
from cube_detector.tracker import IN_GRIPPER, NONE, OCCLUDED, TRACKING, CubeTracker

CAM = CameraModel(fx=608.0, fy=608.0, cx=320.0, cy=240.0, height_mm=110.0, tilt_deg=22.4)


def cube_at(forward_mm, scale=1.27, width_scale=1.0, cam=CAM):
    """렌즈 정면 forward_mm에 놓인 큐브처럼 보이는 후보 상자를 만든다."""
    t = math.radians(cam.tilt_deg)
    bottom = cam.cy + cam.fy * math.tan(math.atan(cam.height_mm / forward_mm) - t)
    h = scale * cam.fy * CUBE_SIZE_MM / math.hypot(forward_mm, cam.height_mm)
    w = h / scale * width_scale
    return Candidate(int(cam.cx - w / 2), int(round(bottom - h)), max(int(w), 1), int(round(h)), w * h)


def test_gate_accepts_cube_sized_candidate():
    out = check(cube_at(800), CAM, GateConfig())
    assert out.accepted, out.reason
    assert abs(out.forward_mm - 800) < 15


def test_gate_keeps_side_occluded_cube():
    # 옆이 가려져 폭이 절반 이하가 되어도 높이가 맞으면 통과한다
    out = check(cube_at(800, width_scale=0.4), CAM, GateConfig())
    assert out.accepted, out.reason


def test_gate_rejects_wrong_size_and_wide_and_horizon():
    cfg = GateConfig()
    # 22.4도로 숙인 카메라에서는 큰 상자가 화면 위로 잘려 높이 검사를 건너뛰므로 덜 숙인 카메라로 확인한다
    flat = CameraModel(fx=608.0, fy=608.0, cx=320.0, cy=240.0, height_mm=110.0, tilt_deg=5.0)
    assert check(cube_at(300, scale=2.5, cam=flat), flat, cfg).reason == "size_mismatch"
    assert check(cube_at(800, scale=0.3, width_scale=0.3), CAM, cfg).reason == "size_mismatch"
    assert check(cube_at(800, width_scale=4.0), CAM, cfg).reason == "too_wide"
    # 22.4도에서는 수평선이 화면 위 밖이라, 덜 숙인 카메라에서 수평선 위 후보를 만든다
    above = Candidate(300, 50, 10, 10, 100)
    assert check(above, flat, cfg).reason == "above_horizon"


def test_gate_gripper_row():
    cfg = GateConfig(gripper_row=450)
    out = check(Candidate(250, 380, 140, 100, 14000), CAM, cfg)
    assert out.accepted and out.in_gripper


def test_default_gate_config_loads():
    cfg = load_gate()
    assert cfg.window >= cfg.confirm > 0 and cfg.height_ratio_min < cfg.height_ratio_max


def frame(forward_mm):
    return [check(cube_at(forward_mm), CAM, GateConfig())] if forward_mm else []


def test_tracker_confirms_after_three_of_five():
    tr = CubeTracker(GateConfig())
    states = [tr.update(i / 30, frame(800)).state for i in range(3)]
    assert states == [NONE, NONE, TRACKING]


def test_tracker_ignores_single_frame_noise():
    tr = CubeTracker(GateConfig())
    seq = [800, None, None, 1500, None, None]
    assert all(tr.update(i / 30, frame(d)).state == NONE for i, d in enumerate(seq))


def test_tracker_holds_occluded_then_none():
    cfg = GateConfig()
    tr = CubeTracker(cfg)
    t = 0.0
    for _ in range(5):
        t += 1 / 30
        out = tr.update(t, frame(800))
    assert out.state == TRACKING
    out = tr.update(t + 0.5, [])
    assert out.state == OCCLUDED and abs(out.x - 0.8) < 0.02
    out = tr.update(t + cfg.hold_s + 0.1, [])
    assert out.state == NONE


def test_tracker_reports_in_gripper():
    cfg = GateConfig(gripper_row=450)
    tr = CubeTracker(cfg)
    out = tr.update(0.0, [check(Candidate(250, 380, 140, 100, 14000), CAM, cfg)])
    assert out.state == IN_GRIPPER


def test_tracker_bearing_left_positive():
    tr = CubeTracker(GateConfig())
    c = cube_at(800)
    c.x -= 150  # 화면 왼쪽으로 옮기면 로봇 왼쪽
    for i in range(3):
        out = tr.update(i / 30, [check(c, CAM, GateConfig())])
    assert out.state == TRACKING and out.y > 0 and out.bearing > 0
