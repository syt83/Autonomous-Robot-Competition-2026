import pytest

from mission2.capture_guard import CaptureGuard, CaptureGuardConfig
from mission2.controller import Mission2Controller
from test_controller import observation


def test_fault_pauses_capture_then_allows_retry():
    guard = CaptureGuard(CaptureGuardConfig(retry_s=3.0, fault_limit=3))
    assert guard.allow(0.0)
    assert not guard.fault(10.0, 'timeout')
    assert not guard.allow(12.9)
    assert guard.allow(13.0)


def test_consecutive_faults_disable_capture_for_the_rest_of_the_match():
    guard = CaptureGuard(CaptureGuardConfig(retry_s=1.0, fault_limit=3))
    guard.fault(0.0, 'a')
    guard.fault(2.0, 'b')
    assert guard.fault(4.0, 'c') and guard.disabled
    assert not guard.allow(100.0)


def test_good_close_resets_the_fault_count():
    guard = CaptureGuard(CaptureGuardConfig(retry_s=1.0, fault_limit=2))
    guard.fault(0.0, 'a')
    guard.ok()
    assert not guard.fault(2.0, 'b')
    guard.reset()
    assert guard.faults == 0 and guard.allow(0.0)


def test_rejects_bad_config():
    with pytest.raises(ValueError):
        CaptureGuardConfig(fault_limit=0)
    with pytest.raises(ValueError):
        CaptureGuardConfig(retry_s=-1.0)


def test_match_timer_counts_from_start_signal_not_first_override():
    controller = Mission2Controller()
    controller.start_match(0.0)
    duration = controller.cfg.match_duration_s
    # 출발 돌진 동안 override가 불리지 않다가 4초 뒤 처음 불려도 종료 시각은 출발 신호 기준이다
    assert controller.override(observation(now_s=4.0)) is None
    assert controller.override(observation(now_s=duration)).phase == 'FINISHED'
