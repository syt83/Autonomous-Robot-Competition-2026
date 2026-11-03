"""그리퍼 고장 처리 (ROS 없음). node.py가 쓴다.

예전에는 닫기 시간 초과, 서비스 없음, 응답 없음, 확보 확인 실패, 빈손 뒤 다시 열기 실패 중 하나만 나도
경기가 끝날 때까지 멈췄다(SAFE_STOP). 경기 중에는 사람이 고칠 수 없으므로 멈춰 있으면 그대로 진다.
그래서 고장을 빈손 집기처럼 다룬다:
  - 고장마다 retry_s 동안 집기를 쉬고, FSM은 빈손 집기와 같은 사건(capture_failed)으로 다음 상태를 정한다
  - 고장이 연속 fault_limit번이면 남은 경기 동안 집기를 그만둔다. 주행과 안전 규칙(탈락선, 회피)은 계속한다
  - 한 번이라도 제대로 닫히면(잡음이든 빈손이든) 연속 횟수를 0으로 되돌린다
늦게 온 닫기 응답은 버린다. 실제로 잡혀 있으면 /gripper_node/state가 HOLDING을 내서 FSM이 HOLD로 간다.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CaptureGuardConfig:
    retry_s: float = 3.0      # 고장 뒤 이 시간 동안 다시 닫지 않는다
    fault_limit: int = 3      # 연속 고장이 이만큼이면 남은 경기 동안 집기를 그만둔다

    def __post_init__(self):
        if not (math.isfinite(self.retry_s) and self.retry_s >= 0.0):
            raise ValueError('retry_s must be finite and nonnegative')
        if self.fault_limit < 1:
            raise ValueError('fault_limit must be >= 1')


class CaptureGuard:
    def __init__(self, cfg: CaptureGuardConfig = CaptureGuardConfig()):
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        """출발 때."""
        self.faults = 0
        self.disabled = False
        self.blocked_until = -math.inf
        self.last_reason = ''

    def allow(self, now_s: float) -> bool:
        """지금 닫기를 보내도 되는지."""
        return not self.disabled and now_s >= self.blocked_until

    def fault(self, now_s: float, reason: str) -> bool:
        """고장을 기록한다. 남은 경기 동안 집기를 그만두게 되면 True."""
        self.faults += 1
        self.last_reason = reason
        self.blocked_until = now_s + self.cfg.retry_s
        if self.faults >= self.cfg.fault_limit:
            self.disabled = True
        return self.disabled

    def ok(self) -> None:
        """닫기가 제대로 끝났다 (잡음 또는 빈손)."""
        self.faults = 0
