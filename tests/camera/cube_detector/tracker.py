"""큐브 시간 필터. 프레임마다 게이트를 통과한 후보를 받아 /perception/cube 형태의 상태를 만든다.

- 최근 window 프레임 중 confirm 프레임 이상 같은 자리에서 보이면 TRACKING으로 확정한다.
- 확정 뒤 놓치면 hold_s 동안 마지막 위치를 유지하며 OCCLUDED로 둔다. 그 뒤에는 NONE이다.
- 그리퍼 영역의 큐브는 바로 IN_GRIPPER다.
- 검출이 없어도 매 프레임 상태를 돌려준다. 구독 측이 노드 장애와 미검출을 구분할 수 있게 하기 위해서다.
"""
import math
from collections import deque
from dataclasses import dataclass

NONE, TRACKING, OCCLUDED, IN_GRIPPER = 0, 1, 2, 3
STATE_NAMES = {NONE: "NONE", TRACKING: "TRACKING", OCCLUDED: "OCCLUDED", IN_GRIPPER: "IN_GRIPPER"}


@dataclass
class CubeState:
    """/perception/cube 메시지와 같은 필드. stamp는 처리 시각이 아니라 캡처 시각이다."""
    stamp: float
    state: int = NONE
    x: float = 0.0          # base_link 전방 (m)
    y: float = 0.0          # base_link 좌측 (m)
    distance: float = 0.0   # (m)
    bearing: float = 0.0    # (rad), 왼쪽 +
    confidence: float = 0.0
    frames_tracked: int = 0

    @property
    def state_name(self):
        return STATE_NAMES[self.state]


class CubeTracker:
    def __init__(self, cfg):
        self.cfg = cfg
        self.hits = deque(maxlen=cfg.window)   # 프레임별 (전방, 좌측) mm 또는 None
        self.last = None                        # 마지막으로 확정된 (전방, 좌측) mm
        self.last_seen = None                   # 마지막으로 확정 위치를 본 캡처 시각
        self.frames_tracked = 0

    def _near(self, a, b):
        if a is None or b is None:
            return False
        gap = math.hypot(a[0] - b[0], a[1] - b[1])
        return gap <= self.cfg.assoc_mm + self.cfg.assoc_ratio * math.hypot(*b)

    def _pick(self, checked):
        """게이트를 통과한 후보 중 지금 추적 중인 위치에 가장 가까운 것, 없으면 첫 번째(면적이 가장 큰 것)."""
        ok = [c for c in checked if c.accepted]
        if not ok:
            return None
        if self.last is not None:
            ok.sort(key=lambda c: math.hypot(c.forward_mm - self.last[0], c.left_mm - self.last[1])
                    if c.forward_mm is not None else 0.0)
        return ok[0]

    def update(self, stamp, checked) -> CubeState:
        """한 프레임의 게이트 결과(checked 목록)로 상태를 갱신한다."""
        best = self._pick(checked)
        if best is not None and best.in_gripper:
            self.hits.append(self.last)
            self.frames_tracked += 1
            return self._out(stamp, IN_GRIPPER, self.last, 1.0)

        point = None if best is None else (best.forward_mm, best.left_mm)
        self.hits.append(point)

        # 이번 위치와 가까운 최근 프레임 수
        if point is not None:
            agree = sum(1 for h in self.hits if self._near(h, point))
            if agree >= self.cfg.confirm:
                self.last = point
                self.last_seen = stamp
                self.frames_tracked += 1
                return self._out(stamp, TRACKING, point, agree / self.cfg.window)

        if self.last is not None and stamp - self.last_seen <= self.cfg.hold_s:
            self.frames_tracked = 0
            seen = sum(1 for h in self.hits if self._near(h, self.last))
            return self._out(stamp, OCCLUDED, self.last, seen / self.cfg.window)

        self.last = None
        self.frames_tracked = 0
        return CubeState(stamp=stamp)

    def _out(self, stamp, state, point, confidence):
        out = CubeState(stamp=stamp, state=state, confidence=confidence, frames_tracked=self.frames_tracked)
        if point is not None:
            out.x, out.y = point[0] / 1000.0, point[1] / 1000.0
            out.distance = math.hypot(out.x, out.y)
            out.bearing = math.atan2(out.y, out.x)
        return out
