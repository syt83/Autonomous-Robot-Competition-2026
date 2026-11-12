"""임무 2 상태 전환 (ROS 없음). 설계: docs/architecture/mission2/fsm.md

이 모듈은 "지금 어느 상태인가"만 정한다. 속도 명령은 내지 않는다.
  - 상태마다 어떻게 움직일지는 behaviors.py
  - 모든 상태보다 먼저 보는 안전 규칙(SAFE_STOP > EDGE_ESCAPE > AVOID)은 controller.Mission2Controller.override()
노드는 매 주기 둘 다 부르고, override가 명령을 내면 그것을, 아니면 상태의 동작을 보낸다.
상태 전환은 override 중에도 계속 판단한다 (예: 탈락선을 피하는 중에 큐브를 빼앗겨도 바로 ROAM이 된다).

좌표는 모두 오도메트리(출발 자세 기준, x 전방 / y 좌측) 미터다.
"""
from dataclasses import dataclass
from enum import Enum
import math
from typing import List, Optional, Sequence, Tuple

XY = Tuple[float, float]


class State(str, Enum):
    IDLE = 'IDLE'          # 출발 신호 전
    RUSH = 'RUSH'          # 출발 직후 중앙 큐브로 돌진
    HOLD = 'HOLD'          # 큐브를 들고 출발 칸 옆 대기 자리에서 지킴 (HoldPhase)
    ROAM = 'ROAM'          # 큐브 없음. 순찰하며 중앙 감시
    SCAN = 'SCAN'          # 제자리 360도 탐색
    APPROACH = 'APPROACH'  # 비어 있는 큐브를 다시 잡으러 감


class HoldPhase(str, Enum):
    RETURN = 'RETURN'      # 대기 자리로 돌아감
    PARK = 'PARK'          # 대기 자리에서 구석을 보고 기다림
    ESCAPE = 'ESCAPE'      # 다가오는 상대를 피해 탈출 (자율주행)


AFTER_ESCAPE = ('farthest_corner', 'home', 'roam')

# /gripper_node/state 값 (cube_perception/gripper_node.py)
HOLDING = 'HOLDING'
NOT_HOLDING = ('OPEN', 'EMPTY', 'LOST')


@dataclass(frozen=True)
class FsmConfig:
    # 출발 칸에서 본 중앙 큐브 위치 (출발 자세 기준). 출발 칸 중심 (0.6, 0.6) m에서 중앙 (1.8, 1.8) m를
    # 바라보고 놓으면 앞으로 약 1.70 m다. 로봇을 다른 방향으로 놓으면 이 값을 바꾼다.
    center_x_m: float = 1.70
    center_y_m: float = 0.0
    # True면 큐브를 포기하지 않는다: RUSH·APPROACH의 "상대가 먼저 있음"으로 물러나지 않고,
    # ROAM·SCAN은 큐브가 보이기만 하면(상대 옆이어도) APPROACH로 간다. 빈손으로 닫히면 ROAM을 거쳐 다시 간다.
    # RUSH 시간 초과와 "큐브가 움직임"은 그대로 ROAM으로 간다. 큐브가 안 보이는 채 중앙으로만 돌진하지 않고
    # ROAM이 큐브를 찾게 하기 위해서다 (경기 시뮬레이션에서 5분 내내 RUSH에 갇혔다).
    # 전략 시뮬레이션(시나리오 5개 × 150판, fsm.md 4절 '빈 곳 대기'): 포기 있음 승률 6%, 포기 없음 48~54%.
    # 포기하면 누군가 큐브를 든 뒤라 큐브가 다시 비는 일이 드물기 때문이다
    contest_cube: bool = False
    # RUSH 포기: 큐브(또는 중앙) 이 거리 안에 우리보다 가까운 상대가 있으면
    rush_abort_radius_m: float = 0.5
    # RUSH 포기: 큐브가 처음 본 자리(없으면 중앙)에서 이만큼 움직이면 (누가 잡아 감)
    rush_abort_cube_moved_m: float = 0.3
    # RUSH 포기: 출발 뒤 이 시간 안에 못 잡으면
    rush_timeout_s: float = 15.0
    # 큐브 이 거리 안에 상대가 없으면 "비어 있음"
    free_cube_radius_m: float = 0.5
    # APPROACH 중 큐브가 이 시간 넘게 안 보이면 ROAM (서행·집기 중에는 안 본다)
    approach_lost_s: float = 2.0
    # APPROACH 대치 탈출: approach_stall_s 동안 큐브에 approach_progress_m 넘게 가까워지지 못하면 ROAM(감시 자리)으로 물러나고,
    # approach_retry_s 동안 그 큐브를 "비어 있음"으로 보지 않는다. 큐브를 든 상대가 구석을 보고 있으면 Approach가 길이 막혀
    # 들어가지 못해 그 앞에서 남은 경기를 보냈다 (#62 경기 시뮬레이션). 서행·집기 중에는 끊지 않는다
    approach_stall_s: float = 8.0
    approach_progress_m: float = 0.1
    approach_retry_s: float = 10.0
    # 우리 이 거리 안에 상대가 없을 때만 SCAN
    scan_quiet_radius_m: float = 1.0
    # SCAN을 끝낸 뒤 다음 SCAN까지 최소 간격
    scan_interval_s: float = 8.0
    # HOLD 탈출: escape_trigger_m 안의 상대가 지금 속도로 escape_horizon_s 안에 우리 escape_miss_m 안으로 들어오면.
    # "다가온다"만 보면 옆으로 지나가는 상대에도 탈출해 경기장 가운데로 나갔다가 더 부딪혔다 (test/hold_sim.py wander3)
    escape_trigger_m: float = 1.5
    escape_horizon_s: float = 2.5
    escape_miss_m: float = 0.45     # 중심 사이 거리. 몸이 닿는 거리는 약 0.33 m
    # HOLD 탈출: 이 안이면 다가오지 않아도 (옆에 붙어 있으면 언제든 밀 수 있다)
    escape_contact_m: float = 0.45
    # 탈출 뒤 위 조건(부딪힐 상대)이 escape_settle_s 동안 없으면 "멀어짐"
    escape_settle_s: float = 2.0
    # 멀어진 뒤 할 일 (fsm.md 4절, 시뮬레이션 비교 test/hold_sim.py)
    #   farthest_corner: 네 구석 대기 자리 중 상대에게서 가장 먼 곳으로 (behaviors.choose_park)
    #   home: 출발 칸 옆 대기 자리로    roam: 돌아가지 않고 계속 탈출(자율주행)
    after_escape: str = 'farthest_corner'

    def __post_init__(self):
        positive = (self.rush_abort_radius_m, self.rush_abort_cube_moved_m, self.rush_timeout_s,
                    self.free_cube_radius_m, self.approach_lost_s, self.scan_quiet_radius_m,
                    self.approach_stall_s, self.approach_progress_m, self.approach_retry_s,
                    self.escape_trigger_m, self.escape_horizon_s, self.escape_miss_m, self.escape_contact_m)
        if not all(math.isfinite(v) and v > 0.0 for v in positive):
            raise ValueError('FSM distances and times must be finite and positive')
        if not (math.isfinite(self.scan_interval_s) and self.scan_interval_s >= 0.0):
            raise ValueError('scan_interval_s must be finite and nonnegative')
        if not (math.isfinite(self.escape_settle_s) and self.escape_settle_s >= 0.0):
            raise ValueError('escape_settle_s must be finite and nonnegative')
        if self.after_escape not in AFTER_ESCAPE:
            raise ValueError(f'after_escape must be one of {AFTER_ESCAPE}')
        if self.escape_contact_m > self.escape_trigger_m:
            raise ValueError('need escape_contact_m <= escape_trigger_m')


@dataclass
class FsmInput:
    now_s: float
    pose_xy: Optional[XY]                  # 내 위치. 없으면 거리 조건은 판단하지 않는다
    gripper: Optional[str] = None          # /gripper_node/state 마지막 값. 모르면 None
    cube_xy: Optional[XY] = None           # 지금 확정된 큐브 위치. 안 보이면 None
    threats_xy: Sequence[XY] = ()          # LiDAR 벽 아닌 물체(상대) 위치
    capture_failed: bool = False           # 이번 주기에 빈손으로 닫힘 (사건)
    approach_committed: bool = False       # Approach가 서행·집기 중 (큐브가 카메라 아래로 사라짐)
    scan_done: bool = False                # SCAN 동작이 한 바퀴를 마침 (사건)
    # tracker.Opponent 목록 (xy, closing_speed()). HOLD 탈출 판단에 쓴다
    opponents: Sequence = ()
    at_park: bool = False                  # behaviors가 판단한 "대기 자리에 있음"
    park_available: bool = True            # 상대를 지나치지 않고 갈 수 있는 대기 자리가 있음 (behaviors.choose_park)
    launching: bool = False                # 출발 돌진 중 (behaviors.launching). 빠르게 도는 중이라 큐브 위치가 흔들린다


@dataclass(frozen=True)
class Transition:
    at_s: float
    source: State
    target: State
    reason: str


class Mission2Fsm:
    def __init__(self, cfg: Optional[FsmConfig] = None):
        self.cfg = cfg or FsmConfig()
        self.state = State.IDLE
        self.entered_at = 0.0
        self.started_at: Optional[float] = None
        self.reason = '출발 전'
        self.history: List[Transition] = []
        self._rush_cube_origin: Optional[XY] = None   # RUSH 중 처음 본 큐브 위치
        self._cube_seen_at: Optional[float] = None
        self._last_scan_end: Optional[float] = None
        self.hold_phase: Optional[HoldPhase] = None
        self._clear_since: Optional[float] = None

    @property
    def center(self) -> XY:
        return (self.cfg.center_x_m, self.cfg.center_y_m)

    def start(self, now_s: float) -> State:
        self.started_at = now_s
        self._rush_cube_origin = None
        self._cube_seen_at = None
        self._last_scan_end = None
        self._approach_best: Optional[float] = None    # 이번 APPROACH에서 큐브까지 가장 가까웠던 거리
        self._approach_best_at = 0.0
        self._cube_ignore_until = -math.inf            # 대치로 물러난 뒤 이때까지 큐브를 노리지 않는다
        self._go(State.RUSH, now_s, '출발')
        return self.state

    def stop(self, now_s: float) -> State:
        self._go(State.IDLE, now_s, '정지')
        return self.state

    def step(self, inp: FsmInput) -> State:
        if self.state is State.IDLE:
            return self.state
        if inp.cube_xy is not None:
            self._cube_seen_at = inp.now_s

        # 그리퍼가 잡았다고 하면 어느 상태에서든 HOLD
        if inp.gripper == HOLDING and self.state is not State.HOLD:
            self._go(State.HOLD, inp.now_s, '그리퍼 HOLDING')
            return self.state

        handler = {
            State.RUSH: self._rush,
            State.HOLD: self._hold,
            State.ROAM: self._roam,
            State.SCAN: self._scan,
            State.APPROACH: self._approach,
        }[self.state]
        handler(inp)
        return self.state

    # --- 상태별 전환 ---

    def _rush(self, inp: FsmInput) -> None:
        c = self.cfg
        if inp.capture_failed:
            return self._go(State.ROAM, inp.now_s, '돌진: 빈손으로 닫힘')
        # 출발 돌진 중(최고 회전)에 본 큐브 위치는 카메라 지연만큼 틀어져 기준으로 쓰지 않는다. 그 값을 기준으로
        # 삼았다가 돌진이 끝난 뒤 '큐브가 움직임'으로 RUSH를 끊었다 (2026-11-04 실기 세 번 모두)
        if inp.cube_xy is not None and self._rush_cube_origin is None and not inp.launching:
            self._rush_cube_origin = inp.cube_xy
        if inp.approach_committed:
            # 서행·집기 중에는 시간 초과·큐브 움직임으로 끊지 않는다. 경기 시뮬레이션에서 혼자 가도 잡기까지 약 15초라
            # 시간 초과(15초)가 서행 중에 걸려 큐브를 집게 앞 0.12 m에 두고 접근을 취소했다
            return None
        if inp.now_s - self.entered_at >= c.rush_timeout_s:
            return self._go(State.ROAM, inp.now_s, f'돌진: {c.rush_timeout_s:.0f}초 안에 못 잡음')
        origin = self._rush_cube_origin or self.center
        if (inp.cube_xy is not None and not inp.launching
                and _dist(inp.cube_xy, origin) > c.rush_abort_cube_moved_m):
            return self._go(State.ROAM, inp.now_s, '돌진: 큐브가 움직임 (상대가 잡음)')
        if c.contest_cube:
            return None
        target = inp.cube_xy or origin
        rival = self._rival_near(target, inp, c.rush_abort_radius_m)
        if rival is not None:
            return self._go(State.ROAM, inp.now_s, f'돌진: 큐브 {rival:.2f} m 안에 상대가 먼저 있음')
        return None

    def _hold(self, inp: FsmInput) -> None:
        # 모르는 값(None, MOVING, UNKNOWN)으로는 놓지 않는다. 확실히 놓쳤을 때만 나간다
        if inp.gripper in NOT_HOLDING:
            return self._go(State.ROAM, inp.now_s, f'그리퍼 {inp.gripper}')
        c = self.cfg
        phase = self.hold_phase
        threat = self._escape_threat(inp)
        if phase is not HoldPhase.ESCAPE and threat is not None:
            return self._go_hold(HoldPhase.ESCAPE, inp.now_s, f'상대 {threat:.2f} m, 탈출')
        if phase is HoldPhase.ESCAPE:
            if c.after_escape == 'roam':
                return None
            if threat is not None or inp.pose_xy is None or not inp.park_available:
                self._clear_since = None
                return None
            if self._clear_since is None:
                self._clear_since = inp.now_s
            if inp.now_s - self._clear_since >= c.escape_settle_s:
                return self._go_hold(HoldPhase.RETURN, inp.now_s, '상대가 멀어짐, 대기 자리로')
            return None
        if phase is HoldPhase.RETURN and inp.at_park:
            return self._go_hold(HoldPhase.PARK, inp.now_s, '대기 자리 도착')
        if phase is HoldPhase.PARK and not inp.at_park:
            return self._go_hold(HoldPhase.RETURN, inp.now_s, '대기 자리에서 벗어남')
        return None

    def _roam(self, inp: FsmInput) -> None:
        if self._cube_free(inp):
            return self._go(State.APPROACH, inp.now_s, '큐브가 비어 있음')
        quiet = self._quiet(inp)
        due = (self._last_scan_end is None
               or inp.now_s - self._last_scan_end >= self.cfg.scan_interval_s)
        if quiet and due:
            return self._go(State.SCAN, inp.now_s, '주변이 비어 360도 탐색')
        return None

    def _scan(self, inp: FsmInput) -> None:
        if self._cube_free(inp):
            self._last_scan_end = inp.now_s
            return self._go(State.APPROACH, inp.now_s, '탐색 중 큐브가 비어 있음')
        if not self._quiet(inp):
            self._last_scan_end = inp.now_s
            return self._go(State.ROAM, inp.now_s, '탐색 중 상대 접근')
        if inp.scan_done:
            self._last_scan_end = inp.now_s
            return self._go(State.ROAM, inp.now_s, '한 바퀴 끝')
        return None

    def _approach(self, inp: FsmInput) -> None:
        c = self.cfg
        if inp.capture_failed:
            return self._go(State.ROAM, inp.now_s, '접근: 빈손으로 닫힘')
        if inp.approach_committed:
            self._approach_best_at = inp.now_s      # 서행·집기가 끝나 다시 정렬할 때 바로 끊지 않게
            return None
        if inp.cube_xy is not None and inp.pose_xy is not None:
            d = _dist(inp.cube_xy, inp.pose_xy)
            if self._approach_best is None or d < self._approach_best - c.approach_progress_m:
                self._approach_best, self._approach_best_at = d, inp.now_s
        if inp.now_s - self._approach_best_at >= c.approach_stall_s:
            self._cube_ignore_until = inp.now_s + c.approach_retry_s
            return self._go(State.ROAM, inp.now_s,
                            f'접근: {c.approach_stall_s:.0f}초 동안 진전 없음, {c.approach_retry_s:.0f}초 물러남')
        if inp.cube_xy is None:
            if self._cube_seen_at is None or inp.now_s - self._cube_seen_at > c.approach_lost_s:
                return self._go(State.ROAM, inp.now_s, '접근: 큐브를 놓침')
            return None
        if c.contest_cube:
            return None
        rival = self._rival_near(inp.cube_xy, inp, c.free_cube_radius_m)
        if rival is not None:
            return self._go(State.ROAM, inp.now_s, f'접근: 큐브 {rival:.2f} m 안에 상대가 먼저 있음')
        return None

    # --- 판단 도우미 ---

    def _rival_near(self, target: XY, inp: FsmInput, radius: float) -> Optional[float]:
        """target에서 radius 안에 있고 우리보다 target에 가까운 상대가 있으면 그 거리, 없으면 None."""
        ours = _dist(inp.pose_xy, target) if inp.pose_xy is not None else math.inf
        best = None
        for threat in inp.threats_xy:
            d = _dist(threat, target)
            if d <= radius and d < ours and (best is None or d < best):
                best = d
        return best

    def _escape_threat(self, inp: FsmInput) -> Optional[float]:
        """탈출해야 할 상대까지 거리. 붙어 있거나, 이대로 오면 부딪힐 상대. 없으면 None.

        우리는 멈춰 있다고 보고 상대 속도만 쓴다 (PARK에서는 맞고, RETURN·ESCAPE 중에는 근사다)."""
        if inp.pose_xy is None:
            return None
        c = self.cfg
        best = None
        for o in inp.opponents:
            d = _dist(o.xy, inp.pose_xy)
            if d <= c.escape_contact_m or (
                    d <= c.escape_trigger_m
                    and o.closest_approach(inp.pose_xy, c.escape_horizon_s)[0] < c.escape_miss_m):
                best = d if best is None else min(best, d)
        return best

    def _cube_free(self, inp: FsmInput) -> bool:
        if inp.cube_xy is None or inp.now_s < self._cube_ignore_until:
            return False
        if self.cfg.contest_cube:
            return True
        return not any(_dist(t, inp.cube_xy) <= self.cfg.free_cube_radius_m for t in inp.threats_xy)

    def _quiet(self, inp: FsmInput) -> bool:
        if inp.pose_xy is None:
            return False
        return all(_dist(t, inp.pose_xy) > self.cfg.scan_quiet_radius_m for t in inp.threats_xy)

    def _go(self, target: State, now_s: float, reason: str) -> None:
        self.history.append(Transition(now_s, self.state, target, reason))
        if target is State.RUSH:
            self._rush_cube_origin = None
        if target is State.APPROACH:
            self._approach_best, self._approach_best_at = None, now_s
        self.hold_phase = HoldPhase.RETURN if target is State.HOLD else None
        self._clear_since = None
        self.state, self.entered_at, self.reason = target, now_s, reason

    def _go_hold(self, phase: HoldPhase, now_s: float, reason: str) -> None:
        """HOLD 안의 단계만 바꾼다. history에는 HOLD → HOLD로 남긴다."""
        self.history.append(Transition(now_s, State.HOLD, State.HOLD, f'{self.hold_phase.value} → {phase.value}: {reason}'))
        self.hold_phase, self.reason = phase, reason
        self._clear_since = None


def _dist(a: XY, b: XY) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def relative_to(pose, anchor):
    """오도메트리 자세 pose를 anchor 자세 기준 좌표로 바꾼다. anchor가 None이면 그대로.

    경기장 좌표(중앙 fsm_center, 대기 자리 등)는 "출발 자세가 원점이고 중앙을 본다"고 가정한다.
    오도메트리 원점은 ready에서 모터 노드가 뜰 때라, 그 뒤 로봇을 손으로 옮기거나 돌리면 어긋난다
    (2026-11-04 대회: ready 뒤 169도 돌려 놓아 중앙 반대쪽 벽으로 돌진). 출발 신호 때 자세를 anchor로 쓴다."""
    if anchor is None:
        return pose
    x, y, yaw = pose
    ax, ay, ayaw = anchor
    c, s = math.cos(ayaw), math.sin(ayaw)
    dx, dy = x - ax, y - ay
    return (c * dx + s * dy, -s * dx + c * dy, math.atan2(math.sin(yaw - ayaw), math.cos(yaw - ayaw)))


def to_odom(pose, forward_m: float, left_m: float) -> XY:
    """로봇 기준 (전방, 좌측)을 오도메트리 좌표로 바꾼다. pose는 (x, y, yaw)."""
    x, y, yaw = pose
    return (x + forward_m * math.cos(yaw) - left_m * math.sin(yaw),
            y + forward_m * math.sin(yaw) + left_m * math.cos(yaw))
