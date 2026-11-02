"""큐브 접근 경로 생성. ROS에 의존하지 않는다.

주행 노드(B, 벽 따라가기)가 탐색하는 동안 /perception/cube를 보고 있다가, 큐브가 가까이 확정되면
제어를 넘겨받아 큐브까지 가고, 큐브를 잡을 자리에 오면 주행 노드에 복귀를 알린다.

단계:
  IDLE      시작 신호 전. 아무것도 내보내지 않는다.
  SEARCH    큐브를 찾는 중. 아무것도 내보내지 않는다(주행 노드가 움직인다).
  ALIGN     제자리 회전으로 큐브 방향을 맞춘다.
  APPROACH  큐브까지 원호(pure pursuit)로 간다. 가까울수록 느리게.
  CREEP     큐브가 카메라 아래로 사라지는 거리부터 오도메트리로 정해진 만큼 곧게 서행한다.
  CAPTURED  정지하고 on_captured를 부른다(노드가 그리퍼를 닫고 복귀를 요청한다). 노드가 finish()를 부를
            때까지(최대 captured_timeout_s) 정지한 채 제어를 쥐고 있다. 그리퍼가 닫히는 동안 주행 노드가
            움직이지 않게 하기 위해서다. TODO(A): 스위치로 확보 확인(VERIFY)
  DONE      제어를 돌려준다. 주행 노드가 출발 위치로 복귀한다.

큐브 위치는 확정될 때마다 오도메트리 좌표로 저장한다. 카메라가 잠깐 놓쳐도(OCCLUDED, 근접 사각지대)
저장한 위치를 로봇 기준으로 다시 계산해서 계속 간다.

LiDAR는 큐브(높이 50 mm)를 보지 못한다(스캔 높이 약 165 mm). 그래서 큐브까지 가는 길에 LiDAR 점이 있으면
그건 벽이나 장애물이다. 그 경우 접근을 그만두고 주행 노드에 맡긴 뒤 잠시 후 다시 시도한다.
"""
import math
from dataclasses import dataclass

# robot_interfaces/msg/Cube 상태 값과 같다
CUBE_NONE, CUBE_TRACKING, CUBE_OCCLUDED, CUBE_IN_GRIPPER = 0, 1, 2, 3


@dataclass
class ApproachConfig:
    engage_m: float = 1.2          # 큐브가 이 거리 안에서 확정되면 접근을 시작한다
    min_confidence: float = 0.6    # 이 신뢰도 이상일 때만 시작한다
    align_tol_deg: float = 5.0     # 방위각이 이 안이면 정렬 끝
    realign_deg: float = 20.0      # 접근 중 방위각이 이보다 커지면 다시 제자리 정렬
    turn_kp: float = 2.0           # 방위각(rad)당 회전 속도
    max_angular: float = 0.8       # rad/s
    fast_speed: float = 0.15       # m/s, 큐브가 멀 때
    slow_speed: float = 0.08       # m/s, slow_m 안에서 (perception.md: 카메라 지연 때문에 0.08)
    slow_m: float = 0.6
    creep_start_m: float = 0.25    # 큐브가 이 거리보다 가까우면 서행 단계로 넘어간다
    creep_speed: float = 0.05
    creep_distance_m: float = 0.20 # 서행 단계에서 곧게 갈 거리 (그리퍼 장착 후 실측해 정한다)
    # 서행 단계도 빠르게 가다가 마지막 creep_final_m만 creep_speed로 들어간다. 멈추는 순간 속도가 예전과 같아야
    # 잡는 자리(creep_distance_m 실측값)와, 아직 움직이는 중에 그리퍼가 닫혀 앞이 들리는 문제(10/27 rec14·15)가 그대로다.
    creep_fast_speed: float = 0.0  # 0이면 처음부터 creep_speed
    creep_final_m: float = 0.08
    # 서행은 곧게 가므로 들어갈 때의 옆 오차가 그리퍼까지 그대로 간다. 집게 안쪽 7 cm에 큐브 5 cm면 여유는 ±1 cm다.
    # 이보다 어긋났으면 먼저 제자리에서 맞춘다. 0이면 검사하지 않는다 (2026-11-01 Gazebo: 회전 관성으로 2~5 cm 어긋난 채 서행해 큐브를 밀었다)
    creep_y_tol_m: float = 0.0
    creep_align_min_w: float = 0.15   # 그때 회전 속도 하한 (rad/s). 작은 오차에서도 돌게 한다
    creep_align_timeout_s: float = 1.5  # 이 시간 안에 못 맞추면 그대로 서행한다. 멈춰 있지 않게 한다
    # 카메라 지연(촬영 → /perception/cube 수신). 그동안 로봇이 간 만큼 큐브 위치가 앞으로 밀려 저장된다.
    # 빠를수록 커서(0.22 m/s × 0.08 s = 1.8 cm) 저장할 때 촬영 순간 자세로 되돌려 계산한다.
    cam_latency_s: float = 0.0
    memory_s: float = 3.0          # 큐브를 마지막으로 확정한 뒤 이 시간까지 저장 위치를 쓴다
    corridor_half_m: float = 0.11  # 길 막힘 검사 폭의 절반 (로봇 폭 180 mm의 절반 + 여유)
    obstacle_margin_m: float = 0.10  # 큐브보다 이만큼 앞에 LiDAR 점이 있으면 막힌 것
    retry_s: float = 3.0           # 막혀서 그만둔 뒤 이 시간 동안 다시 시도하지 않는다
    miss_retry_s: float = 0.0      # 빈손으로 닫힌 뒤 이 시간 동안 다시 시도하지 않는다 (주행 노드가 물러나는 시간). 0이면 retry_s
    max_retries: float = 0.0       # 빈손 뒤 다시 잡으러 가는 횟수. 넘으면 give_up_s 동안 큐브를 무시한다. 0이면 제한 없음
    give_up_s: float = 30.0        # 그동안 주행 노드가 탐색을 이어 간다. 지나면 큐브가 보일 때 다시 처음부터 시도한다
    captured_hold_s: float = 0.5   # 잡은 뒤 최소 이 시간은 정지한다
    captured_timeout_s: float = 6.0  # finish()가 오지 않아도 이 시간이 지나면 제어를 돌려준다


@dataclass
class Command:
    linear: float
    angular: float


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


class Approach:
    def __init__(self, cfg: ApproachConfig, on_captured=None):
        self.cfg = cfg
        self.on_captured = on_captured or (lambda: None)
        self.phase = 'IDLE'
        self.must_align = False     # 빈손 뒤 다시 들어갈 때 True. 큐브가 가까워도 먼저 정렬한다
        self.misses = 0             # 이번 큐브에서 빈손으로 닫힌 횟수
        self.cube_odom = None       # 마지막으로 확정한 큐브 위치 (오도메트리 x, y)
        self.cube_seen_t = None
        self.retry_until = 0.0
        self.creep_from = None
        self.creep_len = 0.0        # 이번 서행에서 갈 거리
        self.fine_align_t = None    # 서행 전에 옆 오차를 맞추기 시작한 시각
        self.last_linear = 0.0      # 직전에 낸 전진 속도 (카메라 지연 보정)
        self.phase_t = 0.0
        self.reason = ''
        self.finished = False

    def start(self):
        self.must_align = False
        self.misses = 0
        self.phase = 'SEARCH'
        self.cube_odom = None
        self.finished = False

    def missed(self, t):
        """그리퍼가 빈손으로 닫혔다. 큐브를 다시 찾는다(miss_retry_s 뒤부터). max_retries번 다시 잡으러 가도 못 잡으면
        give_up_s 동안 큐브를 무시한다. 안 그러면 보이는 큐브에 바로 다시 붙어 탐색으로 돌아가지 못한다."""
        self.cube_odom = None
        self.finished = False
        self.misses += 1
        giving_up = self.cfg.max_retries > 0 and self.misses > self.cfg.max_retries
        self.retry_until = t + (self.cfg.give_up_s if giving_up else self.cfg.miss_retry_s or self.cfg.retry_s)
        # 다시 들어갈 때는 큐브가 가까워도 먼저 정렬한다. 안 그러면 같은 선으로 들어가 큐브를 또 민다 (시뮬레이션 seed 11179)
        self.must_align = True
        if giving_up:
            self._set('SEARCH', t, f'빈손 {self.misses}번, {self.cfg.give_up_s:.0f}초 동안 큐브 무시')
            self.misses = 0
        else:
            self._set('SEARCH', t, f'빈손 {self.misses}번째, 다시 찾기')

    def finish(self):
        """확보 뒤 처리(그리퍼 닫기, 복귀 요청)가 끝났다고 알린다. 그 뒤 제어를 돌려준다."""
        self.finished = True

    def stop(self):
        self.phase = 'IDLE'

    def _set(self, phase, t, reason=''):
        self.phase, self.phase_t, self.reason = phase, t, reason
        self.fine_align_t = None

    def _remember(self, cube, pose, t):
        """확정된 큐브(로봇 기준 x, y)를 오도메트리 좌표로 저장한다."""
        px, py, yaw = pose
        back = self.last_linear * self.cfg.cam_latency_s     # 촬영 순간에는 이만큼 뒤에 있었다
        px, py = px - back * math.cos(yaw), py - back * math.sin(yaw)
        self.cube_odom = (px + cube.x * math.cos(yaw) - cube.y * math.sin(yaw),
                          py + cube.x * math.sin(yaw) + cube.y * math.cos(yaw))
        self.cube_seen_t = t

    def _relative(self, pose):
        """저장한 큐브 위치를 지금 로봇 기준 (전방, 좌측)으로 바꾼다."""
        px, py, yaw = pose
        dx, dy = self.cube_odom[0] - px, self.cube_odom[1] - py
        return dx * math.cos(yaw) + dy * math.sin(yaw), -dx * math.sin(yaw) + dy * math.cos(yaw)

    def _blocked(self, points, cube_dist):
        """로봇 앞 통로(폭 2 x corridor_half_m) 안, 큐브보다 앞에 LiDAR 점이 있으면 막힌 것이다."""
        limit = cube_dist - self.cfg.obstacle_margin_m
        return any(0.0 < x < limit and abs(y) <= self.cfg.corridor_half_m for x, y in points)

    def step(self, cube, pose, points, t):
        cmd = self._step(cube, pose, points, t)
        self.last_linear = cmd.linear if cmd is not None else 0.0
        return cmd

    def _step(self, cube, pose, points, t):
        """한 번 갱신한다.

        cube: 최신 /perception/cube (state, x, y, confidence 속성). 없으면 None
        pose: 오도메트리 (x, y, yaw)
        points: LiDAR 점들의 로봇 기준 (x, y) 목록
        반환: Command, 또는 제어를 넘겨받지 않을 때 None
        """
        c = self.cfg
        if self.phase in ('IDLE', 'DONE') or pose is None:
            return None

        fresh = cube is not None and cube.state == CUBE_TRACKING
        if fresh:
            self._remember(cube, pose, t)
        known = self.cube_odom is not None and t - self.cube_seen_t <= c.memory_s

        if self.phase == 'SEARCH':
            if t < self.retry_until or not fresh or cube.confidence < c.min_confidence:
                return None
            if math.hypot(cube.x, cube.y) > c.engage_m:
                return None
            self._set('ALIGN', t, '큐브 확정')

        if self.phase == 'CAPTURED':
            held = t - self.phase_t
            if (self.finished and held >= c.captured_hold_s) or held >= c.captured_timeout_s:
                self._set('DONE', t, '' if self.finished else '확보 처리 시간 초과')
                return None
            return Command(0.0, 0.0)

        if self.phase == 'CREEP':
            sx, sy = self.creep_from
            left = self.creep_len - math.hypot(pose[0] - sx, pose[1] - sy)
            if left <= 0.0:
                self._set('CAPTURED', t, '서행 거리 도달')
                self.on_captured()
                return Command(0.0, 0.0)
            if self._blocked(points, c.creep_distance_m):
                self._set('SEARCH', t, '서행 중 앞이 막힘')
                self.retry_until = t + c.retry_s
                return Command(0.0, 0.0)
            fast = c.creep_fast_speed > c.creep_speed and left > c.creep_final_m
            return Command(c.creep_fast_speed if fast else c.creep_speed, 0.0)

        # ALIGN, APPROACH
        if not known:
            self._set('SEARCH', t, '큐브를 놓침')
            return Command(0.0, 0.0)
        x, y = self._relative(pose)
        dist = math.hypot(x, y)
        bearing = math.atan2(y, x)

        creep_tol = c.align_tol_deg if self.must_align else c.realign_deg
        if dist <= c.creep_start_m and abs(bearing) <= math.radians(creep_tol):
            if c.creep_y_tol_m > 0.0 and abs(y) > c.creep_y_tol_m:
                if self.fine_align_t is None:
                    self.fine_align_t = t
                if t - self.fine_align_t < c.creep_align_timeout_s:
                    w = _clamp(c.turn_kp * bearing, -c.max_angular, c.max_angular)
                    return Command(0.0, math.copysign(max(abs(w), c.creep_align_min_w), bearing))
            self._set('CREEP', t, '사각지대 진입')
            self.creep_from = (pose[0], pose[1])
            # 서행 시작 거리는 빠를수록 creep_start_m보다 더 가까워진다(한 주기에 1 cm 넘게 감). 그만큼 덜 간다.
            self.creep_len = c.creep_distance_m - (c.creep_start_m - dist)
            return Command(c.creep_fast_speed if c.creep_fast_speed > c.creep_speed else c.creep_speed, 0.0)

        if self._blocked(points, dist):
            self._set('SEARCH', t, '큐브 앞이 막힘')
            self.retry_until = t + c.retry_s
            return Command(0.0, 0.0)

        if self.phase == 'ALIGN':
            if abs(bearing) <= math.radians(c.align_tol_deg):
                self._set('APPROACH', t)
            else:
                return Command(0.0, _clamp(c.turn_kp * bearing, -c.max_angular, c.max_angular))

        if abs(bearing) > math.radians(c.realign_deg) or (self.must_align and dist <= c.creep_start_m):
            self._set('ALIGN', t, '방향 크게 틀어짐')
            return Command(0.0, _clamp(c.turn_kp * bearing, -c.max_angular, c.max_angular))

        # pure pursuit: 큐브를 지나는 원호. 곡률 = 2y / d^2
        speed = c.slow_speed if dist <= c.slow_m else c.fast_speed
        curvature = 2.0 * y / (dist * dist)
        angular = _clamp(speed * curvature, -c.max_angular, c.max_angular)
        return Command(speed, angular)


def scan_points(ranges, angle_min, angle_increment, range_min, scan_yaw_deg, scan_direction,
                self_filter_range):
    """LiDAR 스캔을 로봇 기준 (x, y) 점으로 바꾼다. 각도 변환은 주행 노드(drive.yaml)와 같게 한다."""
    yaw = math.radians(scan_yaw_deg)
    out = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < max(range_min, self_filter_range):
            continue
        a = _wrap(yaw + scan_direction * (angle_min + i * angle_increment))
        out.append((r * math.cos(a), r * math.sin(a)))
    return out
