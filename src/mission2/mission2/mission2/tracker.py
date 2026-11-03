"""상대 로봇 추적 (ROS 없음). LiDAR 물체 중심을 프레임 사이에 짝지어 위치와 속도를 낸다.

입력은 field.py의 threat_centers를 오도메트리 좌표로 바꾼 점들이다 (노드가 바꾼다).
우리도 움직이므로 로봇 기준이 아니라 오도메트리 기준으로 추적해야 속도가 맞다.

물체마다 등속 Kalman 필터 [x, y, vx, vy]를 둔다 (팀원 실험 코드 mission2_bt_experiment.py의
_CVKalmanTrack과 같은 모델). 임무 1 큐브 추적기(cube_detector/tracker.py)와 같은 방식으로
  - 확정: 최근 confirm_window번 갱신 중 confirm_hits번 이상 보이면 확정. 잠깐 생긴 잡음 덩어리는 거른다
  - 유지: 확정 뒤 안 보여도 coast_s 동안 예측 위치로 유지 (다른 로봇·벽에 가려졌을 때)
  - 짝짓기: 예측 위치에서 gate_m 안의 가장 가까운 것. 여러 대라 전체에서 가까운 짝부터 정한다
"""
from collections import deque
from dataclasses import dataclass
import math
from typing import Deque, Iterable, List, Optional, Sequence, Tuple

import numpy as np

XY = Tuple[float, float]


@dataclass(frozen=True)
class TrackerConfig:
    measurement_sigma_m: float = 0.08      # 덩어리 중심 위치 오차 (보는 면이 바뀌면 중심이 움직인다)
    # 상대 가속 정도. 크면 속도 변화를 빨리 따라가지만 흔들린다. 위치 잡음 3 cm, 11.5 Hz에서 잰 값 (30회):
    #   0.5: 속도 오차 95% 0.05 m/s, 0.4 m/s로 출발한 상대를 0.3 m/s로 알아채기까지 0.83 s
    #   1.0: 0.09 m/s, 0.58 s   2.0: 0.14 m/s, 0.42 s
    acceleration_sigma_mps2: float = 1.0
    initial_velocity_sigma_mps: float = 0.5
    gate_m: float = 0.5                    # 예측 위치에서 이 안의 측정만 같은 물체로 본다
    confirm_hits: int = 3                  # 최근 confirm_window번 중 이만큼 보이면 확정
    confirm_window: int = 5
    tentative_timeout_s: float = 0.3       # 확정 전 이만큼 안 보이면 지운다
    coast_s: float = 1.0                   # 확정 뒤 이만큼 안 보여도 예측으로 유지
    max_speed_mps: float = 1.0             # 이보다 빠른 속도 추정은 잘라 낸다 (잘못 짝지은 경우)
    max_tracks: int = 8

    def __post_init__(self):
        positive = (self.measurement_sigma_m, self.acceleration_sigma_mps2, self.initial_velocity_sigma_mps,
                    self.gate_m, self.tentative_timeout_s, self.coast_s, self.max_speed_mps)
        if not all(math.isfinite(v) and v > 0.0 for v in positive):
            raise ValueError('tracker noise, gate, and times must be finite and positive')
        if not 1 <= self.confirm_hits <= self.confirm_window:
            raise ValueError('need 1 <= confirm_hits <= confirm_window')
        if self.max_tracks < 1:
            raise ValueError('max_tracks must be positive')


@dataclass(frozen=True)
class Opponent:
    """추적 결과 하나. 위치·속도는 오도메트리 기준."""
    track_id: int
    x: float
    y: float
    vx: float
    vy: float
    confirmed: bool
    unseen_s: float          # 마지막으로 측정이 붙은 뒤 지난 시간 (0이면 이번에 보임)
    hits: int                # 지금까지 측정이 붙은 횟수

    @property
    def xy(self) -> XY:
        return (self.x, self.y)

    @property
    def speed(self) -> float:
        return math.hypot(self.vx, self.vy)

    def predict(self, dt: float) -> XY:
        """dt초 뒤 위치 (등속 가정)."""
        return (self.x + self.vx * dt, self.y + self.vy * dt)

    def closest_approach(self, point: XY, horizon_s: float) -> Tuple[float, float]:
        """지금 속도로 horizon_s 안에 point(멈춰 있다고 봄)에 가장 가까워지는 (거리, 시각)."""
        rx, ry = self.x - point[0], self.y - point[1]
        v2 = self.vx * self.vx + self.vy * self.vy
        t = 0.0 if v2 < 1e-9 else max(0.0, min(horizon_s, -(rx * self.vx + ry * self.vy) / v2))
        return math.hypot(rx + self.vx * t, ry + self.vy * t), t

    def closing_speed(self, point: XY) -> float:
        """point 쪽으로 다가오는 속도 (m/s). 멀어지면 음수."""
        dx, dy = point[0] - self.x, point[1] - self.y
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return 0.0
        return (self.vx * dx + self.vy * dy) / d


class _Track:
    def __init__(self, track_id: int, z: XY, now_s: float, cfg: TrackerConfig):
        self.track_id = track_id
        self.x = np.array([z[0], z[1], 0.0, 0.0])
        self.P = np.diag([cfg.measurement_sigma_m ** 2] * 2 + [cfg.initial_velocity_sigma_mps ** 2] * 2)
        self.t = now_s
        self.last_seen = now_s
        self.hits = 1
        self.recent: Deque[bool] = deque([True], maxlen=cfg.confirm_window)
        self.confirmed = cfg.confirm_hits <= 1

    def predict(self, now_s: float, cfg: TrackerConfig) -> None:
        dt = now_s - self.t
        if dt <= 0.0:
            return
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        q = cfg.acceleration_sigma_mps2 ** 2
        block = np.array([[dt ** 4 / 4.0, dt ** 3 / 2.0], [dt ** 3 / 2.0, dt ** 2]]) * q
        Q = np.zeros((4, 4))
        Q[np.ix_((0, 2), (0, 2))] = block
        Q[np.ix_((1, 3), (1, 3))] = block
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self.t = now_s

    def correct(self, z: XY, now_s: float, cfg: TrackerConfig) -> None:
        H = np.array([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0]])
        R = np.eye(2) * cfg.measurement_sigma_m ** 2
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ (np.asarray(z) - H @ self.x)
        I_KH = np.eye(4) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T      # Joseph 형식: 반올림에도 P가 양의 정부호로 남는다
        speed = math.hypot(self.x[2], self.x[3])
        if speed > cfg.max_speed_mps:
            self.x[2:] *= cfg.max_speed_mps / speed
        self.last_seen = now_s
        self.hits += 1

    def mark(self, seen: bool, cfg: TrackerConfig) -> None:
        self.recent.append(seen)
        if not self.confirmed and sum(self.recent) >= cfg.confirm_hits:
            self.confirmed = True

    def output(self, now_s: float) -> Opponent:
        return Opponent(self.track_id, float(self.x[0]), float(self.x[1]), float(self.x[2]), float(self.x[3]),
                        self.confirmed, max(0.0, now_s - self.last_seen), self.hits)


class OpponentTracker:
    def __init__(self, cfg: Optional[TrackerConfig] = None):
        self.cfg = cfg or TrackerConfig()
        self._tracks: List[_Track] = []
        self._next_id = 1
        self._last_t: Optional[float] = None

    def reset(self) -> None:
        self._tracks.clear()
        self._next_id = 1
        self._last_t = None

    def update(self, now_s: float, detections: Iterable[XY]) -> Tuple[Opponent, ...]:
        """한 스캔의 물체 중심(오도메트리 x, y)으로 갱신하고 모든 추적(확정 전 포함)을 돌려준다."""
        c = self.cfg
        if not math.isfinite(now_s) or (self._last_t is not None and now_s < self._last_t):
            raise ValueError('tracker time must be finite and not go backwards')
        self._last_t = now_s
        zs = [tuple(map(float, z)) for z in detections
              if len(z) == 2 and all(math.isfinite(float(v)) for v in z)]
        for track in self._tracks:
            track.predict(now_s, c)

        # 전체에서 가까운 짝부터 정한다. 로봇이 서로 스쳐 지나갈 때 짝이 뒤바뀌는 것을 줄인다
        pairs = sorted((math.hypot(t.x[0] - z[0], t.x[1] - z[1]), ti, zi)
                       for ti, t in enumerate(self._tracks) for zi, z in enumerate(zs))
        used_t, used_z = set(), set()
        for dist, ti, zi in pairs:
            if dist > c.gate_m:
                break
            if ti in used_t or zi in used_z:
                continue
            used_t.add(ti)
            used_z.add(zi)
            self._tracks[ti].correct(zs[zi], now_s, c)
        for ti, track in enumerate(self._tracks):
            track.mark(ti in used_t, c)

        self._tracks = [t for t in self._tracks
                        if now_s - t.last_seen <= (c.coast_s if t.confirmed else c.tentative_timeout_s)]
        for zi, z in enumerate(zs):
            if zi not in used_z and len(self._tracks) < c.max_tracks:
                self._tracks.append(_Track(self._next_id, z, now_s, c))
                self._next_id += 1
        return tuple(t.output(now_s) for t in self._tracks)

    def confirmed(self, now_s: Optional[float] = None) -> Tuple[Opponent, ...]:
        """확정된 추적만. now_s를 주면 그 시각까지 예측한 위치로 낸다 (상태는 바꾸지 않는다)."""
        out = []
        for t in self._tracks:
            if not t.confirmed:
                continue
            o = t.output(t.t if now_s is None else now_s)
            if now_s is not None and now_s > t.t:
                x, y = o.predict(now_s - t.t)
                o = Opponent(o.track_id, x, y, o.vx, o.vy, True, o.unseen_s, o.hits)
            out.append(o)
        return tuple(out)


def approaching(opponents: Sequence[Opponent], point: XY, min_speed_mps: float) -> Tuple[Opponent, ...]:
    """point 쪽으로 min_speed_mps보다 빠르게 다가오는 상대만."""
    return tuple(o for o in opponents if o.closing_speed(point) > min_speed_mps)


def avoid_flags(points: Sequence[XY], opponents: Sequence[Opponent], point: XY,
                min_speed_mps: float, match_m: float) -> Tuple[bool, ...]:
    """LiDAR 물체(points, 오도메트리)마다 AVOID로 피할지.

    match_m 안의 가장 가까운 확정 상대가 point 쪽으로 min_speed_mps보다 빠르게 오면 True, 아니면(멈춤·멀어짐) False.
    짝지을 확정 상대가 없으면 True: 막 나타나 아직 확정되지 않은 물체는 속도를 몰라 피하는 쪽으로 둔다.
    멈춰 있는 로봇은 확정된 뒤(confirm_hits번) 피하지 않고 장애물로만 다룬다 (속도 명령은 clearances로 줄어든다)."""
    flags = []
    for p in points:
        near = [(math.hypot(o.x - p[0], o.y - p[1]), o) for o in opponents]
        near = [item for item in near if item[0] <= match_m]
        if not near:
            flags.append(True)
            continue
        flags.append(min(near, key=lambda item: item[0])[1].closing_speed(point) > min_speed_mps)
    return tuple(flags)
