"""HOLD 빈 곳 고르기 (ROS 없음). behavior_hold_spot: free일 때 behaviors.py가 쓴다.

큐브를 든 뒤 구석 대기 자리 대신 경기장 안쪽에서 상대가 없는 점을 골라 가서 선다.
상대가 다가와 FSM이 ESCAPE로 바꾸면 같은 비용으로 더 자주 다시 골라 그쪽으로 비킨다.
전략 시뮬레이션(시나리오 5개 × 150판, fsm.md 4절 '빈 곳 대기')에서 승률이 가장 높았던 방식이다:
  빈 곳에 서 있기 + 중앙 0.7 m 밖 54% (탈락 3%), 구석 대기 + 상대 반대쪽 탈출 48% (탈락 12%).
상대는 대부분 중앙 쪽에서 오므로 "상대 반대쪽"은 탈락선 두 개 사이 구석으로 몰린다.
비용에 "가까운 상대보다 바깥쪽에 서면 감점"을 넣어 상대 옆으로 비켜 안쪽으로 빠지게 한다.

후보 점: 두 탈락선에서 park_line_m 안쪽, 중앙에서 free_center_min_m 밖인 free_grid_m 간격 격자.
비용 (작을수록 좋음, 상대마다 더한다):
  free_w_move × 가는 거리
  + free_w_line × (free_line_soft_m - 탈락선까지)²        (선에 가까운 점 감점)
  + free_w_threat × exp(-예측 상대까지 / free_threat_scale_m)
  + free_w_race × (free_race_safety_s - (상대 도착 시간 - 우리 도착 시간))  (상대가 먼저 닿는 점 감점)
  + free_w_center_side × 가까움 × (상대의 선 거리 - 점의 선 거리)  (상대보다 바깥쪽 감점)
  + free_w_path × (free_path_clear_m - 가는 길과 예측 상대 사이)   (상대 앞을 지나는 길 감점)
지금 목표보다 free_hysteresis 넘게 좋아야 바꾼다. 비슷한 두 점 사이를 오가지 않게 하기 위해서다.

ROAM(큐브 없음)도 같은 비용을 쓴다(watch). 다만 중앙 제한 대신
  + roam_w_watch × (감시할 점까지 - roam_watch_m)²
을 더해 큐브(마지막으로 본 곳, 없으면 중앙)에서 roam_watch_m 떨어진 빈 곳을 고른다. 카메라로 큐브를 다시 찾기 위해서다.

좌표는 오도메트리다. 경기장 방향은 BehaviorConfig의 대기 자리 값(park_odom_*, park_face_odom_deg)에서 얻는다.
"""
import math
from typing import Optional, Sequence, Tuple

import numpy as np

XY = Tuple[float, float]


class FreeSpotPlanner:
    def __init__(self, cfg):
        """cfg: behaviors.BehaviorConfig."""
        self.cfg = cfg
        corner, n1, n2 = cfg.arena_frame()
        self._corner = np.array(corner)
        self._normals = np.array([n1, n2])     # 출발 구석 두 탈락선 쪽 단위 벡터
        self._side = np.array(cfg.inner_sides())   # 직사각형이면 두 축이 다르다
        half = self._side / 2.0
        ticks = [np.arange(cfg.park_line_m, side - cfg.park_line_m + 1e-9, cfg.free_grid_m) for side in self._side]
        grid = np.array([(a, b) for a in ticks[0] for b in ticks[1]])
        grid = grid[np.hypot(grid[:, 0] - half[0], grid[:, 1] - half[1]) >= cfg.free_center_min_m]
        self._grid = self.from_arena(grid)
        self.center = tuple(self.from_arena(np.array([half]))[0])
        self.goal: Optional[XY] = None
        self._planned_at = -math.inf

    def to_arena(self, points) -> np.ndarray:
        """오도메트리 점 → (첫째 탈락선까지, 둘째 탈락선까지). 출발 구석의 두 선 교점이 (0, 0)."""
        return -(np.atleast_2d(points) - self._corner) @ self._normals.T

    def from_arena(self, ab) -> np.ndarray:
        return self._corner - np.atleast_2d(ab) @ self._normals

    def line_distance(self, points) -> np.ndarray:
        """가장 가까운 탈락선까지 (안쪽이면 양수)."""
        ab = self.to_arena(points)
        return np.min(np.stack([ab[:, 0], ab[:, 1], self._side[0] - ab[:, 0], self._side[1] - ab[:, 1]]), axis=0)

    def face(self, spot: XY) -> float:
        """빈 곳에서 바라볼 방향 (오도메트리 rad). 중앙 반대쪽을 봐서 큐브가 몸 뒤(바깥쪽)에 오게 한다."""
        return math.atan2(spot[1] - self.center[1], spot[0] - self.center[0])

    def reset(self) -> None:
        self.goal = None
        self._planned_at = -math.inf

    def update(self, now_s: float, pose, opponents: Sequence, period_s: float,
               speed_mps: float, turn_rps: float, watch: Optional[XY] = None) -> XY:
        """period_s마다 다시 고르고 지금 목표를 돌려준다. watch를 주면 ROAM 감시 자리를 고른다."""
        if self.goal is None or now_s - self._planned_at >= period_s:
            self.goal = self.plan(pose, opponents, speed_mps, turn_rps, watch)
            self._planned_at = now_s
        return self.goal

    def plan(self, pose, opponents: Sequence, speed_mps: float, turn_rps: float,
             watch: Optional[XY] = None) -> XY:
        c = self.cfg
        me = np.array(pose[:2], dtype=float)
        candidates = [self._grid, me[None]]
        if self.goal is not None:
            candidates.append(np.array(self.goal)[None])
        P = np.vstack(candidates)
        D = P - me
        d_me = np.hypot(D[:, 0], D[:, 1])
        heading = np.arctan2(D[:, 1], D[:, 0])
        turn = np.abs(np.arctan2(np.sin(heading - pose[2]), np.cos(heading - pose[2])))
        t_us = d_me / speed_mps + np.where(d_me > 0.05, turn / turn_rps, 0.0)
        line = self.line_distance(P)

        cost = c.free_w_move * d_me
        cost += c.free_w_line * np.clip(c.free_line_soft_m - line, 0.0, None) ** 2
        for o in opponents:
            op = np.array(o.xy, dtype=float)
            ov = np.array((o.vx, o.vy), dtype=float)
            pred = op + ov * c.free_predict_s
            cost += c.free_w_threat * np.exp(-np.hypot(*(P - pred).T) / c.free_threat_scale_m)
            t_o = np.hypot(*(P - op).T) / max(float(np.hypot(*ov)), c.free_opp_speed_mps)
            cost += c.free_w_race * np.clip(c.free_race_safety_s - (t_o - t_us), 0.0, None)
            near = math.exp(-float(np.hypot(*(op - me))) / c.free_side_scale_m)
            cost += c.free_w_center_side * near * np.clip(float(self.line_distance(op)[0]) - line, 0.0, None)
            cost += c.free_w_path * np.clip(c.free_path_clear_m - _segment_distance(me, P, pred), 0.0, None)
        if watch is None:
            too_central = np.hypot(*(P - np.array(self.center)).T) < c.free_center_min_m
            cost = np.where(too_central, np.inf, cost)
        else:
            cost += c.roam_w_watch * (np.hypot(*(P - np.array(watch)).T) - c.roam_watch_m) ** 2

        best = int(np.argmin(cost))
        if self.goal is not None and cost[best] > cost[-1] - c.free_hysteresis:
            return self.goal
        return (float(P[best, 0]), float(P[best, 1]))


def _segment_distance(a: np.ndarray, B: np.ndarray, p: np.ndarray) -> np.ndarray:
    """점 p에서 선분 a→B[i]까지 거리 (B는 여러 점)."""
    AB = B - a
    length2 = np.sum(AB * AB, axis=1)
    t = np.clip(np.where(length2 > 1e-12, ((p - a) @ AB.T) / np.maximum(length2, 1e-12), 0.0), 0.0, 1.0)
    closest = a + AB * t[:, None]
    return np.hypot(*(closest - p).T)
