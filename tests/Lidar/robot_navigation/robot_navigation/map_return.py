"""지도 기반 주행: 주행하는 동안 점유 격자 지도를 만들고, 지도 위에서 목표까지 경로를 계획해 간다.

탐색할 때는 경기장 중앙으로, 복귀할 때는 출발 위치로 간다 (mission.py).

- 지도: 오도메트리 좌표계의 점유 격자(log-odds). 라이다 광선이 지나간 칸은 비어 있음, 끝 칸은 장애물.
  복귀 때는 본 적 없는 칸은 지나가지 않는다 (지나온 길 근처로만 계획). 탐색 때는 본 적 없는 칸도 빈칸으로 보고
  계획하며, 새 벽이 보이면 replan_period마다 다시 계획한다.
- 경로: 벽에서 hard_clearance 이상 떨어진 칸에서 A*. 벽에 가까울수록 비용을 더해 통로 가운데를 선호하고,
  직선으로 갈 수 있는 구간은 잇는다 (코너 가로지르기).
- 따라가기: 목표 점을 향해 돌면서 return_speed로 간다 (코너에서도 줄이지 않음). 정면이 가까우면 줄인다.
  목표 방향이 크게 틀어져 있으면 제자리에서 먼저 돈다.
- 실패(경로 없음, 앞이 막혀 움직이지 못함)하면 None을 돌려주고, mission이 경로를 지우고 다시 계획한다.

오도메트리가 어긋나면 지도와 실제가 어긋난다. 안전 장치는 라이다 정면 거리 감속·정지뿐이다.
ROS에 의존하지 않는다. numpy를 쓴다.
"""
import collections
import dataclasses
import heapq
import math
from dataclasses import dataclass

import numpy as np

from robot_navigation.gap_follower import DriveCommand, GapConfig, _clamp, _wrap, prepare_scan


@dataclass
class MapConfig:
    map_res: float = 0.05            # 격자 한 칸 크기 (m)
    map_half_size: float = 10.0      # 출발 위치를 중심으로 ±이 거리(m)까지 지도를 둔다
    map_range: float = 3.0           # 지도에 반영할 라이다 최대 거리 (m)
    hard_clearance: float = 0.15     # 라이다 중심이 벽에서 이보다 가까운 칸은 지나가지 않는다
    soft_clearance: float = 0.30     # 이 안에서는 벽에 가까울수록 비용을 더한다 (통로 가운데 선호)
    soft_weight: float = 3.0         # 벽에서 hard_clearance일 때 한 칸 비용에 더하는 배수
    shortcut_clearance: float = 0.18  # 직선으로 이어 코너를 가로지르는 것은 벽에서 이 이상 떨어진 칸으로만 한다
    # 경로 다듬기: 최단 거리와 최소 곡률의 가중 합을 통로 폭 안에서 최소화한다 (optimize_path). curv_weight < 0이면 끔
    curv_weight: float = 0.5         # 0: 최단 거리(안쪽 모서리에 붙어 꺾임), 1: 최소 곡률(통로 폭을 써서 크게 돎)
    opt_spacing: float = 0.10        # 다듬을 경로 점 간격 (m)
    opt_max_offset: float = 0.40     # 기준 경로(A*)에서 좌우로 이 거리(m)까지만 옮긴다
    path_lookahead: float = 0.18          # 경로를 따라 이만큼 앞의 점을 향해 간다 (짧을수록 코너를 덜 가로지른다)
    return_speed: float = 0.22       # 주행 속도 (탐색·복귀). 코너에서도 줄이지 않는다 (TB3 burger 최대 약 0.22)
    # 정면이 막히면(stop_distance 안) 경로의 먼 점 쪽으로 제자리에서 돈다. 정면이 spin_clear보다 가까우면 먼저 물러난다.
    # 2026-10-28 실기: 코너에 최대 속도로 들어가 벽 0.17 m 앞에 섰는데, 0.18 m 앞 목표 점이 거의 정면이라 돌지도 못하고 15초 서 있었다.
    far_look: float = 0.5            # 막혔을 때 돌 방향을 정하는 경로 위 거리 (m)
    spin_clear: float = 0.19         # 제자리에서 돌려면 정면이 이만큼 필요 (m, 라이다 중심). 그리퍼 끝 0.164 + 여유
    back_speed: float = 0.05         # 물러나는 속도 (m/s)
    rear_clear: float = 0.15         # 뒤가 이보다 가까우면 물러나지 않는다 (m, 라이다 중심. 뒤 끝 0.091 + 여유)
    # 탐색: 카메라로 본 바닥을 지도에 표시하고, 아직 못 본 곳 중 (경로 거리 + goal_bias × 중앙까지 거리)가 가장 작은 곳으로 간다.
    # 2026-10-28 실기: 중앙(코스 밖)으로만 가다가 옆으로 트인 곳을 지나쳐 큐브를 놓쳤다.
    cam_half_deg: float = 27.9       # 카메라 좌우 반화각 (도). D435i 컬러 640 px, fx 605
    cam_x: float = 0.13              # 카메라 렌즈가 라이다 중심보다 앞에 있는 거리 (m)
    cam_near: float = 0.18           # 렌즈에서 이보다 가까운 바닥은 카메라가 못 본다 (m)
    cam_range: float = 1.0           # 렌즈에서 이 거리까지의 바닥을 본 것으로 친다 (m). 큐브를 확실히 알아보는 거리 이하로
    goal_bias: float = 1.0           # 못 본 곳을 고를 때 중앙(규정 큐브 자리)까지 거리 1 m당 더하는 비용 (m). 0이면 가장 가까운 곳부터
    blacklist_radius: float = 0.3    # 가다가 막힌 목표 주변 이 거리(m) 안은 다시 고르지 않는다
    turn_cost: float = 0.5           # 뒤로 돌아야 하는(180도) 목표에 더하는 비용 (m). 각도에 비례
    switch_margin: float = 0.5       # 지금 목표가 아직 후보면 새 목표가 이만큼(m) 넘게 나을 때만 바꾼다
    min_speed: float = 0.05          # 움직이는 동안 최소 속도
    k_heading: float = 2.0           # 방향 오차(rad)당 회전 속도
    pivot_angle_deg: float = 70.0    # 목표 방향이 이보다 틀어져 있으면 제자리에서 먼저 돈다
    pivot_done_deg: float = 30.0     # 제자리 회전은 방향 오차가 이보다 작아지면 끝낸다
    replan_period: float = 1.0       # 경로를 다시 계획하는 간격 (초)
    stuck_time: float = 5.0          # 이 시간 동안 거의 못 움직이면 실패로 본다 (초)
    match_range: float = 0.12        # 스캔-지도 맞추기: 오도메트리 예측에서 이 거리(m)까지 위치를 찾아본다 (0이면 끔)
    match_angle_deg: float = 6.0     # 같은 방식으로 방향을 이 각도까지 찾아본다
    match_min_hit: float = 0.5       # 라이다 끝점의 이 비율 이상이 지도의 벽에 맞아야 보정을 받아들인다
    match_penalty: float = 0.003     # 예측에서 벗어난 정도에 대한 벌점 (0.05 m 또는 2도 벗어날 때마다). 0.03이면 작은 보정이 막혔다
    match_sigma: float = 0.025       # 점수판 폭: 장애물 칸에서 이 거리만큼 떨어지면 점수가 60%로 줄어든다 (m)


OCC_DELTA, FREE_DELTA, L_CLIP = 0.8, -0.3, 4.0
OCC_THR, FREE_THR = 0.3, -0.2


class GridMap:
    """점유 격자. L[iy, ix] > 0이면 장애물 쪽, < 0이면 빈 쪽 (log-odds).

    격자는 오도메트리 좌표를 origin 둘레로 theta만큼 돌린 축에 놓는다 (벽 방향에 맞춤). 바깥에는 오도메트리 좌표로만 주고받는다.
    2026-10-28 실기: 오도메트리 축은 브링업 때 로봇 방향이라 코스가 45도 돌아가 보였고, 5 cm 칸에서 비스듬한 벽이 계단 모양으로
    두꺼워져 400 mm 통로가 끊겼다 (탐색이 길 가운데서 멈춤, 복귀 "경로 없음").
    """

    def __init__(self, mcfg: MapConfig, origin, theta=0.0):
        self.px0, self.py0 = origin[0], origin[1]
        self.theta = theta
        self.c0, self.s0 = math.cos(theta), math.sin(theta)
        self.res = mcfg.map_res
        self.n = int(2 * mcfg.map_half_size / self.res)
        self.ox = origin[0] - mcfg.map_half_size
        self.oy = origin[1] - mcfg.map_half_size
        self.L = np.zeros((self.n, self.n), np.float32)
        self.box = None                     # 관측한 칸의 (ix0, ix1, iy0, iy1)
        self.seen = np.zeros((self.n, self.n), bool)   # 카메라로 본 바닥 칸

    def _to_grid_axes(self, x, y):
        dx, dy = x - self.px0, y - self.py0
        return self.px0 + self.c0 * dx + self.s0 * dy, self.py0 - self.s0 * dx + self.c0 * dy

    def _to_odom(self, x, y):
        dx, dy = x - self.px0, y - self.py0
        return self.px0 + self.c0 * dx - self.s0 * dy, self.py0 + self.s0 * dx + self.c0 * dy

    def _pose_in_grid(self, pose):
        x, y = self._to_grid_axes(pose[0], pose[1])
        return x, y, _wrap(pose[2] - self.theta)

    def cell(self, x, y):
        x, y = self._to_grid_axes(x, y)
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def center(self, ix, iy):
        return self.to_odom(ix, iy)

    def to_odom(self, fx, fy):
        """칸 좌표(실수 가능) → 칸 중심의 오도메트리 좌표."""
        return self._to_odom(self.ox + (fx + 0.5) * self.res, self.oy + (fy + 0.5) * self.res)

    def update(self, pose, angles, dists, max_range):
        """pose=(x, y, yaw), angles=로봇 기준 각도(rad, +왼쪽), dists=거리. 유효한 광선만 넘긴다."""
        if len(angles) == 0:
            return
        x, y, yaw = self._pose_in_grid(pose)
        res, n = self.res, self.n
        a = yaw + angles
        r = np.minimum(dists, max_range)
        k = np.arange(int(max_range / (res * 0.5)) + 1) * (res * 0.5)
        along = k[None, :] < (r[:, None] - res)
        xs = x + np.cos(a)[:, None] * k[None, :]
        ys = y + np.sin(a)[:, None] * k[None, :]
        fx = ((xs[along] - self.ox) / res).astype(np.int64)
        fy = ((ys[along] - self.oy) / res).astype(np.int64)
        ok = (fx >= 0) & (fx < n) & (fy >= 0) & (fy < n)
        free = np.unique(fy[ok] * n + fx[ok])
        hit = dists < max_range - 0.01
        hx = ((x + np.cos(a[hit]) * dists[hit] - self.ox) / res).astype(np.int64)
        hy = ((y + np.sin(a[hit]) * dists[hit] - self.oy) / res).astype(np.int64)
        ok = (hx >= 0) & (hx < n) & (hy >= 0) & (hy < n)
        occ = np.unique(hy[ok] * n + hx[ok])
        flat = self.L.reshape(-1)
        flat[free] = np.maximum(flat[free] + FREE_DELTA, -L_CLIP)
        flat[occ] = np.minimum(flat[occ] + OCC_DELTA, L_CLIP)
        touched = np.concatenate([free, occ])
        iy, ix = touched // n, touched % n
        box = (int(ix.min()), int(ix.max()), int(iy.min()), int(iy.max()))
        self.box = box if self.box is None else (
            min(self.box[0], box[0]), max(self.box[1], box[1]),
            min(self.box[2], box[2]), max(self.box[3], box[3]))

    def mark_seen(self, pose, angles, dists, mcfg: MapConfig):
        """카메라 화각(±cam_half_deg) 안 라이다 광선을 따라, 렌즈에서 cam_near~cam_range이고 벽 앞인 바닥 칸을 본 것으로 표시한다.
        로봇이 지나간 자리(반지름 0.25 m)도 본 것으로 친다 (렌즈 바로 앞은 안 보이지만 그 칸에 큐브가 있었다면 다가올 때 봤다)."""
        x, y, yaw = self._pose_in_grid(pose)
        res, n = self.res, self.n
        r0 = int(0.25 / res) + 1
        ix, iy = int((x - self.ox) / res), int((y - self.oy) / res)
        ys, xs = np.ogrid[-r0:r0 + 1, -r0:r0 + 1]
        disk = xs ** 2 + ys ** 2 <= r0 ** 2
        y0, y1, x0, x1 = max(iy - r0, 0), min(iy + r0 + 1, n), max(ix - r0, 0), min(ix + r0 + 1, n)
        self.seen[y0:y1, x0:x1] |= disk[y0 - iy + r0:y1 - iy + r0, x0 - ix + r0:x1 - ix + r0]
        use = np.abs(angles) <= math.radians(mcfg.cam_half_deg)
        if not use.any():
            return
        a, d = yaw + angles[use], dists[use] - mcfg.cam_x * np.cos(angles[use])   # 렌즈에서 잰 거리 (근사)
        far = np.minimum(d - 0.03, mcfg.cam_range)
        k = np.arange(mcfg.cam_near, mcfg.cam_range + 1e-9, res * 0.5)
        along = k[None, :] <= far[:, None]
        cx, cy = x + mcfg.cam_x * math.cos(yaw), y + mcfg.cam_x * math.sin(yaw)
        px = ((cx + np.cos(a)[:, None] * k[None, :])[along] - self.ox) / res
        py = ((cy + np.sin(a)[:, None] * k[None, :])[along] - self.oy) / res
        px, py = px.astype(np.int64), py.astype(np.int64)
        ok = (px >= 0) & (px < n) & (py >= 0) & (py < n)
        self.seen[py[ok], px[ok]] = True

    def match(self, pose, angles, dists, mcfg: MapConfig):
        """오도메트리로 예측한 자세 주변에서 현재 스캔이 지도의 벽에 가장 잘 맞는 자세를 찾는다.

        후보 자세마다 라이다 끝점이 (한 칸 부풀린) 장애물 칸에 떨어지는 비율을 세고, 예측에서 벗어난 만큼 벌점을 뺀다.
        큰 격자로 먼저 찾고 작은 격자로 다듬는다. 맞는 칸이 적으면(지도가 아직 없거나 특징이 없으면) 예측을 그대로 쓴다.
        """
        if self.box is None or mcfg.match_range <= 0.0 or len(angles) < 20:
            return pose
        use = dists < min(mcfg.map_range, 2.5)
        angles, dists = angles[use][::2], dists[use][::2]
        if len(angles) < 20:
            return pose
        ix0, ix1, iy0, iy1 = self.box
        sub = self.L[iy0:iy1 + 1, ix0:ix1 + 1] > OCC_THR
        if sub.sum() < 30:
            return pose
        # 장애물 칸까지 거리에 따라 부드럽게 줄어드는 점수판 (가우시안, 표준편차 match_sigma)
        sigma = mcfg.match_sigma
        reach = int(math.ceil(3 * sigma / self.res))
        dist = np.full(sub.shape, 99.0, np.float32)
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                d = math.hypot(dx, dy) * self.res
                if d > 3 * sigma:
                    continue
                dist = np.where(np.roll(np.roll(sub, dy, axis=0), dx, axis=1) & (d < dist), d, dist)
        field = np.exp(-0.5 * (dist / sigma) ** 2).astype(np.float32)
        h, w = field.shape
        px, py = np.cos(angles) * dists, np.sin(angles) * dists
        x0, y0, yaw0 = self._pose_in_grid(pose)

        def evaluate(dxs, dys, dths):
            best = (-1e9, 0.0, 0.0, 0.0, 0.0)
            for dth in dths:
                c, s_ = math.cos(yaw0 + dth), math.sin(yaw0 + dth)
                wx = (x0 + c * px - s_ * py)[None, None, :] + dxs[:, None, None]
                wy = (y0 + s_ * px + c * py)[None, None, :] + dys[None, :, None]
                ix = ((wx - self.ox) / self.res).astype(np.int64) - ix0
                iy = ((wy - self.oy) / self.res).astype(np.int64) - iy0
                ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
                hit = np.where(ok, field[np.clip(iy, 0, h - 1), np.clip(ix, 0, w - 1)], 0.0).mean(axis=2)
                pen = mcfg.match_penalty * ((dxs[:, None] ** 2 + dys[None, :] ** 2) / 0.05 ** 2
                                            + (dth / math.radians(2.0)) ** 2)
                score = hit - pen
                k = int(np.argmax(score))
                i, j = divmod(k, len(dys))
                if score[i, j] > best[0]:
                    best = (float(score[i, j]), float(hit[i, j]), float(dxs[i]), float(dys[j]), dth)
            return best

        r, a = mcfg.match_range, math.radians(mcfg.match_angle_deg)
        zero = evaluate(np.zeros(1), np.zeros(1), [0.0])
        score, hit, dx, dy, dth = evaluate(np.linspace(-r, r, 7), np.linspace(-r, r, 7), np.linspace(-a, a, 7))
        score, hit, dx2, dy2, dth2 = evaluate(dx + np.linspace(-r / 3, r / 3, 5), dy + np.linspace(-r / 3, r / 3, 5),
                                              dth + np.linspace(-a / 3, a / 3, 5))
        # 세 번째: 1 cm 안쪽·0.5도 안쪽까지 다듬는다 (두 번째 격자 간격이 2 cm라서 위치가 그만큼 흔들렸다)
        score, hit, dx3, dy3, dth3 = evaluate(dx2 + np.linspace(-0.01, 0.01, 5), dy2 + np.linspace(-0.01, 0.01, 5),
                                              dth2 + np.linspace(-math.radians(0.5), math.radians(0.5), 5))
        if hit < mcfg.match_min_hit or score < zero[0] + 0.01:
            return pose
        x, y = self._to_odom(x0 + dx3, y0 + dy3)
        return (x, y, _wrap(yaw0 + dth3 + self.theta))

    def planning_grid(self, mcfg: MapConfig, include=(), unknown_free=False):
        """(지나갈 수 있는 칸, 추가 비용, 부분 배열의 (ix0, iy0), 벽까지 거리). 관측한 범위(와 include 칸)만 잘라 쓴다.

        unknown_free면 본 적 없는 칸도 지나갈 수 있다고 본다 (탐색: 가 보지 않은 쪽으로도 계획하고, 벽이 보이면 다시 계획).
        """
        margin = int(math.ceil(mcfg.soft_clearance / self.res)) + 2
        bx0, bx1, by0, by1 = self.box
        for cx, cy in include:
            bx0, bx1, by0, by1 = min(bx0, cx), max(bx1, cx), min(by0, cy), max(by1, cy)
        ix0 = max(bx0 - margin, 0)
        ix1 = min(bx1 + margin, self.n - 1)
        iy0 = max(by0 - margin, 0)
        iy1 = min(by1 + margin, self.n - 1)
        sub = self.L[iy0:iy1 + 1, ix0:ix1 + 1]
        occ = sub > OCC_THR
        known_free = ~occ if unknown_free else (sub < FREE_THR) & ~occ
        dist = np.full(sub.shape, 99.0, np.float32)
        reach = int(math.ceil(mcfg.soft_clearance / self.res))
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                d = math.hypot(dx, dy) * self.res
                if d > mcfg.soft_clearance:
                    continue
                shifted = np.roll(np.roll(occ, dy, axis=0), dx, axis=1)
                dist = np.where(shifted & (d < dist), d, dist)
        trav = known_free & (dist >= mcfg.hard_clearance)
        span = max(mcfg.soft_clearance - mcfg.hard_clearance, 1e-6)
        extra = mcfg.soft_weight * np.clip((mcfg.soft_clearance - dist) / span, 0.0, 1.0)
        return trav, extra, (ix0, iy0), dist


def astar(trav, extra, start, goal):
    """8방향 A*. trav는 bool 배열[y, x], start·goal은 (x, y) 칸. 경로(칸 목록) 또는 None."""
    h, w = trav.shape
    t = trav.tolist()
    e = extra.tolist()
    sx, sy = start
    gx, gy = goal
    if not (0 <= sx < w and 0 <= sy < h and 0 <= gx < w and 0 <= gy < h):
        return None
    sqrt2 = math.sqrt(2.0)

    def heuristic(x, y):
        dx, dy = abs(x - gx), abs(y - gy)
        return (dx + dy) + (sqrt2 - 2.0) * min(dx, dy)

    best = {(sx, sy): 0.0}
    parent = {}
    heap = [(heuristic(sx, sy), 0.0, sx, sy)]
    while heap:
        _, g, x, y = heapq.heappop(heap)
        if (x, y) == (gx, gy):
            path = [(x, y)]
            while (x, y) in parent:
                x, y = parent[(x, y)]
                path.append((x, y))
            return path[::-1]
        if g > best.get((x, y), math.inf):
            continue
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h) or not t[ny][nx]:
                continue
            if dx and dy and not (t[y][nx] and t[ny][x]):
                continue                                      # 모서리를 스치며 대각선으로 지나가지 않는다
            step = (sqrt2 if dx and dy else 1.0) * (1.0 + e[ny][nx])
            ng = g + step
            if ng < best.get((nx, ny), math.inf):
                best[(nx, ny)] = ng
                parent[(nx, ny)] = (x, y)
                heapq.heappush(heap, (ng + heuristic(nx, ny), ng, nx, ny))
    return None


def wall_direction(yaw, angles, dists):
    """스캔에서 벽 방향(90도 접음)을 오도메트리 각도로. 이웃한 점을 잇는 짧은 선분 방향의 4배각 평균. 점이 적으면 yaw."""
    x, y = dists * np.cos(angles), dists * np.sin(angles)
    dx, dy = np.diff(x), np.diff(y)
    seg = np.hypot(dx, dy)
    use = (seg > 0.01) & (seg < 0.08)
    if use.sum() < 30:
        return yaw
    phi = np.arctan2(dy[use], dx[use])
    return _wrap(yaw + math.atan2(np.sin(4 * phi).sum(), np.cos(4 * phi).sum()) / 4)


def closest_reachable(trav, start, goal):
    """start에서 trav 칸으로 갈 수 있는 칸 중 goal에 가장 가까운 칸 (x, y). astar와 같은 8방향·모서리 규칙."""
    h, w = trav.shape
    t = trav.tolist()
    sx, sy = start
    if not (0 <= sx < w and 0 <= sy < h) or not t[sy][sx]:
        return None
    gx, gy = goal
    best, best_d = (sx, sy), (sx - gx) ** 2 + (sy - gy) ** 2
    seen = {(sx, sy)}
    queue = collections.deque([(sx, sy)])
    while queue:
        x, y = queue.popleft()
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            nx, ny = x + dx, y + dy
            if (nx, ny) in seen or not (0 <= nx < w and 0 <= ny < h) or not t[ny][nx]:
                continue
            if dx and dy and not (t[y][nx] and t[ny][x]):
                continue
            seen.add((nx, ny))
            queue.append((nx, ny))
            d = (nx - gx) ** 2 + (ny - gy) ** 2
            if d < best_d:
                best, best_d = (nx, ny), d
    return best


def shortcut(path, safe):
    """직선으로 갈 수 있는 구간을 이어 꺾임을 줄인다 (칸 좌표 경로). safe는 이어도 되는 칸(bool 목록)."""
    trav = safe
    def clear(a, b):
        n = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 2) + 1
        for i in range(n + 1):
            x = int(round(a[0] + (b[0] - a[0]) * i / n))
            y = int(round(a[1] + (b[1] - a[1]) * i / n))
            if not trav[y][x]:
                return False
        return True

    out, i = [path[0]], 0
    while i < len(path) - 1:
        j = len(path) - 1
        while j > i + 1 and not clear(path[i], path[j]):
            j -= 1
        out.append(path[j])
        i = j
    return out


CURV_SCALE = 0.1   # 곡률 항 길이 척도 (m). 이 값으로 두 항의 크기를 맞춰 curv_weight 0.5가 중간쯤이 되게 했다


def _resample(pts, step):
    """꺾은선 pts(N×2)를 간격 step으로 다시 나눈다. 끝점은 그대로 둔다."""
    seg = np.hypot(*np.diff(pts, axis=0).T)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(int(round(s[-1] / step)), 1)
    u = np.linspace(0.0, s[-1], n + 1)
    return np.column_stack([np.interp(u, s, pts[:, 0]), np.interp(u, s, pts[:, 1])])


def _box_qp(H, f, lo, hi, iters=50):
    """min ½αᵀHα + fᵀα, lo ≤ α ≤ hi. 경계를 넘은 변수를 경계에 묶고, 안쪽으로 당기는 것은 풀어 주는 활성 집합 방식."""
    n = len(f)
    alpha = np.clip(np.zeros(n), lo, hi)
    fixed = lo >= hi
    for _ in range(iters):
        free = ~fixed
        if free.any():
            rhs = -f[free] - H[np.ix_(free, ~free)] @ alpha[~free]
            alpha[free] = np.linalg.solve(H[np.ix_(free, free)], rhs)
        over = free & ((alpha < lo - 1e-9) | (alpha > hi + 1e-9))
        alpha = np.clip(alpha, lo, hi)
        if over.any():
            fixed |= over
            continue
        g = H @ alpha + f
        release = fixed & (lo < hi) & (((alpha <= lo) & (g < 0)) | ((alpha >= hi) & (g > 0)))
        if not release.any():
            break
        fixed &= ~release
    return alpha


def optimize_path(ref, safe, trav, res, mcfg: MapConfig):
    """최단 거리와 최소 곡률의 균형을 맞춘 경로 (칸 좌표 N×2 배열). 만들 수 없으면 None.

    기준 경로(A* 칸)의 각 점을 그 점의 법선 방향으로 α만큼 옮긴다. α는 safe 칸 안에서만(통로 폭) 움직인다.
      J = (1 - w)·Σ|p[i+1] - p[i]|²  +  w·(ℓ/Δs)²·Σ|p[i-1] - 2p[i] + p[i+1]|²
    첫 항은 점 간격이 같을 때 경로 길이에 비례하고(최단 거리), 둘째 항은 곡률² 적분에 비례한다(최소 곡률).
    두 항 모두 α의 2차식이라 상자 제약 2차 계획(_box_qp)으로 푼다. 시작·끝 점은 옮기지 않는다.
    결과의 모든 구간이 trav 칸만 지나야 받아들인다.
    """
    w = min(max(mcfg.curv_weight, 0.0), 1.0)
    step = mcfg.opt_spacing / res
    P = _resample(np.asarray(ref, dtype=np.float64), step)
    n = len(P)
    if n < 4:
        return None
    # 법선: 앞뒤 두 점 사이 방향에 수직 (A* 칸 경로의 계단 모양을 무시한다)
    k = 2
    T = P[np.minimum(np.arange(n) + k, n - 1)] - P[np.maximum(np.arange(n) - k, 0)]
    T /= np.maximum(np.hypot(T[:, 0], T[:, 1]), 1e-9)[:, None]
    N = np.column_stack([-T[:, 1], T[:, 0]])
    # 통로 폭: 법선 양쪽으로 safe 칸이 이어지는 거리
    h, wd = safe.shape
    ds = np.arange(0.0, mcfg.opt_max_offset / res + 1e-9, 0.5)
    bounds = []
    for side in (1.0, -1.0):
        q = P[:, None, :] + side * ds[None, :, None] * N[:, None, :]
        ix, iy = np.rint(q[..., 0]).astype(int), np.rint(q[..., 1]).astype(int)
        inside = (ix >= 0) & (ix < wd) & (iy >= 0) & (iy < h)
        ok = inside & safe[np.clip(iy, 0, h - 1), np.clip(ix, 0, wd - 1)]
        run = np.cumprod(ok, axis=1).sum(axis=1)              # 0부터 이어진 safe 칸 수
        bounds.append(np.where(run > 0, ds[np.maximum(run - 1, 0)], 0.0))
    hi, lo = bounds[0], -bounds[1]
    lo[[0, -1]] = hi[[0, -1]] = 0.0
    # 2차 형식: Q = (1-w)·D1ᵀD1 + w·c·D2ᵀD2 (칸 단위라 c = (ℓ / Δs)²)
    D1 = np.diff(np.eye(n), axis=0)
    D2 = np.diff(np.eye(n), 2, axis=0)
    c = (CURV_SCALE / mcfg.opt_spacing) ** 2
    Q = (1.0 - w) * D1.T @ D1 + w * c * D2.T @ D2
    nx, ny = N[:, 0], N[:, 1]
    H = nx[:, None] * Q * nx[None, :] + ny[:, None] * Q * ny[None, :] + 1e-9 * np.eye(n)
    f = nx * (Q @ P[:, 0]) + ny * (Q @ P[:, 1])
    t = trav.tolist()

    def blocked(a, b):
        m = int(max(abs(b[0] - a[0]), abs(b[1] - a[1])) * 8) + 1   # 칸당 8번 본다. 2번이면 모서리 칸을 건너뛰었다
        for u in np.linspace(0.0, 1.0, m + 1):
            x, y = int(round(a[0] + (b[0] - a[0]) * u)), int(round(a[1] + (b[1] - a[1]) * u))
            if not (0 <= x < wd and 0 <= y < h and t[y][x]):
                return True
        return False

    # 점은 safe 칸 안에 있어도 점 사이 구간이 안쪽 모서리를 가로지를 수 있다.
    # 막힌 구간 양 끝 점의 이동 범위를 지금 이동량의 절반으로 줄여 다시 푼다. α = 0(기준 경로)은 trav 위에 있다.
    for _ in range(8):
        alpha = _box_qp(H, f, lo, hi)
        out = P + alpha[:, None] * N
        bad = [i for i in range(n - 1) if blocked(out[i], out[i + 1])]
        if not bad:
            return out
        for i in {j for b in bad for j in (b, b + 1)}:
            if alpha[i] > 0:
                hi[i] = alpha[i] * 0.5
            else:
                lo[i] = alpha[i] * 0.5
    return None


class MapReturn:
    """스캔마다 지도를 갱신하고(update), 목표(goal)까지 경로를 계획해 따라간다(step).

    탐색: goal = 경기장 중앙, unknown_free = True. 복귀: goal = 출발 위치, unknown_free = False.
    """

    def __init__(self, cfg: GapConfig, mcfg: MapConfig, home):
        self.cfg, self.mcfg = cfg, mcfg
        self.map = GridMap(mcfg, home)
        self.home = home
        self.goal = home                 # 경로 목표 (x, y)
        self.unknown_free = False        # 본 적 없는 칸도 지나갈 수 있다고 보고 계획할지
        self.closest = False             # 탐색: 목표까지 길이 없고, 갈 수 있는 곳 중 목표에 가장 가까운 곳에 이미 와 있음
        self.path = None                 # 월드 좌표 점 목록
        self.next_plan = 0.0
        self.pivot = 0.0                 # 제자리 회전 중이면 회전 방향(+1, -1)
        self.spin_dir = 0.0              # 정면이 막혀 도는 중이면 그 방향. 풀릴 때까지 유지한다 (좌우로 번갈아 돌며 제자리에 갇혔다, 10/28)
        self.last_progress_pose = None
        self.last_progress_t = 0.0
        self.failed = ''
        self.est = None                  # 지도 좌표에서 본 로봇 자세 (오도메트리를 스캔-지도 맞추기로 보정한 값). 첫 스캔 전에는 없음
        self.locked = None               # 출발 스캔 맞추기(homing.py)로 잰 자세. 있으면 지도 맞추기 대신 이것을 쓴다
        self.prev_odom = None

    def set_goal(self, goal, unknown_free):
        """목표를 바꾸고 경로·진행 기록을 지운다."""
        self.goal = goal
        self.unknown_free = unknown_free
        self.reset_follow()
        self.next_plan = -math.inf       # 바로 계획한다

    def reset_follow(self):
        """다음 스텝에서 경로를 새로 계획하고, 못 움직임 판단도 처음부터 한다."""
        self.path = None
        self.pivot = 0.0
        self.spin_dir = 0.0
        self.last_progress_pose = None
        self.failed = ''

    def update(self, ranges, angle_min, inc, range_min, odom_pose):
        """매 스캔마다 부른다. 오도메트리 변화로 지도 좌표 자세를 예측하고, 스캔을 지도에 맞춰 보정한 뒤 지도를 갱신한다.

        라이다 각도 변환은 prepare_scan과 같다.
        """
        cfg = self.cfg
        r = np.asarray(ranges, dtype=np.float64)
        i = np.arange(len(r))
        yaw = math.radians(cfg.scan_yaw_deg) + cfg.scan_direction * (angle_min + i * inc)
        ang = np.arctan2(np.sin(yaw), np.cos(yaw))
        ok = np.isfinite(r) & (r >= max(range_min, cfg.self_filter_range))
        if self.prev_odom is None:
            pred = odom_pose
        else:
            px, py, pth = self.prev_odom
            dx, dy = odom_pose[0] - px, odom_pose[1] - py
            lx, ly = math.cos(pth) * dx + math.sin(pth) * dy, -math.sin(pth) * dx + math.cos(pth) * dy
            ex, ey, eth = self.est
            pred = (ex + math.cos(eth) * lx - math.sin(eth) * ly, ey + math.sin(eth) * lx + math.cos(eth) * ly,
                    _wrap(eth + _wrap(odom_pose[2] - pth)))
        self.prev_odom = odom_pose
        if self.map.box is None:
            # 첫 스캔: 벽 방향에 격자 축을 맞춘다
            self.map = GridMap(self.mcfg, self.home, wall_direction(pred[2], ang[ok], r[ok]))
        self.est = self.locked if self.locked is not None else self.map.match(pred, ang[ok], r[ok], self.mcfg)
        self.map.update(self.est, ang[ok], r[ok], self.mcfg.map_range)
        self.map.mark_seen(self.est, ang[ok], r[ok], self.mcfg)

    def explore_target(self, pose, center, blacklist, current=None):
        """갈 수 있는 칸 중 (카메라로 아직 못 본 칸 또는 경계 칸 근처) (경로 거리 + goal_bias × center까지 거리)가 가장 작은
        칸의 월드 좌표. 없으면 None.

        경계 칸: 빈 칸인데 바로 옆이 모르는 칸(라이다가 아직 못 봄). 코너 너머처럼 라이다가 가려진 곳이다. 거기 가면 너머가 보인다.
        2026-10-28 실기: 못 본 칸만 고르자 코너 너머(모르는 칸)는 후보가 아니어서 코너에서 돌아섰다.
        로봇 0.3 m 안 칸은 고르지 않는다 (가서 봐도 안 풀리는 경계에 계속 머물지 않게).
        돌아야 하는 각도만큼 비용을 더하고(turn_cost), 지금 목표(current)가 아직 후보면 새 목표가 switch_margin 넘게 나을 때만 바꾼다.
        10/28 실기: 양쪽 후보의 점수가 비슷해 1초마다 앞뒤로 목표가 바뀌며 제자리에서 계속 돌았다.
        """
        m, mc = self.map, self.mcfg
        if m.box is None:
            return None
        sx, sy = m.cell(pose[0], pose[1])
        trav, _, (ox, oy), _ = m.planning_grid(mc, include=((sx, sy),))
        h, w = trav.shape
        start = (sx - ox, sy - oy)
        if not (0 <= start[0] < w and 0 <= start[1] < h):
            return None
        open_r = int(0.14 / m.res)
        ys, xs = np.ogrid[:h, :w]
        near = (xs - start[0]) ** 2 + (ys - start[1]) ** 2 <= open_r ** 2
        trav = trav | (near & (m.L[oy:oy + h, ox:ox + w] < FREE_THR))
        t = trav.tolist()
        if not t[start[1]][start[0]]:
            return None
        L = m.L[oy:oy + h, ox:ox + w]
        unknown = (L >= FREE_THR) & (L <= OCC_THR)
        free = L < FREE_THR
        adj = np.zeros_like(unknown)
        adj[1:, :] |= unknown[:-1, :]
        adj[:-1, :] |= unknown[1:, :]
        adj[:, 1:] |= unknown[:, :-1]
        adj[:, :-1] |= unknown[:, 1:]
        frontier = free & adj
        reach = int(math.ceil(0.25 / m.res))
        near_frontier = np.zeros_like(frontier)
        for dy in range(-reach, reach + 1):
            for dx in range(-reach, reach + 1):
                if dx * dx + dy * dy <= reach * reach:
                    near_frontier |= np.roll(np.roll(frontier, dy, axis=0), dx, axis=1)
        unseen = (~m.seen[oy:oy + h, ox:ox + w] | near_frontier).tolist()
        sqrt2 = math.sqrt(2.0)
        best, best_score = None, math.inf
        cur_cell = None if current is None else m.cell(*current)
        cur_score = math.inf
        dist = {start: 0.0}
        heap = [(0.0, start[0], start[1])]
        while heap:
            d, x, y = heapq.heappop(heap)
            if d > dist[(x, y)]:
                continue
            if unseen[y][x]:
                wx, wy = m.center(x + ox, y + oy)
                if math.hypot(wx - pose[0], wy - pose[1]) > 0.3 and all(math.hypot(wx - bx, wy - by) > mc.blacklist_radius for bx, by in blacklist):
                    turn = abs(_wrap(math.atan2(wy - pose[1], wx - pose[0]) - pose[2]))
                    score = (d * m.res + mc.goal_bias * math.hypot(wx - center[0], wy - center[1])
                             + mc.turn_cost * turn / math.pi)
                    if score < best_score:
                        best, best_score = (wx, wy), score
                    if cur_cell is not None and (x + ox, y + oy) == cur_cell:
                        cur_score = score
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = x + dx, y + dy
                if not (0 <= nx < w and 0 <= ny < h) or not t[ny][nx]:
                    continue
                if dx and dy and not (t[y][nx] and t[ny][x]):
                    continue
                nd = d + (sqrt2 if dx and dy else 1.0)
                if nd < dist.get((nx, ny), math.inf):
                    dist[(nx, ny)] = nd
                    heapq.heappush(heap, (nd, nx, ny))
        if cur_score <= best_score + mc.switch_margin:
            return current
        return best

    def plan(self, pose):
        """현재 자세에서 목표까지 경로를 계획한다. 없으면 False."""
        m, mc = self.map, self.mcfg
        if m.box is None:
            return False
        if self._plan(pose, mc):
            return True
        # 길이 없으면 벽 여유를 3 cm 줄여 한 번 더 (비스듬한 좁은 곳에서 길이 끊겨 복귀 중 섰다, 10/28)
        return self._plan(pose, dataclasses.replace(mc, hard_clearance=mc.hard_clearance - 0.03,
                                                    shortcut_clearance=mc.shortcut_clearance - 0.03))

    def _plan(self, pose, mc):
        m = self.map
        sx, sy = m.cell(pose[0], pose[1])
        gx, gy = m.cell(*self.goal[:2])
        trav, extra, (ox, oy), dist = m.planning_grid(mc, include=((sx, sy), (gx, gy)),
                                                      unknown_free=self.unknown_free)
        start, goal = (sx - ox, sy - oy), (gx - ox, gy - oy)
        h, w = trav.shape
        if not (0 <= start[0] < w and 0 <= start[1] < h and 0 <= goal[0] < w and 0 <= goal[1] < h):
            return False
        # 벽에 가까워 지나갈 수 없다고 표시된 출발·도착 칸 주변은 열어 준다 (빠져나오고 들어갈 수 있게)
        open_r = int(0.14 / m.res)
        for cx, cy in (start, goal):
            ys, xs = np.ogrid[:h, :w]
            near = (xs - cx) ** 2 + (ys - cy) ** 2 <= open_r ** 2
            known_free = m.L[oy:oy + h, ox:ox + w] < (OCC_THR if self.unknown_free else FREE_THR)
            trav = trav | (near & known_free)
        cells = astar(trav, extra, start, goal)
        end = self.goal
        self.closest = False
        if cells is None and self.unknown_free:
            # 탐색 목표가 벽 너머(시험 코스 밖 등)라 길이 없으면, 갈 수 있는 곳 중 목표에 가장 가까운 곳으로 간다.
            # 2026-10-28 실기: 닫힌 시험 코스 밖에 중앙이 있어 코스를 다 본 뒤 "경로 없음"으로 마지막 코너에 섰다.
            near = closest_reachable(trav, start, goal)
            if near is None or math.hypot(near[0] - start[0], near[1] - start[1]) * m.res < 0.10:
                self.closest = True
                return False
            cells = astar(trav, extra, start, near)
            end = m.center(near[0] + ox, near[1] + oy)
        if cells is None:
            return False
        safe = trav & (dist >= mc.shortcut_clearance)
        smooth = None
        if mc.curv_weight >= 0.0:
            smooth = optimize_path(cells, safe, trav, m.res, mc)
        if smooth is not None:
            self.path = [m.to_odom(cx + ox, cy + oy) for cx, cy in smooth]
        else:
            # 다듬기를 끄거나 실패하면 직선으로 이을 수 있는 구간만 잇는다
            cells = shortcut(cells, safe.tolist())
            self.path = [m.center(cx + ox, cy + oy) for cx, cy in cells]
        self.path[0] = (pose[0], pose[1])
        self.path[-1] = (end[0], end[1])
        return True

    def _point_at(self, pose, ahead):
        """경로에서 현재 위치에 가장 가까운 점을 기준으로 ahead만큼 앞의 점과 도착 여부."""
        x, y = pose[0], pose[1]
        pts = self.path
        best, bi, bu = math.inf, 0, 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
            d = math.hypot(x - (ax + u * dx), y - (ay + u * dy))
            if d < best:
                best, bi, bu = d, i, u
        px = pts[bi][0] + (pts[bi + 1][0] - pts[bi][0]) * bu if len(pts) > 1 else pts[0][0]
        py = pts[bi][1] + (pts[bi + 1][1] - pts[bi][1]) * bu if len(pts) > 1 else pts[0][1]
        remaining = ahead
        for i in range(bi, len(pts) - 1):
            bx, by = pts[i + 1]
            seg = math.hypot(bx - px, by - py)
            if seg >= remaining and seg > 0:
                u = remaining / seg
                return (px + (bx - px) * u, py + (by - py) * u), False
            remaining -= seg
            px, py = bx, by
        return pts[-1], True

    def step(self, ranges, angle_min, inc, range_min, odom_pose, t, dt):
        """복귀 한 스텝. DriveCommand를 돌려주고, 계획·진행이 안 되면 None. 자세는 지도 좌표 추정값을 쓴다."""
        cfg, mc = self.cfg, self.mcfg
        self.update(ranges, angle_min, inc, range_min, odom_pose)
        pose = self.est
        if self.path is None or t >= self.next_plan:
            if not self.plan(pose):
                self.failed = '목표에 더 가까이 갈 수 없음' if self.closest else '경로 없음'
                return None
            self.next_plan = t + mc.replan_period
        scan = prepare_scan(ranges, angle_min, inc, range_min, cfg, cfg.max_range)
        if scan is None:
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        angles, dists, front, front_unknown = scan
        if front_unknown:
            # 정면 광선에 무효값(0)이 많으면 라이다만으로는 정면을 모른다. 트인 통로 가운데를 달리면 먼 곳이 자주 0이라
            # 31% 스캔에서 이렇게 돼 서다 가다를 반복했다 (2026-10-28 실기). 그때는 지도에 쌓인 벽으로 정면 거리를 잰다.
            front = min(front, self._map_front(pose))
            front_unknown = False

        goal_dist = math.hypot(self.goal[0] - pose[0], self.goal[1] - pose[1])
        # 출발 위치가 벽에서 stop_distance만큼 떨어져 있으면 도착 직전 정면 벽이 정지 거리와 같아진다.
        # 출발 위치보다 먼 벽은 길을 막은 것이 아니므로 도착이 가까울 때는 무시한다.
        if goal_dist < 0.3 and front >= goal_dist + 0.03:
            front = math.inf
        target, last = self._point_at(pose, mc.path_lookahead)
        alpha = _wrap(math.atan2(target[1] - pose[1], target[0] - pose[0]) - pose[2])

        # 제자리 회전: 목표가 크게 틀어져 있으면 먼저 돈다 (히스테리시스로 떨림 방지)
        if self.pivot == 0.0 and abs(alpha) > math.radians(mc.pivot_angle_deg):
            self.pivot = math.copysign(1.0, alpha)
        if self.pivot != 0.0:
            if abs(alpha) < math.radians(mc.pivot_done_deg) or alpha * self.pivot < 0:
                self.pivot = 0.0
            else:
                cmd = DriveCommand(0.0, self.pivot * cfg.turn_in_place, alpha, front, False)
                return self._progress(cmd, pose, t)

        if front < cfg.stop_distance:
            return self._progress(self._unblock(pose, angles, dists, front), pose, t)
        self.spin_dir = 0.0

        rot = _clamp(mc.k_heading * alpha, cfg.max_angular)
        # 코너·방향 오차로는 줄이지 않고 항상 최대 속도로 간다 (2026-10-28 요청). 크게 틀어지면 위의 제자리 회전이 맡는다.
        v = mc.return_speed
        # 정면이 가까우면 줄이고, 막히면 선다 (안전)
        if front < cfg.slow_distance:
            v *= max(0.0, (front - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance))
        if front_unknown:
            v = 0.0
        # 도착이 가까우면 천천히
        v = min(v, 0.6 * goal_dist + 0.03)
        if v > 0.0:
            v = max(v, min(mc.min_speed, 0.6 * goal_dist + 0.03))
        blocked = front < cfg.stop_distance or front_unknown
        return self._progress(DriveCommand(v, rot, alpha, front, blocked), pose, t)

    def _unblock(self, pose, angles, dists, front):
        """정면이 막혔을 때: 너무 가까우면 물러나고, 아니면 경로의 먼 점 쪽(애매하면 더 트인 쪽)으로 제자리에서 돈다."""
        cfg, mc = self.cfg, self.mcfg
        if front < mc.spin_clear:
            rear = math.inf
            for a, d in zip(angles, dists):
                x, y = d * math.cos(a), d * math.sin(a)
                if x < 0.0 and abs(y) <= cfg.front_half_width:
                    rear = min(rear, -x)
            if rear > mc.rear_clear:
                return DriveCommand(-mc.back_speed, 0.0, 0.0, front, True)
        if self.spin_dir == 0.0:
            far, _ = self._point_at(pose, mc.far_look)
            side = _wrap(math.atan2(far[1] - pose[1], far[0] - pose[0]) - pose[2])
            if abs(side) < math.radians(10):
                # 경로가 벽을 뚫고 정면으로 간다(지도가 아직 모름): 왼쪽·오른쪽 중 더 트인 쪽으로 돈다
                left = max((d for a, d in zip(angles, dists) if 0.5 < a < 2.0), default=0.0)
                right = max((d for a, d in zip(angles, dists) if -2.0 < a < -0.5), default=0.0)
                side = 1.0 if left >= right else -1.0
            self.spin_dir = math.copysign(1.0, side)
        return DriveCommand(0.0, self.spin_dir * cfg.turn_in_place, self.spin_dir, front, True)

    def _map_front(self, pose):
        """지도에서 로봇 앞 폭(±front_half_width) 직사각형 안 가장 가까운 장애물 칸까지 전방 거리. 없으면 inf."""
        cfg, m = self.cfg, self.map
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        for x in np.arange(cfg.self_filter_range, cfg.slow_distance + 1e-9, m.res / 2):
            for y in (-cfg.front_half_width, 0.0, cfg.front_half_width):
                ix, iy = m.cell(pose[0] + c * x - s_ * y, pose[1] + s_ * x + c * y)
                if 0 <= ix < m.n and 0 <= iy < m.n and m.L[iy, ix] > OCC_THR:
                    return float(x)
        return math.inf

    def _progress(self, cmd, pose, t):
        """움직이지 못하고 있으면 실패. 제자리 회전도 방향이 바뀌면 진행으로 본다."""
        if self.last_progress_pose is None:
            self.last_progress_pose, self.last_progress_t = pose, t
        moved = math.hypot(pose[0] - self.last_progress_pose[0], pose[1] - self.last_progress_pose[1])
        turned = abs(_wrap(pose[2] - self.last_progress_pose[2]))
        if moved > 0.05 or turned > math.radians(20):
            self.last_progress_pose, self.last_progress_t = pose, t
        elif t - self.last_progress_t > self.mcfg.stuck_time:
            self.failed = '움직이지 못함'
            return None
        return cmd
