"""지도 기반 복귀: 탐색하는 동안 점유 격자 지도를 만들고, 복귀할 때 지도 위에서 출발 위치까지 최단 경로를 계획해 간다.

벽 따라가기 복귀(mission.py의 RETURN)는 갔던 길을 그대로 되짚어서 막다른 길과 맴돈 구간까지 다시 간다.
이 방식은 지금까지 라이다로 본 공간 안에서 가장 짧은 길을 고른다.

- 지도: 오도메트리 좌표계의 점유 격자(log-odds). 라이다 광선이 지나간 칸은 비어 있음, 끝 칸은 장애물.
  본 적 없는 칸은 지나가지 않는다 (지나온 길 근처로만 계획).
- 경로: 벽에서 hard_clearance 이상 떨어진 칸에서 A*. 벽에 가까울수록 비용을 더해 통로 가운데를 선호하고,
  직선으로 갈 수 있는 구간은 잇는다 (코너 가로지르기).
- 따라가기: 목표 점을 향해 돌면서 속도를 return_speed까지 올리고, 정면이 가까우면 줄인다.
  목표 방향이 크게 틀어져 있으면 제자리에서 먼저 돈다.
- 실패(경로 없음, 앞이 막혀 움직이지 못함)하면 None을 돌려주고, mission이 벽 따라가기 복귀로 바꾼다.

오도메트리가 어긋나면 지도와 실제가 어긋난다. 안전 장치는 라이다 정면 거리 감속·정지뿐이다.
ROS에 의존하지 않는다. numpy를 쓴다.
"""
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
    path_lookahead: float = 0.18          # 경로를 따라 이만큼 앞의 점을 향해 간다 (짧을수록 코너를 덜 가로지른다)
    bend_slow: float = 0.7           # 앞쪽 경로가 90도 꺾이면 속도를 이 비율만큼 줄인다 (최소 30%)
    bend_look: float = 0.5           # 꺾임을 보는 거리: lookahead 앞에서 이만큼 더 앞까지 (m)
    return_speed: float = 0.22       # 복귀 최대 속도 (TB3 burger 최대 약 0.22)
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
    """오도메트리 좌표계 점유 격자. L[iy, ix] > 0이면 장애물 쪽, < 0이면 빈 쪽 (log-odds)."""

    def __init__(self, mcfg: MapConfig, origin):
        self.res = mcfg.map_res
        self.n = int(2 * mcfg.map_half_size / self.res)
        self.ox = origin[0] - mcfg.map_half_size
        self.oy = origin[1] - mcfg.map_half_size
        self.L = np.zeros((self.n, self.n), np.float32)
        self.box = None                     # 관측한 칸의 (ix0, ix1, iy0, iy1)

    def cell(self, x, y):
        return int((x - self.ox) / self.res), int((y - self.oy) / self.res)

    def center(self, ix, iy):
        return self.ox + (ix + 0.5) * self.res, self.oy + (iy + 0.5) * self.res

    def update(self, pose, angles, dists, max_range):
        """pose=(x, y, yaw), angles=로봇 기준 각도(rad, +왼쪽), dists=거리. 유효한 광선만 넘긴다."""
        if len(angles) == 0:
            return
        x, y, yaw = pose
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
        x0, y0, yaw0 = pose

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
        return (x0 + dx3, y0 + dy3, _wrap(yaw0 + dth3))

    def planning_grid(self, mcfg: MapConfig):
        """(지나갈 수 있는 칸, 추가 비용, 부분 배열의 (ix0, iy0)). 관측한 범위만 잘라 쓴다."""
        margin = int(math.ceil(mcfg.soft_clearance / self.res)) + 2
        ix0 = max(self.box[0] - margin, 0)
        ix1 = min(self.box[1] + margin, self.n - 1)
        iy0 = max(self.box[2] - margin, 0)
        iy1 = min(self.box[3] + margin, self.n - 1)
        sub = self.L[iy0:iy1 + 1, ix0:ix1 + 1]
        occ = sub > OCC_THR
        known_free = (sub < FREE_THR) & ~occ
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


class MapReturn:
    """탐색 중 지도를 갱신하고(update), 복귀할 때 경로를 계획해 따라간다(step)."""

    def __init__(self, cfg: GapConfig, mcfg: MapConfig, home):
        self.cfg, self.mcfg = cfg, mcfg
        self.map = GridMap(mcfg, home)
        self.home = home
        self.path = None                 # 월드 좌표 점 목록
        self.next_plan = 0.0
        self.pivot = 0.0                 # 제자리 회전 중이면 회전 방향(+1, -1)
        self.last_progress_pose = None
        self.last_progress_t = 0.0
        self.failed = ''
        self.est = None                  # 지도 좌표에서 본 로봇 자세 (오도메트리를 스캔-지도 맞추기로 보정한 값). 첫 스캔 전에는 없음
        self.locked = None               # 출발 스캔 맞추기(homing.py)로 잰 자세. 있으면 지도 맞추기 대신 이것을 쓴다
        self.prev_odom = None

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
        self.est = self.locked if self.locked is not None else self.map.match(pred, ang[ok], r[ok], self.mcfg)
        self.map.update(self.est, ang[ok], r[ok], self.mcfg.map_range)

    def plan(self, pose):
        """현재 자세에서 출발 위치까지 경로를 계획한다. 없으면 False."""
        m, mc = self.map, self.mcfg
        if m.box is None:
            return False
        trav, extra, (ox, oy), dist = m.planning_grid(mc)
        sx, sy = m.cell(pose[0], pose[1])
        gx, gy = m.cell(*self.home[:2])
        start, goal = (sx - ox, sy - oy), (gx - ox, gy - oy)
        h, w = trav.shape
        if not (0 <= start[0] < w and 0 <= start[1] < h and 0 <= goal[0] < w and 0 <= goal[1] < h):
            return False
        # 벽에 가까워 지나갈 수 없다고 표시된 출발·도착 칸 주변은 열어 준다 (빠져나오고 들어갈 수 있게)
        open_r = int(0.14 / m.res)
        for cx, cy in (start, goal):
            ys, xs = np.ogrid[:h, :w]
            near = (xs - cx) ** 2 + (ys - cy) ** 2 <= open_r ** 2
            known_free = m.L[oy:oy + h, ox:ox + w] < FREE_THR
            trav = trav | (near & known_free)
        cells = astar(trav, extra, start, goal)
        if cells is None:
            return False
        cells = shortcut(cells, (trav & (dist >= mc.shortcut_clearance)).tolist())
        self.path = [m.center(cx + ox, cy + oy) for cx, cy in cells]
        self.path[0] = (pose[0], pose[1])
        self.path[-1] = (self.home[0], self.home[1])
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
                self.failed = '경로 없음'
                return None
            self.next_plan = t + mc.replan_period
        scan = prepare_scan(ranges, angle_min, inc, range_min, cfg, cfg.max_range)
        if scan is None:
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        _, _, front, front_unknown = scan

        goal_dist = math.hypot(self.home[0] - pose[0], self.home[1] - pose[1])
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

        rot = _clamp(mc.k_heading * alpha, cfg.max_angular)
        v = mc.return_speed * max(0.0, math.cos(alpha)) ** 2
        # 앞쪽 경로가 꺾이면 코너에 닿기 전에 줄인다
        ahead, _ = self._point_at(pose, mc.path_lookahead + mc.bend_look)
        if (ahead[0], ahead[1]) != (target[0], target[1]):
            bend = abs(_wrap(math.atan2(ahead[1] - target[1], ahead[0] - target[0])
                             - math.atan2(target[1] - pose[1], target[0] - pose[0])))
            v *= min(1.0, max(0.3, 1.0 - mc.bend_slow * bend / (math.pi / 2)))
        # 정면이 가까우면 줄이고, 막히면 선다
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
