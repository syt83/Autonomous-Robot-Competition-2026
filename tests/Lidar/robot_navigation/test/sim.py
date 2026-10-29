"""시험용 2D 시뮬레이터: 선분 벽으로 된 코스에서 가상 라이다 스캔을 만들고 로봇을 움직인다.

라이다는 로봇 중심, 정면 기준(scan_yaw 0)으로 N개 광선을 쏜다. 로봇은 차동 구동(전진·회전)으로
dt마다 움직인다. 벽과의 거리가 ROBOT_HALF_WIDTH보다 작아지면 충돌로 기록한다.
"""
import math

N = 430
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N
RANGE_MIN = 0.1
ROBOT_HALF_WIDTH = 0.09   # TB3 burger 반폭


def scan(world, pose, max_range=12.0):
    x0, y0, th = pose
    out = []
    for i in range(N):
        a = th + ANGLE_MIN + i * INC
        dx, dy = math.cos(a), math.sin(a)
        best = max_range
        for (x1, y1), (x2, y2) in world:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            px, py = x1 - x0, y1 - y0
            t = (px * ey - py * ex) / den
            u = (px * dy - py * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        out.append(best)
    return out


def wall_distance(world, x, y):
    best = math.inf
    for (x1, y1), (x2, y2) in world:
        ex, ey = x2 - x1, y2 - y1
        L2 = ex * ex + ey * ey
        u = max(0.0, min(1.0, ((x - x1) * ex + (y - y1) * ey) / L2)) if L2 else 0.0
        best = min(best, math.hypot(x - (x1 + u * ex), y - (y1 + u * ey)))
    return best


def move(pose, v, w, dt):
    x, y, th = pose
    return (x + v * math.cos(th) * dt, y + v * math.sin(th) * dt,
            math.atan2(math.sin(th + w * dt), math.cos(th + w * dt)))


def box(x0, y0, x1, y1):
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


def ring(outer=2.0, width=0.4):
    """가운데가 막힌 정사각형 고리 통로 (폭 width). 원점이 바깥 사각형의 왼쪽 아래."""
    return box(0, 0, outer, outer) + box(width, width, outer - width, outer - width)


# ---- 미로·오도메트리 오차·빠른 스캔 (지도 복귀 시험용) ----------------------------------------------------------

import random as _random

import numpy as _np

# 몸체: 라이다 기준 앞 0.17 m(카메라·그리퍼), 뒤 0.10 m, 반폭 0.10 m의 보수적인 직사각형
BODY_FRONT, BODY_REAR, BODY_HALF = 0.17, 0.10, 0.10


def maze(n=6, cell=0.4, seed=0, loops=0.0, dead_ends_open=0.0):
    """n×n칸 미로. 벽 선분 목록과 통로 그래프를 돌려준다 (벽 두께 없음).

    깊이 우선으로 완전 미로(모든 칸이 하나의 길로 이어짐)를 만든 뒤, loops 비율만큼 벽을 더 터서 고리를 만든다.
    통로 그래프: {(cx, cy): {이웃 칸, ...}}.
    """
    rng = _random.Random(seed)
    open_edges = set()
    seen, stack = {(0, 0)}, [(0, 0)]
    while stack:
        c = stack[-1]
        nb = [(c[0] + dx, c[1] + dy) for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1))
              if 0 <= c[0] + dx < n and 0 <= c[1] + dy < n and (c[0] + dx, c[1] + dy) not in seen]
        if not nb:
            stack.pop()
            continue
        nxt = rng.choice(nb)
        open_edges.add(frozenset((c, nxt)))
        seen.add(nxt)
        stack.append(nxt)
    closed = [frozenset((a, b)) for a in seen for b in ((a[0] + 1, a[1]), (a[0], a[1] + 1))
              if b in seen and frozenset((a, b)) not in open_edges]
    rng.shuffle(closed)
    for e in closed[:int(len(closed) * loops)]:
        open_edges.add(e)
    graph = {(x, y): set() for x in range(n) for y in range(n)}
    for e in open_edges:
        a, b = tuple(e)
        graph[a].add(b)
        graph[b].add(a)
    walls = box(0, 0, n * cell, n * cell)
    for x in range(n):
        for y in range(n):
            if x + 1 < n and (x + 1, y) not in graph[(x, y)]:
                walls.append(((cell * (x + 1), cell * y), (cell * (x + 1), cell * (y + 1))))
            if y + 1 < n and (x, y + 1) not in graph[(x, y)]:
                walls.append(((cell * x, cell * (y + 1)), (cell * (x + 1), cell * (y + 1))))
    return walls, graph


class FastScan:
    """numpy로 벽 선분 전체에 광선을 한 번에 쏜다."""

    def __init__(self, world, n=N):
        w = _np.array([[a[0], a[1], b[0] - a[0], b[1] - a[1]] for a, b in world])
        self.x1, self.y1, self.ex, self.ey = w[:, 0], w[:, 1], w[:, 2], w[:, 3]
        self.rel = ANGLE_MIN + _np.arange(n) * (2 * math.pi / n)

    def __call__(self, pose, max_range=12.0):
        x0, y0, th = pose
        a = th + self.rel
        dx, dy = _np.cos(a)[:, None], _np.sin(a)[:, None]
        den = dx * self.ey[None, :] - dy * self.ex[None, :]
        px, py = (self.x1 - x0)[None, :], (self.y1 - y0)[None, :]
        with _np.errstate(divide='ignore', invalid='ignore'):
            t = (px * self.ey[None, :] - py * self.ex[None, :]) / den
            u = (px * dy - py * dx) / den
        ok = (_np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        return _np.where(ok, t, max_range).min(axis=1).clip(max=max_range).tolist()


def body_hits(world, pose):
    """몸체 직사각형이 벽 선분과 겹치면 True."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    for p, q in world:
        a = ((p[0] - x) * c + (p[1] - y) * s, -(p[0] - x) * s + (p[1] - y) * c)
        b = ((q[0] - x) * c + (q[1] - y) * s, -(q[0] - x) * s + (q[1] - y) * c)
        t0, t1, dx, dy = 0.0, 1.0, b[0] - a[0], b[1] - a[1]
        hit = True
        for pp, qq in ((-dx, a[0] + BODY_REAR), (dx, BODY_FRONT - a[0]), (-dy, a[1] + BODY_HALF), (dy, BODY_HALF - a[1])):
            if pp == 0:
                if qq < 0:
                    hit = False
                    break
            else:
                r = qq / pp
                if pp < 0:
                    t0 = max(t0, r)
                else:
                    t1 = min(t1, r)
                if t0 > t1:
                    hit = False
                    break
        if hit:
            return True
    return False


class DriftOdometry:
    """실제 자세에서 오도메트리 자세를 만든다: 이동거리 오차(비율), 회전 오차(비율), 이동 1 m당 방향 잡음.

    level 0이면 오차 없음. level 1은 2026-10-26 실측(70초에 약 10 cm)을 흉내 낸 값, level 2는 그 두 배.
    """

    def __init__(self, pose, level=0, seed=0):
        rng = _random.Random(seed * 7919 + 13)
        self.level, self.rng = level, rng
        self.dist_bias = rng.gauss(0, 0.01) * level
        self.rot_bias = rng.gauss(0, 0.015) * level
        self.pose = pose

    def move(self, d, dth):
        if self.level == 0:
            dist, rot = d, dth
        else:
            dist = d * (1 + self.dist_bias) + self.rng.gauss(0, 0.01 * self.level) * abs(d)
            rot = dth * (1 + self.rot_bias) + self.rng.gauss(0, math.radians(0.8) * self.level) * math.sqrt(abs(d) / 1.0)
        x, y, th = self.pose
        # sim.move와 같은 순서: 이동은 회전 전 방향으로, 그 뒤 회전
        self.pose = (x + dist * math.cos(th), y + dist * math.sin(th), math.atan2(math.sin(th + rot), math.cos(th + rot)))
        return self.pose


def arena(seed=0, n_blocks=6, n=9, cell=0.4):
    """규정(안) 경기장: n×n칸(한 칸 cell) 바닥에 칸 하나를 꽉 채우는 장애물 블록을 중앙 기준 점대칭으로 놓는다.

    출발 칸 (0, 0)·(n-1, n-1)과 중앙 칸, 출발 칸 옆 칸은 비워 두고, 출발 칸에서 중앙까지 길이 있는 배치만 쓴다.
    (벽 선분 목록, 막힌 칸 집합)을 돌려준다. 칸 (i, j)의 중심은 ((i + 0.5)·cell, (j + 0.5)·cell).
    """
    rng = _random.Random(seed)
    c = n // 2
    keep = {(0, 0), (n - 1, n - 1), (c, c), (1, 0), (0, 1), (n - 2, n - 1), (n - 1, n - 2)}
    while True:
        blocked = set()
        while len(blocked) < n_blocks:
            i, j = rng.randrange(n), rng.randrange(n)
            mirror = (n - 1 - i, n - 1 - j)
            if (i, j) in keep or mirror in keep:
                continue
            blocked |= {(i, j), mirror}
        seen, stack = {(0, 0)}, [(0, 0)]
        while stack:
            x, y = stack.pop()
            for nb in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if 0 <= nb[0] < n and 0 <= nb[1] < n and nb not in blocked and nb not in seen:
                    seen.add(nb)
                    stack.append(nb)
        if (c, c) in seen:
            break
    walls = box(0, 0, n * cell, n * cell)
    for i, j in blocked:
        walls += box(i * cell, j * cell, (i + 1) * cell, (j + 1) * cell)
    return walls, blocked
