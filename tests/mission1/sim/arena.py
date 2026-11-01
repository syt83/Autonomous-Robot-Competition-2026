"""임무 1 경기장 배치: 규정 그림 1 예시와 무작위 배치.

좌표는 규정과 같은 (col, row), 1부터 9까지. col은 오른쪽(x), row는 위쪽(y)으로 는다.
세계 좌표(m)는 왼쪽 아래 바깥 벽 모서리가 원점이다. 칸 (col, row)는 x ∈ [(col-1)·0.4, col·0.4], y도 같다.

규정(docs/rules/ 규정 정리 3장, 4장)
- 바닥 3,600 × 3,600 mm, 9 × 9칸, 테두리 벽 높이 200 mm
- 장애물 400 × 400 × 200 mm 블록, 칸에 맞춰 놓인다. 규정 그림 1처럼 붙여서 벽을 만들 수 있다
- (5,5) 기준 점대칭, 큐브는 (5,5) 중앙, 출발은 (1,9)와 (9,1)
"""
import random
from collections import deque

N = 9
CELL = 0.4
SIDE = N * CELL
START_A, START_B, GOAL = (1, 9), (9, 1), (5, 5)

# 규정 그림 1 (docs/rules 규정 정리 그림 D)의 장애물 20칸
EXAMPLE = [(3, 9), (7, 9), (3, 8), (3, 7), (5, 7), (6, 7), (3, 6), (7, 6), (2, 5), (3, 5), (7, 5), (8, 5),
           (3, 4), (7, 4), (4, 3), (5, 3), (7, 3), (7, 2), (3, 1), (7, 1)]

# 미니맵 시험 (규정 아님): 5 × 5칸(2.0 m), 장애물 3개, 점대칭 아님. 시뮬레이션과 실물을 같은 배치로 비교하려고 쓴다.
# (1,5)에서 출발하면 대각선 바로 앞이 막혀 왼쪽으로 돌아 (2,3)에서 큐브를 본다.
MINI_N = 5
MINI = [(2, 4), (3, 4), (4, 2)]


def configure(n):
    """경기장 한 변 칸 수를 바꾼다 (미니맵 시험용, 홀수). 출발은 (1, n)·(n, 1) 모서리, 큐브는 가운데 칸."""
    global N, SIDE, START_A, START_B, GOAL
    N, SIDE = n, n * CELL
    START_A, START_B, GOAL = (1, n), (n, 1), ((n + 1) // 2, (n + 1) // 2)


def mirror(c):
    return (N + 1 - c[0], N + 1 - c[1])


def cell_box(c):
    """칸의 세계 좌표 (x0, y0, x1, y1)."""
    return ((c[0] - 1) * CELL, (c[1] - 1) * CELL, c[0] * CELL, c[1] * CELL)


def cell_center(c):
    return ((c[0] - 0.5) * CELL, (c[1] - 0.5) * CELL)


def reachable(blocks, a, b):
    """칸 a에서 b까지 상하좌우로 갈 수 있는지 (블록 사이 대각선 틈은 지나갈 수 없다)."""
    seen, q = {a}, deque([a])
    while q:
        c = q.popleft()
        if c == b:
            return True
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            n = (c[0] + dx, c[1] + dy)
            if 1 <= n[0] <= N and 1 <= n[1] <= N and n not in blocks and n not in seen:
                seen.add(n)
                q.append(n)
    return False


def random_layout(seed, min_blocks=12, max_blocks=26):
    """점대칭 무작위 배치. 규정 그림 1처럼 1~5칸짜리 직선 벽 조각을 놓고 반대편에 대칭으로 놓는다.

    출발 두 칸과 중앙 칸은 비우고, 두 출발 칸에서 중앙까지 길이 있어야 한다.
    """
    rng = random.Random(seed)
    keep = {START_A, START_B, GOAL}
    for _ in range(1000):
        blocks = set()
        target = rng.randint(min_blocks, max_blocks)
        tries = 0
        while len(blocks) < target and tries < 200:
            tries += 1
            length = rng.choice((1, 1, 2, 2, 3, 3, 4, 5))
            horizontal = rng.random() < 0.5
            c0 = (rng.randint(1, N), rng.randint(1, N))
            piece = [(c0[0] + k, c0[1]) if horizontal else (c0[0], c0[1] + k) for k in range(length)]
            piece = [c for c in piece if 1 <= c[0] <= N and 1 <= c[1] <= N]
            new = set(piece) | {mirror(c) for c in piece}
            if new & keep or len(blocks | new) > max_blocks:
                continue
            trial = blocks | new
            if reachable(trial, START_A, GOAL):     # 점대칭이라 B에서도 갈 수 있다
                blocks = trial
        if len(blocks) >= min_blocks and reachable(blocks, START_A, GOAL):
            return sorted(blocks)
    raise RuntimeError('배치를 만들지 못함')


def walls(blocks):
    """벽 선분 목록: 바깥 벽 + 블록 테두리."""
    segs = [((0, 0), (SIDE, 0)), ((SIDE, 0), (SIDE, SIDE)), ((SIDE, SIDE), (0, SIDE)), ((0, SIDE), (0, 0))]
    for c in blocks:
        x0, y0, x1, y1 = cell_box(c)
        segs += [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]
    return segs
