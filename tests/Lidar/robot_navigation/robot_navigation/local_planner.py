"""LiDAR 국소 격자 경로 탐색 주행 코어 (planner: grid).

스캔 한 장으로 로봇 주변 ±grid_range를 grid_res 칸 지도로 만들고, 장애물을 bubble_radius만큼
부풀린 뒤, 로봇 위치에서 갈 수 있는 칸을 모두 탐색(Dijkstra)한다. 갈 수 있는 칸 중 멀고
(트인 곳) 정면·직전 목표에 가까운 칸을 목표로 정하고, 그 경로의 lookahead 지점을 향해 조향한다.

gap 방식(gap_follower.compute)은 "지금 위치에서 직선으로 얼마나 갈 수 있는지"만 봐서, 조금 더
가서 꺾어야 나오는 출구를 찾지 못했다. 통로 출구 가운데에 물체가 있을 때 출구 앞에서 돌아서고
막힌 뒤쪽 끝까지 갔다가 다시 돌아서기를 반복했다 (2026-10-26 녹화). 격자 탐색은 꺾이는 길도 찾는다.

ROS에 의존하지 않는다. 각도 규약은 gap_follower와 같다 (0 rad 정면, +가 왼쪽).
"""
import heapq
import math

from robot_navigation.gap_follower import DriveCommand, GapConfig, _clamp, _wrap, prepare_scan

_SQRT2 = math.sqrt(2.0)
_NEIGHBORS = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
              (1, 1, _SQRT2), (1, -1, _SQRT2), (-1, 1, _SQRT2), (-1, -1, _SQRT2)]


def _blocked_grid(angles, dists, cfg, n):
    """장애물을 bubble_radius만큼 부풀린 (2n+1)×(2n+1) 격자. 1이면 로봇 중심이 들어갈 수 없다."""
    res = cfg.grid_res
    size = 2 * n + 1
    k = int(math.ceil(cfg.bubble_radius / res))
    disk = [(dx, dy) for dx in range(-k, k + 1) for dy in range(-k, k + 1)
            if (dx * dx + dy * dy) * res * res <= cfg.bubble_radius ** 2]
    occ = bytearray(size * size)
    for a, d in zip(angles, dists):
        if d >= cfg.grid_range:
            continue
        cx = n + int(round(d * math.cos(a) / res))
        cy = n + int(round(d * math.sin(a) / res))
        for dx, dy in disk:
            x, y = cx + dx, cy + dy
            if 0 <= x < size and 0 <= y < size:
                occ[y * size + x] = 1
    # 로봇 칸 자체는 비운다. 몸체 가까이(bubble 안) 점이 있어도 탐색은 시작할 수 있어야 한다.
    occ[n * size + n] = 0
    return occ


def _search(occ, n, prev_aim=None, near_cells=0.0, bias=0.0):
    """로봇 칸(n, n)에서 8방향 Dijkstra. (경로 비용 배열, 부모 배열).

    prev_aim이 있으면 로봇에서 near_cells 칸 안의 칸에 들어갈 때
    bias × |그 칸 방향 - prev_aim| / π 만큼 비용을 더한다. 정면 장애물을 왼쪽·오른쪽으로 돌아가는
    두 길의 길이가 비슷하면 스캔마다 최단 경로가 바뀌어 조향이 좌우로 뒤집혔다 (2026-10-26 녹화 재생).
    이 비용 때문에 직전에 가던 쪽 길을 계속 고르고, 반대쪽이 확실히 짧을 때만 바꾼다.
    """
    size = 2 * n + 1
    start = n * size + n
    cost = [math.inf] * (size * size)
    parent = [-1] * (size * size)
    cost[start] = 0.0
    heap = [(0.0, start)]
    while heap:
        c, idx = heapq.heappop(heap)
        if c > cost[idx]:
            continue
        x, y = idx % size, idx // size
        for dx, dy, step in _NEIGHBORS:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < size and 0 <= ny < size):
                continue
            j = ny * size + nx
            if occ[j]:
                continue
            nc = c + step
            if prev_aim is not None:
                ox, oy = nx - n, ny - n
                if ox * ox + oy * oy <= near_cells * near_cells:
                    nc += step * bias * abs(_wrap(math.atan2(oy, ox) - prev_aim)) / math.pi
            if nc < cost[j]:
                cost[j] = nc
                parent[j] = idx
                heapq.heappush(heap, (nc, j))
    return cost, parent


def _turn_sign(prev_turn, angles, dists):
    if prev_turn:
        return math.copysign(1.0, prev_turn)
    left = sum(d for a, d in zip(angles, dists) if a > 0)
    right = sum(d for a, d in zip(angles, dists) if a < 0)
    return 1.0 if left >= right else -1.0


def plan(ranges, angle_min, angle_increment, range_min, cfg: GapConfig,
         prev_turn: float = 0.0, prev_target=None, prev_aim=None) -> DriveCommand:
    """스캔 한 장으로 주행 명령을 계산한다. 반환값은 gap_follower.compute와 같다.

    prev_target: 직전에 고른 목표 칸의 방향 (rad). DriveCommand.goal_angle을 넘긴다.
    prev_aim: 직전 조향 방향 (rad). DriveCommand.target_angle을 넘긴다 (막혀 있는 동안에도).
    """
    scan = prepare_scan(ranges, angle_min, angle_increment, range_min, cfg, cfg.grid_range)
    if scan is None:
        return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
    angles, dists, front_clearance, front_unknown = scan

    res = cfg.grid_res
    n = int(round(cfg.grid_range / res))
    size = 2 * n + 1
    occ = _blocked_grid(angles, dists, cfg, n)
    cost, parent = _search(occ, n, prev_aim, cfg.aim_bias_range / res, cfg.aim_bias)

    # 목표 칸: 갈 수 있는 칸 중 점수가 가장 높은 칸.
    #   점수 = 로봇에서 직선거리(grid_range까지) - front_weight×|방향| - prev_weight×|직전 목표와 각도|
    # 직선거리가 클수록 트인 곳이다. 직전 목표 항은 비슷한 후보 사이에서 목표가 뒤집히지 않게 한다.
    best, best_score = -1, -math.inf
    for idx, c in enumerate(cost):
        if c == math.inf:
            continue
        x, y = (idx % size - n) * res, (idx // size - n) * res
        e = math.hypot(x, y)
        if e < cfg.lookahead:
            continue
        b = math.atan2(y, x)
        score = min(e, cfg.grid_range) - cfg.front_weight * abs(b)
        if prev_target is not None:
            score -= cfg.prev_weight * abs(_wrap(b - prev_target))
        if score > best_score:
            best, best_score = idx, score

    if best < 0:
        # 갈 곳이 없으면 제자리 회전한다. 한 번 정한 방향은 뚫릴 때까지 유지한다.
        turn = cfg.turn_in_place * _turn_sign(prev_turn, angles, dists)
        return DriveCommand(0.0, turn, math.copysign(math.pi / 2, turn), front_clearance, True)

    # 경로를 거꾸로 따라가서, 로봇에서 lookahead 이상 떨어진 첫 칸을 조향 목표로 삼는다.
    path = []
    idx = best
    while idx != -1:
        path.append(idx)
        idx = parent[idx]
    path.reverse()
    aim = path[-1]
    for idx in path:
        if math.hypot(idx % size - n, idx // size - n) * res >= cfg.lookahead:
            aim = idx
            break
    target = math.atan2(aim // size - n, aim % size - n)
    goal = math.atan2(best // size - n, best % size - n)
    # 목표가 거의 바로 뒤(±150도 밖)면 -172도와 +180도처럼 같은 방향인데 부호만 바뀌어
    # 회전이 좌우로 뒤집혔다 (2026-10-26 녹화 재생). 직전 조향과 같은 부호로 맞춘다.
    behind = math.radians(150)
    if prev_aim is not None and abs(target) > behind and abs(prev_aim) > behind:
        target = math.copysign(abs(target), prev_aim)

    if front_clearance < cfg.stop_distance or front_unknown:
        # 정면이 너무 가깝거나 안 보이면 전진하지 않고 경로 방향으로 제자리 회전한다.
        # 경로를 따라 정한 방향이라, 반대쪽이 트여 있는데 막힌 쪽으로 도는 일이 없다.
        sign = math.copysign(1.0, prev_turn) if prev_turn else (math.copysign(1.0, target)
                                                                if abs(target) > 1e-3 else 1.0)
        return DriveCommand(0.0, cfg.turn_in_place * sign, target, front_clearance, True, goal)

    scale = 1.0
    if front_clearance < cfg.slow_distance:
        scale = (front_clearance - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance)
    # 크게 꺾어야 할 때는 전진을 줄여 벽을 긁지 않게 한다.
    scale *= max(0.0, math.cos(target))

    return DriveCommand(
        linear=cfg.max_linear * scale,
        angular=_clamp(cfg.k_angular * target, cfg.max_angular),
        target_angle=target,
        front_clearance=front_clearance,
        blocked=False,
        goal_angle=goal,
    )
