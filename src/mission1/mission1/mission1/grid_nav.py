"""임무 1 격자 주행: 바깥 벽으로 경기장 격자를 맞추고, 9 × 9칸 지도에서 중앙 칸까지 갔다가 출발 칸으로 돌아온다.

설계: docs/architecture/mission1_drive/grid-navigation.md

좌표계 (경기장 좌표, 로봇 안에서만 쓴다)
  출발 모서리의 바깥 벽 두 면이 만나는 점이 원점이고, 두 벽을 따라 경기장 안쪽으로 u, v 축을 둔다 (오른손 좌표계).
  출발 칸은 (0, 0), 중앙(큐브) 칸은 (4, 4), 상대 출발 칸은 (8, 8)이다. 규정의 (1,9)·(9,1)은 경기장을 180도 돌린
  것과 같으므로(장애물 점대칭) 어느 쪽에서 출발해도 이 좌표계에서는 똑같이 보인다.

단계:
  IDLE    시작 전
  FIT     멈춘 채 스캔 몇 장을 모아 바깥 벽 두 면을 찾고 경기장 좌표의 로봇 자세를 정한다
  GO      중앙 칸까지 A* 경로를 계획하고, 그 바로 앞 칸의 중심까지 간다. 막힌 칸이 새로 확정되면 다시 계획한다
          (보통은 그 전에 카메라가 큐브를 보고 접근 노드가 넘겨받는다)
  LOOK    그리퍼가 빈손으로 닫혔다(resume_search). 물러나서 멈춘 채 본다. 큐브가 보이면 접근 노드가 다시 넘겨받는다
          (횟수 제한 없이 계속). 안 보이면 큐브 칸에서 가까운 칸부터 경기장 전체로 넓혀 가며 찾는다 (_next_tour)
  SEARCH  중앙 앞 칸 중심에서 큐브 쪽을 보고, 그래도 접근이 시작되지 않으면 제자리에서 돌며 큐브를 찾는다.
          칸 중심에서 돌아야 옆 장애물에 몸체가 닿지 않는다 (라이다 중심에서 몸체 모서리까지 0.19 m, 칸 반폭 0.2 m)
  RETURN  큐브를 잡으면(start_return) 돌 자리가 없을 때 먼저 후진하고, 출발 칸까지 경로를 따라간다
  DONE    출발 칸 중심 home_tolerance 안에 도착. 정지
  FAILED  격자를 맞추지 못함, 경로 없음. 정지 (사유는 reason). 큐브를 못 찾아서는 멈추지 않는다.
          search_time_limit이 지나면 빈손이어도 출발 칸으로 돌아온다 (규정: 임무 1 최대 10분)

자세: 오도메트리 변화로 예측하고, 스캔을 아는 벽(바깥 벽 + 확정된 장애물 칸)에 맞춰 보정한다.
스캔 맞추기는 map_return.py의 GridMap.match를 그대로 쓴다.
큐브 접근·집기는 approach_node(src/mission1/cube_perception)가 제어를 넘겨받아 한다. 이 모듈은 접근 중에는 지도만 갱신한다.

ROS에 의존하지 않는다. numpy를 쓴다.
"""
import heapq
import math
from dataclasses import dataclass

import numpy as np

from robot_navigation.gap_follower import DriveCommand, GapConfig, _clamp, _wrap, prepare_scan
from robot_navigation.homing import scan_points
from robot_navigation.map_return import GridMap, MapConfig

BLOCKED, UNKNOWN, FREE = 1, 0, -1


@dataclass
class GridNavConfig:
    # 규정 상수 (경기장 공개 전에 확정)
    grid_cell: float = 0.40          # 칸 크기 (m)
    grid_size: float = 9.0           # 한 변 칸 수
    goal_cell: float = 4.0           # 중앙 칸 번호 (0부터). 규정 (5,5)
    # 출발: 격자 맞추기
    fit_scans: float = 5.0           # 멈춘 채 모을 스캔 수
    fit_max_range: float = 4.0       # 맞추기에 쓸 라이다 최대 거리 (m)
    fit_wall_max: float = 0.4        # 바깥 벽 후보는 로봇에서 이 거리(m) 안의 직선. 출발 칸(400 mm) 안이면 라이다 중심에서
                                     # 바깥 벽까지 최대 약 0.31 m. 0.6이면 출발 칸 옆 통로 건너 장애물 벽(0.57 m)을 골랐다
    fit_min_len: float = 0.3         # 바깥 벽 후보 직선의 최소 길이 (m)
    fit_outside_max: float = 0.05    # 맞춘 경기장 밖에 찍힌 점이 이 비율보다 많으면 실패
    fit_far_tol: float = 0.05        # 먼 쪽 벽이 규격보다 멀어도 경기장 안으로 보는 거리 (m). 가까운 쪽 판정은 그대로라 장애물 면을 바깥 벽으로 잘못 고르는 것은 잡는다
    fit_back_right: float = 1.0      # 1이면 벽 모양만으로 못 가를 때 로봇 뒤와 오른쪽 직선을 바깥 벽으로 고른다.
                                     # 규정 그림 1의 출발 방향((1,9)에서 남쪽, (9,1)에서 북쪽)이면 바깥 벽이 뒤와 오른쪽에 있다
    # 칸 판정 (log-odds)
    cell_hit: float = 0.4            # 장애물 면에 찍힌 점 하나당 더하는 값
    cell_pass: float = 0.3           # 광선이 칸 가운데를 지나갈 때마다 빼는 값
    cell_blocked: float = 3.0        # 이보다 크면 막힌 칸으로 확정
    cell_free: float = -2.0          # 이보다 작으면 빈칸으로 확정
    cell_release: float = -4.0       # 막힌 칸이어도 증거가 이보다 작으면 푼다. 잠깐 찍힌 점으로 막힌 칸이 쌓여 집으로 가는 길이 없어졌다 (2026-10-31 실기)
    cell_margin: float = 0.06        # 광선이 지나간 칸 판정에서 칸 가장자리 이 폭(m)은 쓰지 않는다 (위치 오차, 경계 모호)
    face_tol: float = 0.05           # 라이다 점이 격자선에서 이 거리(m) 안이면 장애물 면으로 본다. 모서리 근처는 쓰지 않는다
    symmetric: float = 1.0           # 1이면 확정한 칸의 점대칭 칸도 같은 상태로 채운다
    # 자세 보정 (GridMap.match 설정)
    match_res: float = 0.025         # 아는 벽 지도 칸 크기 (m)
    match_range: float = 0.10        # 오도메트리 예측에서 이 거리(m)까지 찾는다
    match_angle_deg: float = 5.0
    match_min_hit: float = 0.3       # 라이다 끝점의 이 비율 이상이 아는 벽에 맞아야 보정한다 (아직 모르는 장애물 점이 섞인다)
    # 경로 따라가기
    speed: float = 0.18              # 최대 전진 속도 (m/s). drive.yaml max_linear와 같게
    min_speed: float = 0.04
    lookahead: float = 0.20          # 경로에서 이만큼 앞의 점을 향해 간다 (m)
    heading_slow_power: float = 2.0  # 목표 방향이 틀어진 만큼 줄이는 정도: speed × cos(오차)^이 값. 작을수록 코너에서 빠르다
    bend_ahead: float = 0.10         # 목표점에서 이만큼(m) 더 앞의 경로가 꺾였으면 감속한다. 0.3이면 모퉁이 0.5 m 앞부터 기어갔다 (실기)
    bend_min_scale: float = 0.5      # 꺾일 때 줄이는 속도 하한 (speed의 비율). 0.35면 0.063 m/s까지 내려갔다 (실기)
    center_pass: float = 0.05        # 지금 칸 중심을 다음 칸 쪽으로 이만큼(m) 넘게 지났을 때만 그 중심을 경로에서 뺀다
    k_heading: float = 2.0           # 방향 오차(rad)당 회전 속도
    pivot_angle_deg: float = 60.0    # 목표 방향이 이보다 틀어지면 제자리에서 먼저 돈다
    pivot_done_deg: float = 5.0      # 제자리 회전을 끝내는 남은 각도. 15도면 덜 돈 채 출발해 모서리 쪽을 향했다 (실기)
    nav_stop: float = 0.18           # 정면(로봇 폭 안)이 이보다 가까우면 전진하지 않는다. 그리퍼 끝(라이다 앞 0.164) + 1.6 cm
    nav_slow: float = 0.40           # 정면이 이 안이면 감속
    replan_period: float = 0.5       # 경로 재계획 간격 (초)
    plan_keep: float = 1.5           # 새 경로가 지금 경로보다 이만큼(칸) 이상 짧을 때만 바꾼다. 비슷한 두 길을 칸 경계에서 번갈아 골라 105초 제자리에서 돌았다 (시뮬레이션)
    unknown_cost: float = 1.15       # 아직 모르는 칸의 비용 (칸). 클수록 아는 빈칸 길을 고른다
    revisit_cost: float = 2.0        # 큐브를 찾아갈 때 이미 지나온 칸의 비용 (칸). 클수록 출발 쪽으로 되돌아가지 않는다
    arrive_tol: float = 0.05         # 중앙 앞 칸 중심에 이 거리(m) 안이면 도착
    search_hold: float = 3.5         # SEARCH에서 큐브 쪽을 본 뒤 돌기 전에 기다리는 시간 (초). 접근 노드의 재시도 간격(retry_s 3초)보다 길게
    search_turns: float = 1.0        # SEARCH에서 제자리로 돌 바퀴 수
    search_clear: float = 0.15       # SEARCH에서 바퀴 축에서 이 거리(m) 안에 벽이 있으면 돌지 않고 다른 칸으로 간다. 몸체 모서리가 확실히 닿는 거리 (2026-10-31 실기: 옆 블록을 돌다가 밀었다)
    axle_x: float = 0.033            # 바퀴 축(회전 중심)이 라이다 중심보다 앞에 있는 거리 (m, 2026-10-31 실측). 경로는 이 점이 따라간다. 칸 중심에서 돌 때 앞뒤 어느 쪽 벽에도 치우치지 않는다
    turn_clear: float = 0.172        # 바퀴 축에서 이 거리(m) 안에 벽이 있으면 제자리로 돌 자리가 없다. 몸체 모서리 회전 반지름 0.162 (앞 0.131, 반폭 0.095) + 1 cm
    turn_self: float = 0.175         # 이 거리(m) 안의 점은 몸체(그리퍼 끝 0.17)·잡은 큐브로 보고 벽 판단에서 뺀다
    return_backup_m: float = 0.60    # 복귀할 때 돌 자리를 찾아 후진할 최대 거리 (m). 양옆 블록이 2칸 이어진 통로도 빠져나온다
    return_backup_speed: float = 0.12  # 그 후진 속도 (m/s)
    return_backup_k_lat: float = 5.0   # 그 후진 때 통로 중앙에서 벗어난 거리(m)당 목표 방향 (rad)
    return_backup_k_yaw: float = 2.0   # 그 후진 때 방향 오차(rad)당 회전 속도. 방향 오차 6도를 두고 곧게 후진해 옆으로 5 cm 벗어나 돌다가 블록에 닿았다 (시뮬레이션)
    retry_backup_m: float = 0.30     # 빈손으로 닫혔을 때 물러날 거리 (m). 렌즈 앞 사각지대를 벗어나 큐브가 보이게
    retry_backup_speed: float = 0.12 # 그 후진 속도 (m/s)
    retry_open_wait: float = 1.5     # 빈손 뒤 그리퍼가 열릴 때까지 기다리는 시간 (초). 2600까지 약 1.4초
    retry_look: float = 2.5          # 물러난 뒤 멈춰서 큐브가 보이기를 기다리는 시간 (초). 후진 + 이 시간 > 접근 재시도 간격(retry_s 3초)
    search_time_limit: float = 480.0 # 출발 후 이 시간(초)이 지나도 큐브를 못 잡으면 빈손으로 복귀한다. 규정 임무 1 최대 10분에서 복귀 2분을 남긴다
    home_tolerance: float = 0.04     # 출발 칸 중심 이 거리(m) 안이면 도착
    stuck_time: float = 4.0          # 이 시간(초) 동안 못 움직이면 뒤로 물러났다가 다시 계획한다
    spin_time: float = 5.0           # 방향만 바뀌고 위치가 5 cm도 안 변한 채 이 시간(초)이 지나도 막힌 것으로 본다
    blocked_time: float = 1.0        # 정면이 막힌(nav_stop 안) 채 이 시간(초) 못 움직이면 stuck_time을 기다리지 않고 물러난다
    backup_time: float = 1.5         # 물러나는 시간 (초)
    backup_speed: float = 0.06       # 물러나는 속도 (m/s)
    rear_stop: float = 0.14          # 뒤(로봇 폭 안)가 이보다 가까우면 물러나지 않는다. 몸체 뒤끝이 라이다 뒤 0.091 m
    stuck_block: float = 2.0         # 같은 칸 앞에서 이 횟수만큼 못 움직이면 그 칸을 막힌 것으로 본다


def cell_center(cfg, i, j):
    return ((i + 0.5) * cfg.grid_cell, (j + 0.5) * cfg.grid_cell)


def _rot(th):
    c, s = math.cos(th), math.sin(th)
    return np.array([[c, -s], [s, c]])


def _line_candidates(coord, along, cfg, bin_w=0.02):
    """한 축 좌표(coord)에 몰린 점으로 직선 후보 (오프셋, 길이, 점 개수)를 찾는다."""
    if len(coord) == 0:
        return []
    lo = math.floor(coord.min() / bin_w)
    idx = np.floor(coord / bin_w).astype(int) - lo
    counts = np.bincount(idx)
    out = []
    for k in np.argsort(counts)[::-1][:12]:
        if counts[k] < 15:
            break
        c = (k + lo + 0.5) * bin_w
        m = np.abs(coord - c) < bin_w * 1.5
        c = float(np.median(coord[m]))
        a = np.sort(along[m])
        # 직선 길이: 5 cm보다 큰 틈으로 끊긴 조각 중 가장 긴 것
        gaps = np.where(np.diff(a) > 0.05)[0]
        starts = np.concatenate([[0], gaps + 1])
        ends = np.concatenate([gaps, [len(a) - 1]])
        length = float(max(a[e] - a[s] for s, e in zip(starts, ends)))
        if abs(c) <= cfg.fit_wall_max and length >= cfg.fit_min_len and all(abs(c - o[0]) > 0.05 for o in out):
            out.append((c, length, int(m.sum())))
    return out


def fit_start(points, cfg: GridNavConfig):
    """로봇 기준 점들(N×2)에서 출발 모서리의 바깥 벽 두 면을 찾아 경기장 좌표의 로봇 자세 (u, v, yaw)를 돌려준다.

    1. 점들을 돌려 가며 x, y 좌표가 가장 날카롭게 몰리는 각도(벽 방향, 90도 주기)를 찾는다.
    2. 그 방향으로 돌린 좌표에서 로봇 가까이의 긴 직선을 가로·세로 후보로 모은다.
    3. 가로 하나, 세로 하나를 골라 경기장(한 변 grid_size × grid_cell)을 놓아 보고, 경기장 밖에 찍히는 점이 가장
       적은 짝을 고른다. 출발 칸 옆 장애물 면을 바깥 벽으로 잘못 고르면 진짜 바깥 벽이 경기장 밖에 찍힌다.
    4. 그래도 같으면(장애물 줄과 바깥 벽 사이 400 mm 통로에서 출발해 너머가 안 보이면) 로봇 뒤·오른쪽 직선을 고른다
       (fit_back_right). 그다음은 긴 직선.
    못 맞추면 None.
    """
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 50:
        return None
    side = cfg.grid_size * cfg.grid_cell

    def sharp(th):
        q = pts @ _rot(-th).T
        s = 0.0
        for k in (0, 1):
            h = np.bincount(np.floor((q[:, k] - q[:, k].min()) / 0.02).astype(int))
            s += float((h.astype(np.float64) ** 2).sum())
        return s

    coarse = np.radians(np.arange(0.0, 90.0, 1.0))
    th = max(coarse, key=sharp)
    fine = th + np.radians(np.arange(-1.0, 1.0001, 0.05))
    th = float(max(fine, key=sharp))

    q = pts @ _rot(-th).T          # 벽이 축에 나란한 좌표
    xs = _line_candidates(q[:, 0], q[:, 1], cfg)   # x = c 인 직선 (세로 벽)
    ys = _line_candidates(q[:, 1], q[:, 0], cfg)   # y = c 인 직선 (가로 벽)
    best = None
    for cx, lx, _ in xs:
        for cy, ly, _ in ys:
            # 경기장 안쪽은 로봇이 있는 쪽
            sx, sy = -math.copysign(1.0, cx), -math.copysign(1.0, cy)
            du = sx * (q[:, 0] - cx)            # 세로 벽에서 안쪽으로 거리
            dv = sy * (q[:, 1] - cy)
            far = side + cfg.fit_far_tol
            out = ((du < -0.05) | (du > far) | (dv < -0.05) | (dv > far)).mean()
            # 경기장 밖 점 비율이 우선이다 (점 1개라도 차이가 나면 그것으로 정한다).
            # 400 mm 통로에서 출발하면 바깥 벽과 장애물 줄이 둘 다 가까운 긴 직선이라, 틈 너머로 보이는 점 몇 개가
            # 유일한 단서다. 길이를 더 크게 치던 때는 그 점들보다 길이가 커서 장애물 줄을 골랐다 (시뮬레이션)
            # 로봇 기준 벽 방향: 축 정렬 좌표의 (부호, 0)을 로봇 좌표로 돌린다
            back_right = 0
            for d in (_rot(th) @ np.array([math.copysign(1.0, cx), 0.0]), _rot(th) @ np.array([0.0, math.copysign(1.0, cy)])):
                back_right += int(d[0] < -0.7 or d[1] < -0.7)
            score = 1000.0 * out - 0.1 * cfg.fit_back_right * back_right - 0.01 * (lx + ly)
            if best is None or score < best[0]:
                best = (score, out, cx, cy, sx, sy)
    if best is None or best[1] > cfg.fit_outside_max:
        return None
    _, _, cx, cy, sx, sy = best
    # 축 정렬 좌표에서 경기장 좌표: 원점 (cx, cy), 축 방향 a = (sx, 0), b = (0, sy). 오른손이 되게 u, v를 고른다.
    a, b = np.array([sx, 0.0]), np.array([0.0, sy])
    if a[0] * b[1] - a[1] * b[0] > 0:
        eu, ev = a, b
    else:
        eu, ev = b, a
    origin = np.array([cx, cy])
    # 로봇(축 정렬 좌표 원점)의 경기장 좌표
    rel = -origin
    u, v = float(rel @ eu), float(rel @ ev)
    # 로봇 정면은 로봇 좌표 (1, 0) → 축 정렬 좌표 _rot(-th) @ (1, 0)
    f = _rot(-th) @ np.array([1.0, 0.0])
    yaw = math.atan2(float(f @ ev), float(f @ eu))
    return (u, v, yaw)


class CellMap:
    """9 × 9칸 장애물 지도 (칸마다 log-odds). 바깥 벽은 지도에 넣지 않는다."""

    def __init__(self, cfg: GridNavConfig):
        self.cfg = cfg
        self.n = int(cfg.grid_size)
        self.L = np.zeros((self.n, self.n))
        self.state = np.full((self.n, self.n), UNKNOWN, dtype=int)
        self.banned = set()          # 라이다로 막혀서 포기한 칸 사이 이동
        g = int(cfg.goal_cell)
        self.keep_free = {(0, 0), (g, g), (self.n - 1, self.n - 1)}   # 내 출발, 큐브, 상대 출발 칸
        for c in self.keep_free:
            self.state[c] = FREE
        self.version = 0                       # 막힌 칸이 바뀔 때마다 1씩 는다 (재계획·벽 지도 갱신 신호)
        self.forced = set()                    # 못 움직여서 막힌 것으로 둔 칸 (라이다로 확정한 칸이 아님)

    def update(self, pose, angles, dists, max_range=3.0):
        """pose: 경기장 좌표 로봇 자세. angles, dists: 로봇 기준 라이다 점."""
        cfg, n, cell = self.cfg, self.n, self.cfg.grid_cell
        side = n * cell
        x, y, yaw = pose
        use = dists < max_range
        a, r = yaw + angles[use], dists[use]
        c, s = np.cos(a), np.sin(a)
        # 장애물 면 점: 블록은 칸을 꽉 채우므로 면은 격자선 위에 있다. 세로 격자선(u = k·cell) 위의 점은 광선 진행
        # 방향 쪽 칸, 가로 격자선 위의 점도 같은 식으로 칸을 정한다. 두 선이 만나는 모서리 근처와 격자선에서 먼 점
        # (상대 로봇 등 곧은 면이 아닌 것)은 쓰지 않는다. 바깥 벽 위의 점도 뺀다.
        ex, ey = x + c * r, y + s * r
        tol = cfg.face_tol
        kx, ky = np.round(ex / cell), np.round(ey / cell)
        # 점 앞뒤로 이어지는 면의 방향. 면 방향이 격자선과 다른 점은 그 격자선의 면이 아니다. 블록이 격자에서 8 cm 어긋나면
        # 그 면이 다른 격자선과 만나는 곳의 점이 옆 칸의 면으로 잡혀, 비어 있는 칸이 막혔다 (2026-10-31 실기)
        tx, ty = np.roll(ex, -2) - np.roll(ex, 2), np.roll(ey, -2) - np.roll(ey, 2)
        straight = np.hypot(tx, ty) < 0.3
        on_vx = np.abs(ex - kx * cell) < tol
        on_hy = np.abs(ey - ky * cell) < tol
        near_cx = np.abs(ex - kx * cell) < tol * 1.5
        near_cy = np.abs(ey - ky * cell) < tol * 1.5
        inner = (ex > 0.05) & (ex < side - 0.05) & (ey > 0.05) & (ey < side - 0.05)
        face_v = on_vx & ~near_cy & inner & straight & (np.abs(tx) < np.abs(ty))      # 세로 면 (u 방향으로 맞은 면)
        face_h = on_hy & ~near_cx & inner & straight & (np.abs(ty) < np.abs(tx))
        hit_counts = np.zeros((n, n))
        iv = np.where(c > 0, kx, kx - 1)[face_v].astype(int)
        jv = (ey[face_v] / cell).astype(int)
        jh = np.where(s > 0, ky, ky - 1)[face_h].astype(int)
        ih = (ex[face_h] / cell).astype(int)
        for ii, jj in ((iv, jv), (ih, jh)):
            ok = (ii >= 0) & (ii < n) & (jj >= 0) & (jj < n)
            np.add.at(hit_counts, (ii[ok], jj[ok]), 1.0)
        # 지나간 칸: 광선 위 점 중 칸 가장자리(cell_margin)가 아닌 곳
        steps = np.arange(0.05, max_range, 0.05)
        along = steps[None, :] < (r[:, None] - 0.08)
        px = x + c[:, None] * steps[None, :]
        py = y + s[:, None] * steps[None, :]
        px, py = px[along], py[along]
        ok = (px > 0) & (px < side) & (py > 0) & (py < side)
        px, py = px[ok], py[ok]
        fx, fy = np.mod(px, cell), np.mod(py, cell)
        m = cfg.cell_margin
        core = (fx > m) & (fx < cell - m) & (fy > m) & (fy < cell - m)
        pass_counts = np.zeros((n, n))
        np.add.at(pass_counts, ((px[core] / cell).astype(int), (py[core] / cell).astype(int)), 1.0)
        # 한 스캔에서 칸 하나의 변화량은 제한한다 (가까운 칸에 점이 수십 개 찍혀 한 번에 확정되지 않게)
        self.L += np.minimum(hit_counts, 6.0) * cfg.cell_hit - np.minimum(pass_counts, 4.0) * cfg.cell_pass
        np.clip(self.L, -6.0, 6.0, out=self.L)
        self._decide()

    def _decide(self):
        cfg, n = self.cfg, self.n
        changed = False
        for i in range(n):
            for j in range(n):
                if (i, j) in self.keep_free:
                    continue
                L = self.L[i, j]
                if cfg.symmetric > 0:
                    L2 = self.L[n - 1 - i, n - 1 - j]
                    L = L + L2       # 점대칭 칸의 증거를 합친다
                new = BLOCKED if L > cfg.cell_blocked else FREE if L < cfg.cell_free else self.state[i, j]
                if (i, j) in self.forced or (new == FREE and self.state[i, j] == BLOCKED and L >= cfg.cell_release):
                    new = BLOCKED    # 장애물은 고정이라 웬만하면 풀지 않는다. 빈칸 증거가 cell_release 아래로 쌓였을 때만 푼다
                if new != self.state[i, j]:
                    changed |= (new == BLOCKED) or (self.state[i, j] == BLOCKED)
                    self.state[i, j] = new
        if changed:
            self.version += 1

    def force_block(self, i, j):
        """라이다 판정과 별개로 칸을 막는다. 점대칭 칸에는 퍼뜨리지 않고, 길이 없어지면 clear_forced()로 푼다."""
        if (i, j) in self.keep_free or not (0 <= i < self.n and 0 <= j < self.n) or self.state[i, j] == BLOCKED:
            return
        self.state[i, j] = BLOCKED
        self.forced.add((i, j))
        self.version += 1

    def ban_move(self, a, b):
        """칸 a와 b 사이 이동을 금지한다. 칸을 막지 않고 그 길만 포기한다 (큐브 칸도 건드리지 않는다)."""
        self.banned.add((a, b))
        self.banned.add((b, a))

    def clear_forced(self):
        if self.banned:                 # 길이 없어졌다. 포기했던 이동부터 되살린다
            self.banned.clear()
            return True
        if not self.forced:
            return False
        for c in self.forced:
            self.state[c] = UNKNOWN
        self.forced.clear()
        self._decide()
        self.version += 1
        return True

    def relax(self):
        """길이 없을 때 쓴다. 지금 증거가 막힌 쪽이 아닌 칸(L <= 0)을 푼다. 푼 칸이 있으면 True."""
        weak = (self.state == BLOCKED) & (self.L <= 0.0)
        if not weak.any():
            return False
        self.state[weak] = UNKNOWN
        self.version += 1
        return True

    def step_cost(self, a, b, visited=()):
        """칸 a에서 이웃 칸 b로 가는 비용. 모르는 칸과 이미 지나온 칸은 비싸게 쳐서 아는 새 길을 고른다."""
        cost = math.sqrt(2.0) if a[0] != b[0] and a[1] != b[1] else 1.0
        if b in visited:
            return cost * self.cfg.revisit_cost
        return cost * (self.cfg.unknown_cost if self.state[b] == UNKNOWN else 1.0)

    def path_ok(self, cells):
        """칸 목록을 지금 지도로 지나갈 수 있는지. plan()과 같은 규칙."""
        blocked = self.state == BLOCKED
        for a, b in zip(cells, cells[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            if blocked[b] or (a, b) in self.banned or (dx and dy and (blocked[a[0] + dx, a[1]] or blocked[a[0], a[1] + dy])):
                return False
        return True

    def plan(self, start, goal, avoid=None, visited=()):
        """4방향 + 대각선(양옆 칸이 막히지 않았을 때) A*. 모르는 칸은 빈칸으로 본다. avoid 칸은 지나가지 않는다. 칸 목록 또는 None."""
        n = self.n
        blocked = self.state == BLOCKED
        sqrt2 = math.sqrt(2.0)

        def h(c):
            dx, dy = abs(c[0] - goal[0]), abs(c[1] - goal[1])
            return dx + dy + (sqrt2 - 2.0) * min(dx, dy)

        best, parent = {start: 0.0}, {}
        heap = [(h(start), 0.0, start)]
        while heap:
            _, g, c = heapq.heappop(heap)
            if c == goal:
                path = [c]
                while c in parent:
                    c = parent[c]
                    path.append(c)
                return path[::-1]
            if g > best.get(c, math.inf):
                continue
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = c[0] + dx, c[1] + dy
                if not (0 <= nx < n and 0 <= ny < n) or blocked[nx, ny] or (nx, ny) == avoid:
                    continue
                if (c, (nx, ny)) in self.banned:
                    continue
                if dx and dy and (blocked[c[0] + dx, c[1]] or blocked[c[0], c[1] + dy]):
                    continue
                ng = g + self.step_cost(c, (nx, ny), visited)
                if ng < best.get((nx, ny), math.inf):
                    best[(nx, ny)] = ng
                    parent[(nx, ny)] = c
                    heapq.heappush(heap, (ng + h((nx, ny)), ng, (nx, ny)))
        return None


class KnownWalls:
    """스캔 맞추기용 지도: 바깥 벽과 확정된 장애물 칸의 면. map_return.GridMap을 경기장 좌표로 만든다."""

    def __init__(self, cfg: GridNavConfig):
        side = cfg.grid_size * cfg.grid_cell
        self.mcfg = MapConfig(map_res=cfg.match_res, map_half_size=side / 2 + 0.2,
                              match_range=cfg.match_range, match_angle_deg=cfg.match_angle_deg,
                              match_min_hit=cfg.match_min_hit)
        self.cfg = cfg
        self.map = GridMap(self.mcfg, (side / 2, side / 2))
        self.map.box = (0, self.map.n - 1, 0, self.map.n - 1)
        self.version = -1

    def rebuild(self, cells: CellMap):
        cfg, m = self.cfg, self.map
        side = cfg.grid_size * cfg.grid_cell
        L = np.full((m.n, m.n), -1.0, np.float32)
        xs = m.ox + (np.arange(m.n) + 0.5) * m.res
        X, Y = np.meshgrid(xs, xs)             # L[iy, ix]
        band = m.res * 0.75

        def rect(x0, y0, x1, y1):
            inx, iny = (X > x0 - band) & (X < x1 + band), (Y > y0 - band) & (Y < y1 + band)
            edge = (np.abs(X - x0) < band) | (np.abs(X - x1) < band) | (np.abs(Y - y0) < band) | (np.abs(Y - y1) < band)
            return inx & iny & edge

        L[rect(0.0, 0.0, side, side)] = 4.0
        for i, j in zip(*np.nonzero(cells.state == BLOCKED)):
            c = cfg.grid_cell
            L[rect(i * c, j * c, (i + 1) * c, (j + 1) * c)] = 4.0
        m.L = L
        self.version = cells.version

    def match(self, pose, angles, dists):
        return self.map.match(pose, angles, dists, self.mcfg)


class GridNav:
    """임무 1 격자 주행. step()에 스캔과 오도메트리를 넣으면 DriveCommand를 돌려준다."""

    def __init__(self, cfg: GapConfig, ncfg: GridNavConfig):
        self.cfg, self.ncfg = cfg, ncfg
        self._reset()

    def _reset(self):
        """지도·자세·진행 상태를 처음으로. 출발(start)마다 부른다."""
        ncfg = self.ncfg
        self.cells = CellMap(ncfg)
        self.walls = KnownWalls(ncfg)
        self.phase = 'IDLE'
        self.reason = ''
        self.pose = None             # 경기장 좌표 로봇 자세 (u, v, yaw)
        self.prev_odom = None
        self.fit_pts = []
        self.fit_raw = []
        self.path = None             # 경기장 좌표 점 목록 (칸 중심)
        self.path_cells = None
        self.full_cells = None       # 지금 따라가는 경로 전체 (목적지 칸까지). 비슷한 길로 자꾸 바꾸지 않게 기억한다
        self.visited = set()         # 큐브를 찾아가며 지나온 칸
        self.spot = None             # (자세, 시각). 방향과 상관없이 위치가 마지막으로 바뀐 때
        self.goal = None
        self.stop_cell = None        # GO에서 실제로 멈출 칸 (중앙 바로 앞 칸)
        self.search_face = True
        self.next_plan = 0.0
        self.plan_version = -1
        self.pivot = 0.0
        self.turned = 0.0
        self.progress = None         # (자세, 시각)
        self.backup_until = 0.0
        self.stuck_count = {}        # 칸 → 못 움직인 횟수
        self.corrected = False       # 마지막 스텝에 스캔 맞추기로 보정했는지
        self.retries = 0
        self.search_hold_until = 0.0
        self.look_until = 0.0
        self.back_from = 0.0
        self.tour_cell = None        # 큐브를 찾아 돌 때 지금 가는 칸. None이면 큐브 앞 칸으로 간다
        self.tour_seen = set()       # 이번 바퀴에 이미 간 칸
        self.t_start = None
        self.clear_from = None       # 복귀를 시작한 자리. 돌 자리를 찾아 후진하는 동안만 값이 있다

    # ---- 바깥에서 부르는 것 ----
    def start(self):
        """출발. 지도와 자세를 비우고 격자 맞추기부터 한다. 같은 노드로 여러 판을 돌릴 때 전 판의 장애물 지도·자세·
        다시 찾기 횟수가 남지 않게 한다 (2026-10-30 실기: 장애물을 옮기고 다시 출발했을 때 전 판 지도를 들고 출발했다)."""
        self._reset()
        self.phase = 'FIT'

    def start_return(self):
        """큐브를 잡았다. 출발 칸으로 돌아간다. 제자리로 돌 자리가 없으면 먼저 들어온 길로 후진한다 (_turn_blocked)."""
        if self.pose is None:
            return
        # 큐브를 집었으니 중앙 칸도 라이다대로 판단한다. 비었다고만 보면 그 칸에 장애물이 있을 때 복귀 경로가 그리로 난다 (2026-10-31 실기)
        g = int(self.ncfg.goal_cell)
        self.cells.keep_free.discard((g, g))
        self._set_goal((0, 0), 'RETURN')
        self.clear_from = self._axle()[:2]

    def resume_search(self, t):
        """그리퍼가 빈손으로 닫혔다. 큐브는 대개 렌즈 바로 앞 사각지대(렌즈 앞 약 12 cm 안)에 있어서
        그 자리에서 돌면 보이지 않는다. retry_backup_m만큼 물러나 멈춘 채 본다. 보이면 접근 노드가 다시 넘겨받고
        (횟수 제한 없음), retry_look 동안 안 보이면 둘레 칸을 돌며 찾는다."""
        if self.pose is None or self.goal is None:
            return
        self.retries += 1
        self.phase, self.path, self.pivot, self.progress = 'LOOK', None, 0.0, None
        # 그리퍼가 열릴 때까지 기다렸다가 물러난다. 닫힌 채 물러나면 큐브를 끌고 간다
        self.back_from = t + self.ncfg.retry_open_wait
        self.backup_until = self.back_from + self.ncfg.retry_backup_m / self.ncfg.retry_backup_speed
        self.look_until = self.backup_until + self.ncfg.retry_look

    def stop(self):
        self.phase = 'IDLE'

    def observe(self, ranges, angle_min, inc, range_min, odom):
        """스캔마다 부른다 (접근 노드가 제어하는 동안에도). 자세를 갱신하고 지도를 고친다."""
        ang, dist = scan_points(ranges, angle_min, inc, range_min, self.cfg, max_range=self.ncfg.fit_max_range)
        if self.phase == 'FIT':
            self.prev_odom = odom
            self.fit_pts.append(np.column_stack([np.cos(ang) * dist, np.sin(ang) * dist]))
            self.fit_raw.append((ang, dist))
            if len(self.fit_pts) >= self.ncfg.fit_scans:
                pose = fit_start(np.vstack(self.fit_pts), self.ncfg)
                if pose is None:
                    self.phase, self.reason = 'FAILED', '바깥 벽 두 면을 찾지 못함'
                    return
                self.pose = pose
                # 격자를 맞춘 스캔을 모두 지도에 넣는다. 1장만 넣으면 바로 옆 벽이 아직 "모름"인 채 경로를 짜서 벽 쪽으로 돌았다 (2026-10-31 실기)
                for a, d in self.fit_raw:
                    self.cells.update(self.pose, a, d)
                g = int(self.ncfg.goal_cell)
                self._set_goal((g, g), 'GO')
            return
        if self.pose is None or self.phase == 'IDLE':
            return
        # 오도메트리 변화로 예측
        px, py, pth = self.prev_odom
        dx, dy = odom[0] - px, odom[1] - py
        lx, ly = math.cos(pth) * dx + math.sin(pth) * dy, -math.sin(pth) * dx + math.cos(pth) * dy
        u, v, th = self.pose
        pred = (u + math.cos(th) * lx - math.sin(th) * ly, v + math.sin(th) * lx + math.cos(th) * ly,
                _wrap(th + _wrap(odom[2] - pth)))
        self.prev_odom = odom
        if self.walls.version != self.cells.version:
            self.walls.rebuild(self.cells)
        near = dist < 2.5
        est = self.walls.match(pred, ang[near], dist[near])
        self.corrected = est is not pred
        self.pose = est
        self.cells.update(self.pose, ang, dist)

    def step(self, ranges, angle_min, inc, range_min, t):
        """observe() 뒤에 부른다. 주행 명령."""
        stop = DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        if self.phase in ('IDLE', 'FIT', 'DONE', 'FAILED') or self.pose is None:
            return stop
        scan = prepare_scan(ranges, angle_min, inc, range_min, self.cfg, self.cfg.max_range)
        if scan is None:
            return stop
        front = scan.front_clearance
        u, v, th = self._axle()
        nc = self.ncfg

        if self.t_start is None:
            self.t_start = t
        if self.phase in ('GO', 'SEARCH', 'LOOK') and t - self.t_start > nc.search_time_limit:
            self.reason = f'{nc.search_time_limit:.0f}초 안에 큐브를 못 잡아 빈손으로 복귀'
            self.start_return()

        if self.phase == 'LOOK':
            if t < self.back_from:
                return stop
            if t < self.backup_until:
                back = -nc.retry_backup_speed if self._rear_clear(ranges, angle_min, inc, range_min) else 0.0
                return DriveCommand(back, 0.0, math.pi, front, True)
            if t < self.look_until:
                return stop
            self._next_tour()
            return stop

        if self.phase == 'SEARCH':
            rate = self.cfg.turn_in_place * 0.6
            if self.search_face:
                touring = self.tour_cell is not None      # 찾으러 다닐 때는 큐브가 칸 중앙에 있다고 보지 않는다. 바로 돈다
                if not touring:
                    gx, gy = cell_center(nc, *self.goal)
                    err = _wrap(math.atan2(gy - v, gx - u) - th)
                    if abs(err) > math.radians(5.0):
                        if self._turn_blocked(ranges, angle_min, inc, range_min, nc.search_clear):
                            self._next_tour()
                            return stop
                        return DriveCommand(0.0, math.copysign(rate, err), err, front, True)
                self.search_face, self.turned = False, 0.0
                self.search_hold_until = t + (0.0 if touring else nc.search_hold)
            if t < self.search_hold_until:
                # 큐브를 본 채 기다린다. 오는 길에 비스듬히 봐서 "앞이 막힘"이 되면 접근은 3초 뒤에 다시 시도하는데,
                # 바로 돌기 시작하면 그때 다른 곳을 보고 있어 한 바퀴를 돌고 실패했다 (시뮬레이션)
                return stop
            if self._turn_blocked(ranges, angle_min, inc, range_min, nc.search_clear):
                self._next_tour()
                return stop
            self.turned += rate * 0.1          # step()은 스캔마다(10 Hz) 불린다
            if self.turned >= 2 * math.pi * nc.search_turns:
                self._next_tour()
                return stop
            return DriveCommand(0.0, rate, 0.0, front, True)

        if self.clear_from is not None:
            # 큐브를 잡은 자리는 칸 중심이 아니라, 옆에 블록이 있으면 돌아설 때 몸체 앞 모서리가 스친다.
            # 곧게 들어온 길이니 돌 자리가 날 때까지 후진한다 (시뮬레이션: 약 2.5%의 판에서 스쳤다)
            backed = math.hypot(u - self.clear_from[0], v - self.clear_from[1])
            if backed < nc.return_backup_m and self._turn_blocked(ranges, angle_min, inc, range_min) \
                    and self._rear_clear(ranges, angle_min, inc, range_min):
                return DriveCommand(-nc.return_backup_speed, self._backup_steer(), math.pi, front, True)
            self.clear_from = None

        if t < self.backup_until:
            return DriveCommand(-nc.backup_speed if self._rear_clear(ranges, angle_min, inc, range_min) else 0.0,
                                0.0, math.pi, front, True)

        if self.phase == 'GO':
            self.visited.add(self.cell_of(u, v))
        if self.path is None or t >= self.next_plan or self.plan_version != self.cells.version:
            if not self._plan() and not (self.cells.clear_forced() and self._plan()):
                if self.phase == 'GO' and self._next_tour():    # 이 칸으로는 못 간다. 다른 칸으로
                    return stop
                if self.phase == 'RETURN':
                    # 큐브를 쥔 채 멈추면 끝이다. 약한 칸을 풀고, 그래도 없으면 제자리에서 다시 계획한다
                    self.cells.relax()
                    self.next_plan = t + nc.replan_period
                    self.path = None
                    return stop
                self.phase, self.reason = 'FAILED', '경로 없음'
                return stop
            self.next_plan = t + nc.replan_period

        gx, gy = cell_center(nc, *self.stop_cell)
        goal_dist = math.hypot(gx - u, gy - v)
        if self.phase == 'GO' and goal_dist < nc.arrive_tol:
            self.phase, self.search_face = 'SEARCH', True
            return stop
        if self.phase == 'RETURN' and goal_dist < nc.home_tolerance:
            self.phase = 'DONE'
            return stop

        target = self._lookahead((u, v), nc.lookahead)
        alpha = _wrap(math.atan2(target[1] - v, target[0] - u) - th)
        if self.pivot == 0.0 and abs(alpha) > math.radians(nc.pivot_angle_deg):
            wx, wy = self.path[1]
            to_wp = _wrap(math.atan2(wy - v, wx - u) - th)
            if abs(to_wp) < math.radians(nc.pivot_angle_deg) and math.hypot(wx - u, wy - v) > 0.03 \
                    and self._turn_blocked(ranges, angle_min, inc, range_min):
                # 벽이 가까워 여기서 돌면 몸체 모서리가 스친다. 칸 중심까지 곧게 간 뒤 돈다 (시뮬레이션: 중심 8 cm 앞에서 돌다 스쳤다)
                target, alpha = (wx, wy), to_wp
            else:
                # 칸 경계에서 돌지 않는다. 지나쳐 온 칸 중심이 등 뒤에 있으면 후진해서 그 자리에서 돈다 (시뮬레이션: 경계에서 돌다 블록 모서리에 닿았다)
                cx, cy = cell_center(nc, *self.cell_of(u, v))
                to_c = _wrap(math.atan2(cy - v, cx - u) - th)
                if math.hypot(cx - u, cy - v) > 0.05 and abs(_wrap(to_c - math.pi)) < math.radians(nc.pivot_angle_deg) \
                        and self._turn_blocked(ranges, angle_min, inc, range_min) \
                        and self._rear_clear(ranges, angle_min, inc, range_min):
                    return self._check_stuck(DriveCommand(-nc.retry_backup_speed, 0.0, math.pi, front, False), t)
                self.pivot = math.copysign(1.0, alpha)
        if self.pivot != 0.0:
            if abs(alpha) < math.radians(nc.pivot_done_deg) or alpha * self.pivot < 0:
                self.pivot = 0.0
            else:
                return self._check_stuck(DriveCommand(0.0, self.pivot * self.cfg.turn_in_place, alpha, front, False), t)
        rot = _clamp(nc.k_heading * alpha, self.cfg.max_angular)
        speed = nc.speed * max(0.0, math.cos(alpha)) ** nc.heading_slow_power
        # 앞 경로 꺾임 전에 감속
        ahead = self._lookahead((u, v), nc.lookahead + nc.bend_ahead)
        bend = abs(_wrap(math.atan2(ahead[1] - target[1], ahead[0] - target[0]) - math.atan2(target[1] - v, target[0] - u))) \
            if math.hypot(ahead[0] - target[0], ahead[1] - target[1]) > 1e-6 else 0.0
        speed *= max(nc.bend_min_scale, 1.0 - (1.0 - nc.bend_min_scale) * bend / (math.pi / 2))
        if front < nc.nav_slow:
            speed *= max(0.0, (front - nc.nav_stop) / (nc.nav_slow - nc.nav_stop))
        if scan.front_unknown:
            speed = 0.0
        speed = min(speed, 0.6 * goal_dist + 0.02)
        if speed > 0.0:
            speed = max(speed, min(nc.min_speed, 0.6 * goal_dist + 0.02))
        blocked = front < nc.nav_stop
        return self._check_stuck(DriveCommand(speed, rot, alpha, front, blocked), t)

    # ---- 내부 ----
    def _axle(self):
        """경로를 따라가는 기준점(바퀴 축)의 경기장 좌표와 방향. 지도와 자세는 라이다 기준이다."""
        u, v, th = self.pose
        return (u + self.ncfg.axle_x * math.cos(th), v + self.ncfg.axle_x * math.sin(th), th)

    def cell_of(self, u, v):
        c, n = self.ncfg.grid_cell, int(self.ncfg.grid_size)
        return (min(n - 1, max(0, int(u / c))), min(n - 1, max(0, int(v / c))))

    def _next_tour(self):
        """큐브가 안 보여 찾으러 다닐 다음 칸을 고른다. 큐브 칸에서 가까운 칸부터 넓혀 간다 (상하좌우 거리).
        둘레 칸은 지금 자리에서 먼 쪽(반대편)부터, 그보다 먼 칸은 가까운 칸부터 간다. 이미 본 칸과 지금 칸은 건너뛰고,
        둘레보다 먼 칸은 이미 본 칸 바로 옆이면 건너뛴다 (카메라로 이미 본 곳이라 도는 시간만 든다).
        전체를 다 봤으면 처음부터 다시 돈다. 갈 칸이 하나도 없으면 False."""
        g, n, c = self.goal, self.cells.n, self.ncfg
        u, v, _ = self._axle()
        self.tour_seen.add(self.cell_of(u, v))

        def dist(cell):
            x, y = cell_center(c, *cell)
            return math.hypot(x - u, y - v)

        def pick():
            for d in range(1, 2 * n):
                ring = [(g[0] + i, g[1] + j) for i in range(-d, d + 1) for j in range(-d, d + 1)
                        if abs(i) + abs(j) == d]
                ring = [x for x in ring if 0 <= x[0] < n and 0 <= x[1] < n
                        and self.cells.state[x] != BLOCKED and x not in self.tour_seen]
                if d > 1:
                    ring = [x for x in ring if not any((x[0] + i, x[1] + j) in self.tour_seen
                                                       for i, j in ((1, 0), (-1, 0), (0, 1), (0, -1)))]
                if ring:
                    return max(ring, key=dist) if d == 1 else min(ring, key=dist)
            return None

        cell = pick()
        if cell is None:
            self.tour_seen = set()
            cell = pick()
        if cell is None:
            return False
        self.tour_cell = cell
        self.tour_seen.add(cell)
        self.phase, self.path, self.pivot, self.progress, self.full_cells = 'GO', None, 0.0, None, None
        return True

    def _set_goal(self, cell, phase):
        self.goal, self.phase = cell, phase
        self.path, self.pivot, self.progress, self.full_cells = None, 0.0, None, None

    def _keep_path(self, here, cells, visited):
        """지금 경로가 아직 지나갈 수 있고 새 경로보다 plan_keep 넘게 길지 않으면 지금 경로의 남은 부분을 돌려준다."""
        old = self.full_cells
        if not old or old[-1] != cells[-1] or here not in old:
            return cells
        rest = old[old.index(here):]
        if not self.cells.path_ok(rest):
            return cells

        def length(path):
            return sum(self.cells.step_cost(a, b, visited) for a, b in zip(path, path[1:]))

        return rest if length(rest) <= length(cells) + self.ncfg.plan_keep else cells

    def _plan(self):
        u, v, th = self._axle()
        touring = self.phase == 'GO' and self.tour_cell is not None
        here = self.cell_of(u, v)
        visited = self.visited if self.phase == 'GO' else ()    # 복귀는 왔던 길이 가장 믿을 만하다
        if touring:
            # 큐브 칸은 다른 길이 없을 때만 지나간다. 찾으러 다니는 중이니 비었을 가능성이 높다 (그 칸이 유일한 길인 배치가 있다)
            cells = self.cells.plan(here, self.tour_cell, avoid=self.goal, visited=visited) \
                or self.cells.plan(here, self.tour_cell, visited=visited)
        else:
            cells = self.cells.plan(here, self.goal, visited=visited)
        self.plan_version = self.cells.version
        if cells is None:
            self.full_cells = None
            return False
        cells = self._keep_path(here, cells, visited)
        self.full_cells = cells
        if self.phase == 'GO' and not touring and len(cells) > 1:
            cells = cells[:-1]                 # 큐브 칸에는 들어가지 않는다
        self.stop_cell = cells[-1]
        self.path_cells = cells
        # 지금 칸의 중심도 지난다. 칸에 막 들어선 채로 다음 칸 중심으로 곧장 가면 꺾이는 곳에서 장애물 모서리를
        # 스친다 (시뮬레이션). 다음 칸 쪽으로 중심을 center_pass(5 cm)보다 더 지났을 때만 건너뛴다.
        # 0 cm로 판정하던 때는 꺾이는 칸 중심 18 cm 앞에서 옆 오차 2 cm 때문에 중심을 건너뛰어, 다음 칸 중심으로
        # 대각선 직행(64도) → 제자리 회전 → 벽 끝 모서리에 막혀 11초를 썼다 (2026-10-30 실기 4회차)
        c0 = cell_center(self.ncfg, *cells[0])
        pts = [(u, v)]
        if len(cells) == 1:
            pts.append(c0)
        else:
            c1 = cell_center(self.ncfg, *cells[1])
            dx, dy = c1[0] - c0[0], c1[1] - c0[1]
            passed = ((u - c0[0]) * dx + (v - c0[1]) * dy) / math.hypot(dx, dy)    # 다음 칸 쪽으로 중심을 지난 거리
            # 뒤에 있는 중심으로는 돌아가지 않는다. 출발 칸 중심 7 cm 앞에서 뒤로 돌아가려고 제자리에서 130도 돌았다 (2026-10-31 실기)
            ahead = (c0[0] - u) * math.cos(th) + (c0[1] - v) * math.sin(th) > 0.0
            if ahead and passed < self.ncfg.center_pass and math.hypot(c0[0] - u, c0[1] - v) > 0.03:
                pts.append(c0)
        self.path = pts + [cell_center(self.ncfg, *c) for c in cells[1:]]
        return True

    def _backup_steer(self):
        """복귀 전 후진의 회전 속도. 가장 가까운 격자 방향을 따라 지금 칸의 중앙선으로 돌아오게 한다.
        후진(v < 0)에서 옆 오차 d의 변화는 v × sin(방향 오차)이므로, d가 +쪽이면 방향 오차도 +쪽으로 둔다."""
        nc = self.ncfg
        u, v, th = self._axle()
        axis = round(th / (math.pi / 2)) * math.pi / 2
        cu, cv = cell_center(nc, *self.cell_of(u, v))
        d = -(u - cu) * math.sin(axis) + (v - cv) * math.cos(axis)
        want = _clamp(nc.return_backup_k_lat * d, 0.25)
        return _clamp(nc.return_backup_k_yaw * (want - _wrap(th - axis)), 0.5)

    def _turn_blocked(self, ranges, angle_min, inc, range_min, clear=None):
        """제자리로 돌면 몸체 모서리가 지나가는 원(바퀴 축 중심) 안에 벽이 있는지. 앞쪽 몸체 폭 안의 turn_self 안쪽 점은
        그리퍼·잡은 큐브로 보고 뺀다. 옆이나 뒤의 점은 벽이다 (2026-10-31 실기: 옆 12 cm 블록을 몸체로 보고 돌았다)."""
        ang, dist = scan_points(ranges, angle_min, inc, range_min, self.cfg, max_range=0.5)
        x, y = np.cos(ang) * dist, np.sin(ang) * dist
        own = (x > 0) & (np.abs(y) <= self.cfg.front_half_width) & (dist <= self.ncfg.turn_self)
        from_axle = np.hypot(x - self.ncfg.axle_x, y)
        if clear is not None:       # 점 하나는 잡음일 수 있다 (시뮬레이션: 20 cm 벽에서 한 점이 튀어 돌지 않았다)
            return np.count_nonzero(~own & (from_axle < clear)) >= 3
        return bool(np.any(~own & (from_axle < self.ncfg.turn_clear)))

    def _rear_clear(self, ranges, angle_min, inc, range_min):
        ang, dist = scan_points(ranges, angle_min, inc, range_min, self.cfg, max_range=0.5)
        x, y = np.cos(ang) * dist, np.sin(ang) * dist
        behind = (x < 0) & (np.abs(y) <= self.cfg.front_half_width)
        return not np.any(-x[behind] < self.ncfg.rear_stop)

    def _lookahead(self, p, ahead):
        pts = self.path
        best, bi, bu = math.inf, 0, 0.0
        for i in range(len(pts) - 1):
            ax, ay = pts[i]
            bx, by = pts[i + 1]
            dx, dy = bx - ax, by - ay
            L2 = dx * dx + dy * dy
            k = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
            d = math.hypot(p[0] - (ax + k * dx), p[1] - (ay + k * dy))
            if d < best - 1e-9:
                best, bi, bu = d, i, k
        qx = pts[bi][0] + (pts[bi + 1][0] - pts[bi][0]) * bu
        qy = pts[bi][1] + (pts[bi + 1][1] - pts[bi][1]) * bu
        remaining = ahead
        for i in range(bi, len(pts) - 1):
            bx, by = pts[i + 1]
            seg = math.hypot(bx - qx, by - qy)
            if seg >= remaining and seg > 0:
                return (qx + (bx - qx) * remaining / seg, qy + (by - qy) * remaining / seg)
            remaining -= seg
            qx, qy = bx, by
        return pts[-1]

    def _check_stuck(self, cmd, t):
        """앞이 막혀 오래 못 움직이면 경로의 다음 칸을 막힌 것으로 보고 다시 계획한다."""
        if self.progress is None:
            self.progress = (self.pose, t)
            self.spot = (self.pose, t)
        p0, t0 = self.progress
        s0, st = self.spot
        spinning = t - st > self.ncfg.spin_time        # 방향만 바뀌는 것은 나아가는 것이 아니다
        if math.hypot(self.pose[0] - s0[0], self.pose[1] - s0[1]) > 0.05:
            self.spot = (self.pose, t)
        if not spinning and (math.hypot(self.pose[0] - p0[0], self.pose[1] - p0[1]) > 0.05 or abs(_wrap(self.pose[2] - p0[2])) > 0.35):
            self.progress = (self.pose, t)
        elif spinning or t - t0 > (self.ncfg.blocked_time if cmd.blocked else self.ncfg.stuck_time):
            # 먼저 뒤로 물러났다가 다시 계획한다. 같은 칸 앞에서 계속 막히면 그 칸을 막힌 것으로 본다
            self.backup_until = t + self.ncfg.backup_time
            self.progress = (self.pose, t + self.ncfg.backup_time)
            self.spot = (self.pose, t + self.ncfg.backup_time)
            self.path, self.pivot = None, 0.0
            if (cmd.blocked or spinning) and self.path_cells and len(self.path_cells) > 1:
                # 라이다로 앞이 막혔다. 이 길(지름길)을 포기하고 다른 길로 다시 계획한다.
                # 칸을 막지 않으니 중앙(큐브) 칸으로 가는 목표는 그대로다
                here = self.cell_of(*self._axle()[:2])
                nxt = self.path_cells[1] if self.path_cells[0] == here else self.path_cells[0]
                if nxt != here:
                    self.cells.ban_move(here, nxt)
            if self.path_cells and len(self.path_cells) > 1:
                nxt = self.path_cells[1]
                self.stuck_count[nxt] = self.stuck_count.get(nxt, 0) + 1
                if self.stuck_count[nxt] >= self.ncfg.stuck_block and nxt not in (self.goal, self.stop_cell):
                    self.cells.force_block(*nxt)
        return cmd
