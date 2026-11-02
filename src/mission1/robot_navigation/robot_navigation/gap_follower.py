"""LiDAR 반응형 주행 코어 (Follow the Gap).

LaserScan 한 장을 받아 전진 속도와 회전 속도를 돌려준다. ROS에 의존하지 않으므로
노트북에서 합성 스캔으로 단위 시험할 수 있다. 현장 조정값은 코드에 두지 않고
config/drive.yaml에서 읽는다.

각도 규약: ROS와 같이 0 rad가 정면, +가 왼쪽(반시계)이다.
"""
import math
from collections import namedtuple
from dataclasses import dataclass


@dataclass
class GapConfig:
    # 라이다 장착 yaw. sensor_mounts.yaml의 lidar.yaw_deg와 같게 맞춘다.
    scan_yaw_deg: float = 0.0
    # 스캔 각도가 늘어나는 방향. +1이면 반시계(ROS 규약), -1이면 시계 방향(좌우가 뒤집힌 스캔).
    scan_direction: float = 1.0
    # 이보다 가까운 점은 로봇 자기 몸체(마운트, 그리퍼, 케이블)로 보고 무효값으로 처리한다.
    self_filter_range: float = 0.12
    # 이보다 가까운 점은 직전 스캔에도 같은 방향에 있을 때만 장애물로 인정한다 (confirm_near).
    near_confirm_range: float = 0.25
    # 정면 기준 좌우 몇 도까지 주행 방향 후보로 볼지.
    fov_deg: float = 90.0
    # 이보다 먼 값은 이 값으로 자른다. 경기장 3.6 m 안에서 먼 벽에 끌려가지 않게 한다.
    max_range: float = 1.5
    # max_range 안의 장애물 점마다 주변을 이 반경만큼 막힌 것으로 본다. 로봇 반폭 + 여유.
    bubble_radius: float = 0.12
    # 이 거리보다 멀어야 빈 공간(gap)으로 본다. stop_distance보다 크게 둔다.
    gap_threshold: float = 0.25
    # 정면 거리 = 로봇 앞쪽 폭 ±front_half_width 직사각형 안 점들의 최소 전방 거리(x).
    # 이 값이 stop_distance 미만이면 전진을 멈추고 제자리 회전한다.
    # 예전에는 정면 ±front_deg 부채꼴의 최소 거리를 써서, 400 mm 통로에서도 옆벽(±20도 광선이 0.58 m에서
    # 닿음) 때문에 감속하고 벽에 붙으면 멈춰 돌아섰다. 부채꼴 밖 앞 모서리 장애물은 놓쳤다 (2026-10-26).
    front_half_width: float = 0.10   # TB3 burger 반폭 0.09 + 1 cm
    # 정면 ±front_deg 광선 중 유효한 점 비율로 "정면이 안 보이는지" 판단한다 (min_front_valid_ratio).
    front_deg: float = 20.0
    # 라이다 중심 기준. 라이다→카메라 앞면 0.15(설계값) + 카메라 앞 여유 0.05. drive.yaml 설명 참고.
    stop_distance: float = 0.20
    # 정면 거리가 slow_distance 이하이면 선형으로 감속한다.
    slow_distance: float = 0.5
    max_linear: float = 0.18
    max_angular: float = 1.0
    # 목표 각도 오차에 대한 회전 P 게인.
    k_angular: float = 1.5
    # 막혔을 때 제자리 회전 속도.
    turn_in_place: float = 1.0
    # 무효값(0, inf, nan)이 이 각도 이상 연속되면 막힌 것으로 본다. 짧은 구간은 무시한다.
    max_invalid_deg: float = 10.0
    # 정면 ±front_deg 안에서 유효한 점 비율이 이보다 낮으면 정면을 모르는 것으로 보고 전진하지 않는다.
    min_front_valid_ratio: float = 0.5
    # 목표 방향 점수 = 주변 ±smooth_deg 평균 여유 거리(m) - front_weight × |정면과의 각도(rad)|
    #                 - prev_weight × |직전 목표와의 각도(rad)|
    smooth_deg: float = 5.0
    front_weight: float = 0.3
    prev_weight: float = 0.5
    # 정면 거리가 slow_distance 안이고 직전 목표가 정면에서 이 각도보다 벗어나 있으면,
    # 직전 목표와 같은 쪽(좌/우)만 후보로 본다 (벽 앞 좌우 떨림 방지).
    side_lock_deg: float = 15.0
    # grid 방식(local_planner) 전용: 로봇 주변 ±grid_range(m)를 grid_res(m) 칸으로 나눠 경로를 찾는다.
    # 경로에서 로봇으로부터 lookahead(m) 떨어진 점을 향해 조향한다.
    grid_range: float = 2.0
    grid_res: float = 0.05
    lookahead: float = 0.35
    # 로봇에서 aim_bias_range(m) 안의 칸은 직전 조향 방향에서 벗어난 만큼 경로 비용을 더한다
    # (최대 aim_bias × 칸 이동 거리). 비슷한 두 길 사이에서 경로가 좌우로 뒤집히지 않게 한다.
    aim_bias_range: float = 0.5
    aim_bias: float = 1.0


@dataclass
class DriveCommand:
    linear: float
    angular: float
    target_angle: float      # 선택한 진행 방향 (rad, 정면 0)
    front_clearance: float   # 로봇 앞 ±front_half_width 직사각형 안 최소 전방 거리 (m), 없으면 inf
    blocked: bool            # 정면이 막혀 제자리 회전 중인지
    # 고른 목표의 방향 (rad). gap 방식은 target_angle과 같고, grid 방식은 경로 끝 칸의 방향이다.
    # 다음 스캔의 prev_target으로 넘긴다. None이면 target_angle을 쓴다.
    goal_angle: float = None


def _wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def _clamp(value, limit):
    return max(-limit, min(limit, value))


def _turn_dir(prev_turn, prev_target, angles, clear, dists, w, cfg):
    """제자리 회전 방향 (+1 왼쪽, -1 오른쪽).

    이미 돌던 중이면 그 방향을 유지한다 (도리도리 방지).
    직진하다 처음 막혔을 때는 360도 전체에서 가장 적게 돌아도 되는 갈 곳 쪽으로 정한다.
    정면 ±fov만 보고 정하면 갈 곳이 뒤에 있을 때 아무 쪽으로나 돌다가 170도 가까이 돌았다
    (2026-10-26 녹화, 회전 한 번에 3~8초). 360도에 갈 곳이 없으면 거리 합이 큰 쪽으로 돈다.
    """
    if prev_turn:
        return math.copysign(1.0, prev_turn)
    # 막히기 직전에 이미 한쪽으로 크게 꺾고 있었으면 그 방향을 유지한다.
    # 새로 고르면 돌던 방향과 반대로 뒤집히는 경우가 있었다 (2026-10-26 녹화 재생).
    if prev_target is not None and abs(prev_target) > math.radians(cfg.side_lock_deg):
        return math.copysign(1.0, prev_target)
    best_i, _ = _pick(angles, clear, w, cfg, None, 0.0, math.pi)
    if best_i is not None and angles[best_i] != 0.0:
        return math.copysign(1.0, angles[best_i])
    left = sum(d for a, d in zip(angles, dists) if a > 0)
    right = sum(d for a, d in zip(angles, dists) if a < 0)
    return 1.0 if left >= right else -1.0


def _pick(angles, clear, w, cfg, prev_target, keep_side, limit):
    """|각도| ≤ limit 안에서 갈 수 있는 방향 중 점수가 가장 높은 (인덱스, 점수).
    keep_side가 ±1이면 그쪽 방향만 본다. 배열은 360도 원형으로 본다."""
    n = len(clear)
    best_i, best_score = None, -math.inf
    for i in range(n):
        if clear[i] <= cfg.gap_threshold or abs(angles[i]) > limit:
            continue
        if keep_side and angles[i] * keep_side < 0:
            continue
        score = (sum(clear[(i + k) % n] for k in range(-w, w + 1)) / (2 * w + 1)
                 - cfg.front_weight * abs(angles[i]))
        if prev_target is not None:
            score -= cfg.prev_weight * abs(_wrap(angles[i] - prev_target))
        if score > best_score:
            best_i, best_score = i, score
    return best_i, best_score


def confirm_near(ranges, prev_ranges, near_range, window=2, tolerance=0.05):
    """near_range보다 가까운 점은 직전 스캔의 같은 방향(±window 인덱스)에 비슷한 거리의 점이
    있을 때만 남기고, 아니면 무효값(0)으로 바꾼다.

    2026-10-25 실측에서 정면 0.13~0.14 m에 스캔마다 위치가 바뀌는 유령 점이 있었다.
    실제 벽은 연속된 스캔에서 같은 자리에 있으므로 이 검사를 통과한다.
    """
    out = list(ranges)
    n = len(out)
    for i, r in enumerate(ranges):
        if not (math.isfinite(r) and 0.0 < r < near_range):
            continue
        confirmed = False
        if prev_ranges is not None and len(prev_ranges) == n:
            for j in range(i - window, i + window + 1):
                p = prev_ranges[j % n]
                if math.isfinite(p) and p > 0.0 and abs(p - r) <= tolerance:
                    confirmed = True
                    break
        if not confirmed:
            out[i] = 0.0
    return out


Scan = namedtuple('Scan', 'angles dists front_clearance front_unknown')


def prepare_scan(ranges, angle_min, angle_increment, range_min, cfg, clip):
    """스캔 전처리. 두 주행 방식(gap, grid)이 같이 쓴다.

    - 각도를 로봇 정면 기준(scan_yaw_deg, scan_direction 반영)으로 바꾸고 360도 전체를 각도 순으로 정렬한다.
    - self_filter_range보다 가까운 점(몸체)과 0/inf/nan은 무효로 보고 채운다.
    - 로봇 앞 폭(±front_half_width) 안의 최소 전방 거리와, 정면 ±front_deg 광선의 유효점 비율을 구한다.
    유효한 점이 하나도 없으면 None.
    """
    yaw = math.radians(cfg.scan_yaw_deg)
    front = math.radians(cfg.front_deg)

    # 360도 전체 점을 (각도, 거리)로 모은다.
    # 주행 방향 후보는 정면 ±fov에서만 고르지만, 여유 거리 계산과 제자리 회전 방향은 360도를 본다.
    # (±fov만 쓰면 시야 바로 밖 장애물이 시야 안 방향을 막지 못한다)
    angles, dists, valids = [], [], []
    front_clearance = math.inf
    front_total = front_valid = 0
    for i, r in enumerate(ranges):
        a = _wrap(yaw + cfg.scan_direction * (angle_min + i * angle_increment))
        valid = math.isfinite(r) and r >= max(range_min, cfg.self_filter_range)
        if abs(a) <= front:
            front_total += 1
            front_valid += valid
        if valid:
            x, y = r * math.cos(a), r * math.sin(a)
            if x > 0.0 and abs(y) <= cfg.front_half_width:
                front_clearance = min(front_clearance, x)
        angles.append(a)
        dists.append(min(r, clip) if valid else clip)
        valids.append(valid)

    if not any(valids):
        return None

    # 각도 순으로 정렬한 뒤, 유효한 점에서 시작하도록 원형으로 돌려 놓는다.
    # 그러면 무효 구간이 배열 끝에서 처음으로 이어지는 경우도 한 번에 처리된다.
    order = sorted(range(len(angles)), key=angles.__getitem__)
    first = next(k for k, i in enumerate(order) if valids[i])
    order = order[first:] + order[:first]
    angles = [angles[i] for i in order]
    dists = [dists[i] for i in order]
    valids = [valids[i] for i in order]

    # 무효값 구간을 채운다.
    #   긴 구간: stop_distance에 장애물이 있다고 본다. 라이다가 가려지거나 불안정할 때
    #     그 방향을 뚫린 곳으로 착각해 벽으로 돌진하지 않게 한다.
    #   짧은 구간: 양옆 유효값 중 가까운 값으로 채운다. 먼 값으로 두면 벽에 가짜 구멍이 생겨
    #     벽 앞에서 목표가 그 구멍으로 튀며 좌우로 떨었다 (2026-10-25 녹화, 스캔마다 약 30%가 무효).
    min_run = max(1, int(math.radians(cfg.max_invalid_deg) / abs(angle_increment)))
    run_start = None
    for i, v in enumerate(valids + [True]):
        if not v and run_start is None:
            run_start = i
        elif v and run_start is not None:
            if i - run_start >= min_run:
                fill = cfg.stop_distance
            else:
                # 배열이 유효한 점에서 시작하므로 양옆(i는 끝이면 0번으로 돈다)은 항상 유효하다.
                fill = min(dists[run_start - 1], dists[i % len(dists)])
            for j in range(run_start, i):
                dists[j] = fill
            run_start = None

    front_unknown = front_total > 0 and front_valid / front_total < cfg.min_front_valid_ratio
    return Scan(angles, dists, front_clearance, front_unknown)


def compute(ranges, angle_min, angle_increment, range_min, cfg: GapConfig,
            prev_turn: float = 0.0, prev_target=None) -> DriveCommand:
    """스캔 한 장으로 주행 명령을 계산한다.

    prev_turn: 직전 명령이 제자리 회전(blocked)이었다면 그 회전 속도, 아니면 0.
      막혀서 돌기 시작하면 뚫릴 때까지 같은 방향으로 돌게 해서 좌우로 흔들리지 않게 한다.
    prev_target: 직전 스캔에서 고른 목표 방향 (rad, blocked였으면 None).
      비슷한 후보가 여럿일 때 직전 목표 쪽을 고르게 한다.
    """
    fov = math.radians(cfg.fov_deg)
    scan = prepare_scan(ranges, angle_min, angle_increment, range_min, cfg, cfg.max_range)
    if scan is None:
        return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
    angles, dists, front_clearance, front_unknown = scan

    # 방향마다 "로봇 폭으로 그 방향으로 가면 얼마나 갈 수 있는지(clear)"를 구한다.
    # 장애물 점 d는 좌우 asin(bubble_radius / d) 안의 방향을 d까지로 제한한다.
    # 예전에는 이 범위를 아예 막아서, 1.5 m 안에 무엇이든 있으면 그 방향 전체가 막혔다.
    # 그래서 방 안에서는 시야 끝 부스러기 구간만 남아 좌우로 번갈아 돌았다 (2026-10-25 녹화).
    n = len(dists)
    clear = list(dists)
    for i, d in enumerate(dists):
        if d >= cfg.max_range:
            continue
        half_width = math.asin(min(1.0, cfg.bubble_radius / d)) if d > 0 else math.pi / 2
        span = int(half_width / abs(angle_increment))
        for k in range(i - span, i + span + 1):
            j = k % n
            if d < clear[j]:
                clear[j] = d

    # 갈 수 있는 방향 중 점수가 가장 높은 방향을 목표로 한다.
    #   점수 = 주변 평균 clear - 정면에서 벗어난 만큼 - 직전 목표에서 벗어난 만큼
    # 평균을 쓰는 이유: 장애물 바로 옆을 스치는 방향보다 트인 곳 가운데를 고르게 한다.
    # 직전 목표 항: 비슷한 후보가 좌우에 있을 때 스캔마다 목표가 뒤집히지 않게 한다.
    w = max(1, int(math.radians(cfg.smooth_deg) / abs(angle_increment)))
    # 벽 가까이(slow_distance 안)에서는 이미 정한 쪽(좌/우)을 유지한다. 정면을 거쳐 반대편으로
    # 넘어가면 벽 앞에서 좌우로 떤다 (2026-10-25 녹화).
    keep_side = 0.0
    if (prev_target is not None and front_clearance < cfg.slow_distance
            and abs(prev_target) > math.radians(cfg.side_lock_deg)):
        keep_side = math.copysign(1.0, prev_target)
    best_i, best_score = _pick(angles, clear, w, cfg, prev_target, keep_side, fov)

    if best_i is None:
        # 정면 ±fov에 갈 곳이 없으면(또는 정한 쪽에 없으면) 제자리 회전한다.
        turn = cfg.turn_in_place * _turn_dir(prev_turn, prev_target, angles, clear, dists, w, cfg)
        return DriveCommand(0.0, turn, math.copysign(fov, turn), front_clearance, True)

    target = angles[best_i]

    if front_clearance < cfg.stop_distance or front_unknown:
        turn = cfg.turn_in_place * _turn_dir(prev_turn, prev_target, angles, clear, dists, w, cfg)
        return DriveCommand(0.0, turn, target, front_clearance, True)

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
    )
