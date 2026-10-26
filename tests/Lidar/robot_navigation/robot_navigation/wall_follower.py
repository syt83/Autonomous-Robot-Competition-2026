"""벽 따라가기 주행 코어 (planner: wall).

한쪽 벽(기본 오른쪽, 우수법)을 wall_dist 거리로 따라간다. 통로를 따라가며, 미로에서도 벽이
이어져 있으면 결국 출구에 닿는다. gap 방식은 "지금 가장 트여 보이는 쪽"으로 가서 방금 지나온 길로
되돌아가는 일이 많았다 (2026-10-26 녹화: 94초에 22번 돌아섬, 86%가 제자리 회전).

상태:
  FIND    아직 벽을 못 만남. 직진하다가 앞이 막히면 반대쪽으로 돌아 벽을 따라가는 쪽에 둔다.
  FOLLOW  따라가는 벽과의 거리·각도로 조향 (F1TENTH wall following 방식).
  INNER   앞이 막힘(안쪽 모서리). 벽 반대쪽으로 제자리 회전.
  OUTER   따라가던 벽이 끊김(바깥 모서리). 반지름 wall_dist로 벽 쪽으로 돌아 들어간다.

side=-1이 오른쪽 벽, +1이 왼쪽 벽이다. 왼쪽은 스캔 좌우를 뒤집어 같은 계산을 하고 회전만 반대로 한다.
ROS에 의존하지 않는다. 각도 규약은 gap_follower와 같다 (0 rad 정면, +가 왼쪽).
"""
import math
from dataclasses import dataclass

from robot_navigation.gap_follower import DriveCommand, GapConfig, _clamp, _wrap, prepare_scan


@dataclass
class WallConfig:
    wall_dist: float = 0.20        # 벽과 유지할 거리 (라이다 중심 기준). 400 mm 격자 통로 가운데
    wall_lost_dist: float = 0.45   # 옆 거리가 이보다 멀면 벽이 끊긴 것으로 본다
    # 정면 거리가 이보다 가까우면 안쪽 모서리로 보고 돈다 (stop_distance 이상). 0.32이면 400 mm 통로
    # 모서리에서 반대편 벽(약 0.3 m)을 막힘으로 보고 되돌아갔다 (시뮬레이션, 0.25에서 12개 경우 모두 성공).
    turn_distance: float = 0.25
    turn_release: float = 0.12     # 안쪽 모서리 회전은 정면이 turn_distance + 이 값보다 멀어지면 끝낸다
    wall_lookahead: float = 0.25   # 이만큼 앞에서의 벽 거리를 예측해서 조향 (클수록 부드럽고 늦다)
    wall_kp: float = 3.0           # (예측 벽 거리 - wall_dist) 1 m당 회전 속도 (rad/s)
    corner_speed: float = 0.08     # 바깥 모서리를 돌 때 전진 속도. 회전 = corner_speed / wall_dist
    ray_half_deg: float = 6.0      # 옆(90도)·앞옆(45도) 거리를 잴 때 쓰는 광선 묶음 반폭
    wall_match: float = 0.15       # 앞옆 거리가 같은 벽에서 나올 값(옆 / cos45)보다 이만큼 넘게 멀면 다른 벽


def _ray(angles, dists, center, half):
    vals = sorted(d for a, d in zip(angles, dists) if abs(_wrap(a - center)) <= half)
    return vals[len(vals) // 2] if vals else math.inf


class WallFollower:
    def __init__(self, cfg: GapConfig, wcfg: WallConfig, side: float = -1.0):
        self.cfg = cfg
        self.wcfg = wcfg
        self.side = side
        self.reset()

    def reset(self, side=None):
        if side is not None:
            self.side = side
        self.state = 'FIND'
        self.has_wall = False
        self.outer_turned = 0.0   # OUTER에서 돈 각도 (rad)

    def step(self, ranges, angle_min, angle_increment, range_min, dt):
        cfg, w = self.cfg, self.wcfg
        scan = prepare_scan(ranges, angle_min, angle_increment, range_min, cfg, cfg.max_range)
        if scan is None:
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        angles, dists, front, front_unknown = scan
        # 왼쪽 벽이면 좌우를 뒤집어 오른쪽 벽 계산을 그대로 쓴다.
        if self.side > 0:
            angles = [-a for a in angles]
        half = math.radians(w.ray_half_deg)
        a = _ray(angles, dists, -math.pi / 2, half)        # 옆 (벽 쪽 90도)
        b = _ray(angles, dists, -math.pi / 4, half)        # 앞옆 (벽 쪽 45도)

        v, rot, blocked = self._decide(a, b, front, front_unknown, dt)
        rot *= -self.side   # 오른쪽 벽 기준으로 계산한 회전을 실제 쪽으로 돌린다 (side=-1이면 그대로)
        return DriveCommand(v, rot, 0.0, front, blocked)

    def _decide(self, a, b, front, front_unknown, dt):
        """오른쪽 벽 기준으로 (전진, 회전, 막힘) 계산. 회전 +는 벽 반대쪽(왼쪽)."""
        cfg, w = self.cfg, self.wcfg

        # 안쪽 모서리 / 정면 막힘: 벽 반대쪽으로 제자리 회전. 정면이 충분히 트일 때까지 계속 돈다.
        if self.state == 'INNER':
            if front > w.turn_distance + w.turn_release and not front_unknown:
                self.state = 'FOLLOW' if self.has_wall else 'FIND'
            else:
                return 0.0, cfg.turn_in_place, True
        # 바깥 모서리를 도는 중에는 비스듬히 보이는 반대편 벽(400 mm 통로에서 약 0.3 m)을 막힘으로 보지
        # 않는다. 보면 안쪽 모서리로 착각해 반대로 돌아 되돌아갔다 (시뮬레이션). 정지 거리만 지킨다.
        limit = cfg.stop_distance if self.state == 'OUTER' else max(w.turn_distance, cfg.stop_distance)
        if front < limit or front_unknown:
            self.state = 'INNER'
            # 앞이 막혀 돌면 그 벽이 따라갈 쪽(오른쪽)에 오게 된다.
            self.has_wall = True
            return 0.0, cfg.turn_in_place, True

        wall_here = a < w.wall_lost_dist
        if self.state == 'OUTER':
            # 바깥 모서리를 도는 중에는 옆(90도) 광선이 벽 끝점을 스치며 값이 튄다. 앞옆(45도) 광선도
            # 같은 벽면에 닿아야(곧은 벽이면 b ≈ a / cos45) 다시 따라가기로 넘어간다. 아니면 끝점이나
            # 옆 통로의 다른 벽을 보고 FOLLOW로 바뀐 뒤, 반대편 벽을 안쪽 모서리로 착각해 반대로 돌았다
            # (시뮬레이션, 라이다 노이즈 30%).
            wall_here = wall_here and b < a / math.cos(math.pi / 4) + w.wall_match
        if wall_here:
            self.state = 'FOLLOW'
            self.has_wall = True
            self.outer_turned = 0.0
            return self._follow(a, b, front)

        if self.has_wall:
            # 바깥 모서리: 벽 쪽으로 반지름 wall_dist 원을 그리며 돈다.
            # 한 바퀴의 3/4을 돌아도 벽을 못 찾으면 벽을 잃은 것으로 보고 FIND로 돌아간다.
            self.state = 'OUTER'
            rot = -w.corner_speed / w.wall_dist
            self.outer_turned += abs(rot) * dt
            if self.outer_turned > 1.5 * math.pi:
                self.has_wall = False
                self.outer_turned = 0.0
                self.state = 'FIND'
            return w.corner_speed, rot, False

        # FIND: 직진해서 벽(또는 정면 장애물)을 만난다.
        self.state = 'FIND'
        return self._speed(front, 0.0), 0.0, False

    def _follow(self, a, b, front):
        cfg, w = self.cfg, self.wcfg
        # 옆(a)과 앞옆(b) 광선으로 벽의 각도와 거리를 구한다.
        #   alpha > 0: 벽이 앞으로 갈수록 로봇 쪽으로 다가온다(로봇이 벽 쪽으로 향함).
        # 앞옆 광선이 벽 끝을 넘어 멀리 닿으면(벽이 곧 끝남) 각도를 믿지 않고 옆 거리만 쓴다.
        theta = math.pi / 4
        if b < a / math.cos(theta) + 0.3:
            alpha = math.atan2(a - b * math.sin(theta), b * math.cos(theta))
        else:
            alpha = 0.0
        dist_now = a * math.cos(alpha)
        dist_future = dist_now - w.wall_lookahead * math.sin(alpha)
        err = dist_future - w.wall_dist                    # +면 벽에서 너무 멂 → 벽 쪽(오른쪽)으로
        rot = _clamp(-w.wall_kp * err, cfg.max_angular)
        return self._speed(front, rot), rot, False

    def _speed(self, front, rot):
        cfg = self.cfg
        scale = 1.0
        if front < cfg.slow_distance:
            scale = max(0.0, (front - cfg.stop_distance) / (cfg.slow_distance - cfg.stop_distance))
        # 크게 꺾을 때는 천천히 (회전 속도가 max_angular에 가까울수록 절반까지 줄인다).
        scale *= 1.0 - 0.5 * min(1.0, abs(rot) / cfg.max_angular)
        return cfg.max_linear * scale
