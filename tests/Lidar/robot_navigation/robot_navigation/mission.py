"""시험용 임무: 오른쪽 벽을 따라 explore_time초 주행한 뒤 출발 위치로 돌아온다.

원래 복귀 조건은 "큐브를 잡으면"이다. 큐브 연동 전까지 시간으로 대신 시험한다.
TODO(A·B): grasp_sequencer가 확보 성공을 알리면 start_return()을 부르도록 바꾼다.

단계:
  EXPLORE  오른쪽 벽 따라가기 (WallFollower side=-1)
  TURN     제자리에서 180도 회전 (오도메트리 yaw 기준)
  RETURN   왼쪽 벽 따라가기. 나갈 때 오른쪽에 둔 벽을 왼쪽에 두고 따라가므로 온 길을 거꾸로 되짚는다.
  APPROACH 출발 위치가 approach_radius 안이고 그 방향이 트여 있으면 출발 위치로 직접 간다.
  DONE     출발 위치 home_tolerance 안에 도착. 정지.

오도메트리 오차는 APPROACH 진입·도착 판단에만 영향을 준다. 길 찾기는 벽을 따라가므로 오차와 무관하다.
ROS에 의존하지 않는다.
"""
import math
from dataclasses import dataclass

from robot_navigation.gap_follower import DriveCommand, GapConfig, _clamp, _wrap, prepare_scan
from robot_navigation.wall_follower import WallConfig, WallFollower


@dataclass
class MissionConfig:
    explore_time: float = 60.0      # 이 시간(초) 주행한 뒤 복귀 시작
    approach_radius: float = 0.8    # 출발 위치가 이 거리 안이고 방향이 트였으면 직접 간다
    home_tolerance: float = 0.10    # 출발 위치 이 거리 안이면 도착
    approach_kp: float = 1.5        # 출발 위치 방향 오차(rad)당 회전 속도
    approach_retry: float = 3.0     # 직접 가다가 막히면 이 시간(초) 동안 벽 따라가기 후 다시 시도


class Mission:
    def __init__(self, cfg: GapConfig, wcfg: WallConfig, mcfg: MissionConfig):
        self.cfg, self.wcfg, self.mcfg = cfg, wcfg, mcfg
        self.wall = WallFollower(cfg, wcfg, side=-1.0)
        self.phase = 'IDLE'
        self.home = None
        self.t_start = 0.0
        self.turn_left = 0.0
        self.last_yaw = None
        self.retry_until = 0.0

    def start(self, pose, t):
        """출발. pose = (x, y, yaw) 오도메트리."""
        self.home = pose
        self.t_start = t
        self.phase = 'EXPLORE'
        self.wall.reset(side=-1.0)

    def start_return(self, pose):
        self.phase = 'TURN'
        self.turn_left = math.pi
        self.last_yaw = pose[2]

    def step(self, ranges, angle_min, angle_increment, range_min, pose, t, dt):
        cfg, m = self.cfg, self.mcfg
        if self.phase in ('IDLE', 'DONE'):
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)

        if self.phase == 'EXPLORE':
            if t - self.t_start >= m.explore_time:
                self.start_return(pose)
            else:
                return self.wall.step(ranges, angle_min, angle_increment, range_min, dt)

        if self.phase == 'TURN':
            self.turn_left -= abs(_wrap(pose[2] - self.last_yaw))
            self.last_yaw = pose[2]
            if self.turn_left > 0.0:
                # 왼쪽으로 돈다. 오른쪽 벽을 따라왔으므로 왼쪽(통로 안쪽)이 대개 더 넓다.
                return DriveCommand(0.0, cfg.turn_in_place, math.pi, math.inf, True)
            self.phase = 'RETURN'
            self.wall.reset(side=+1.0)

        dx, dy = self.home[0] - pose[0], self.home[1] - pose[1]
        dist = math.hypot(dx, dy)
        bearing = _wrap(math.atan2(dy, dx) - pose[2])
        if dist < m.home_tolerance:
            self.phase = 'DONE'
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)

        scan = prepare_scan(ranges, angle_min, angle_increment, range_min, cfg, cfg.max_range)
        if scan is None:
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        angles, dists, front, front_unknown = scan

        if self.phase == 'RETURN':
            if dist < m.approach_radius and t >= self.retry_until and _line_clear(
                    angles, dists, bearing, dist, cfg.bubble_radius):
                self.phase = 'APPROACH'
            else:
                return self.wall.step(ranges, angle_min, angle_increment, range_min, dt)

        # APPROACH: 출발 위치로 직접 간다. 앞이 막히면 잠시 벽 따라가기로 돌아간다.
        if abs(bearing) < math.pi / 2 and (front < cfg.stop_distance or front_unknown):
            self.phase = 'RETURN'
            self.retry_until = t + m.approach_retry
            return self.wall.step(ranges, angle_min, angle_increment, range_min, dt)
        rot = _clamp(m.approach_kp * bearing, cfg.max_angular)
        if abs(bearing) > math.radians(30):
            v = 0.0                       # 먼저 방향을 맞춘다
        else:
            v = min(cfg.max_linear, 0.5 * dist + 0.03) * math.cos(bearing)
        return DriveCommand(v, rot, bearing, front, False)


def _line_clear(angles, dists, bearing, dist, radius):
    """bearing 방향으로 dist까지 로봇 폭(radius)으로 갈 수 있는지 (스캔 기준)."""
    for a, d in zip(angles, dists):
        diff = abs(_wrap(a - bearing))
        if diff > math.pi / 2 or d > dist + radius:
            continue
        # 점과 직선(로봇→출발 위치) 사이 거리
        if d * math.sin(diff) < radius and d * math.cos(diff) < dist:
            return False
    return True
