"""임무: 오른쪽 벽을 따라 탐색하다가 큐브를 잡으면 출발 위치로 돌아온다.

복귀 조건은 "큐브 확보"다. approach_node가 그리퍼를 닫아 잡은 것을 확인하면 ~/return_home을 불러
start_return()이 실행된다. explore_time이 0보다 크면 그 시간이 지나도 복귀한다(큐브 없이 시험할 때).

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
from robot_navigation.homing import HomeLocator, HomingConfig
from robot_navigation.map_return import MapConfig, MapReturn
from robot_navigation.wall_follower import WallConfig, WallFollower


@dataclass
class MissionConfig:
    explore_time: float = 0.0       # 0이면 시간으로는 복귀하지 않고 ~/return_home(큐브 확보)만 기다린다. 0보다 크면 이 시간(초) 뒤 복귀
    approach_radius: float = 0.8    # 출발 위치가 이 거리 안이고 방향이 트였으면 직접 간다
    home_tolerance: float = 0.01    # 출발 위치 이 거리 안이면 도착 (오도메트리·지도 기준). 스캔 맞추기가 되면 homing_tolerance를 쓴다
    approach_kp: float = 1.5        # 출발 위치 방향 오차(rad)당 회전 속도
    approach_retry: float = 3.0     # 직접 가다가 막히면 이 시간(초) 동안 벽 따라가기 후 다시 시도
    map_return: float = 0.0         # 1이면 탐색 중 지도를 만들고 복귀할 때 최단 경로로 돌아온다 (map_return.py). 0이면 벽 따라가기로 되짚는다


class Mission:
    def __init__(self, cfg: GapConfig, wcfg: WallConfig, mcfg: MissionConfig, mapcfg: MapConfig = None,
                 hcfg: HomingConfig = None):
        self.cfg, self.wcfg, self.mcfg = cfg, wcfg, mcfg
        self.mapcfg = mapcfg or MapConfig()
        self.hcfg = hcfg or HomingConfig()
        self.homefix = HomeLocator(cfg, self.hcfg)
        self.fixed = False                # 마지막 스텝에 출발 스캔 맞추기로 자세를 쟀는지
        self.mapret = None
        self.fallback_reason = ''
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
        self.mapret = MapReturn(self.cfg, self.mapcfg, pose) if self.mcfg.map_return > 0.0 else None
        self.fallback_reason = ''
        self.homefix.reset()
        self.fixed = False

    def _rel(self, pose):
        """출발 자세를 원점·방향 0으로 본 자세."""
        hx, hy, hth = self.home
        dx, dy = pose[0] - hx, pose[1] - hy
        return (math.cos(hth) * dx + math.sin(hth) * dy, -math.sin(hth) * dx + math.cos(hth) * dy, _wrap(pose[2] - hth))

    def _abs(self, rel):
        hx, hy, hth = self.home
        return (hx + math.cos(hth) * rel[0] - math.sin(hth) * rel[1], hy + math.sin(hth) * rel[0] + math.cos(hth) * rel[1],
                _wrap(hth + rel[2]))

    def _fix(self, ranges, angle_min, inc, range_min, pose):
        """출발 위치가 가까우면 출발 때 찍은 스캔에 지금 스캔을 맞춰 자세를 다시 잰다. (자세, 맞췄는지)."""
        rel = self.homefix.locate(ranges, angle_min, inc, range_min, self._rel(pose))
        self.fixed = rel is not None
        return (self._abs(rel), True) if rel is not None else (pose, False)

    def start_return(self, pose):
        if self.mapret is not None:
            self.phase = 'MAP_RETURN'
        else:
            self._start_turn(pose)

    def _start_turn(self, pose):
        self.phase = 'TURN'
        self.turn_left = math.pi
        self.last_yaw = pose[2]

    def step(self, ranges, angle_min, angle_increment, range_min, pose, t, dt):
        cfg, m = self.cfg, self.mcfg
        if self.phase in ('IDLE', 'DONE'):
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)

        if self.phase == 'EXPLORE':
            if m.explore_time > 0.0 and t - self.t_start >= m.explore_time:
                self.start_return(pose)
            else:
                if self.mapret is not None:
                    self.mapret.update(ranges, angle_min, angle_increment, range_min, pose)
                self.homefix.collect(ranges, angle_min, angle_increment, range_min, self._rel(pose))
                return self.wall.step(ranges, angle_min, angle_increment, range_min, dt)

        if self.phase == 'MAP_RETURN':
            est = self.mapret.est or pose  # 오도메트리를 지도에 맞춰 보정한 자세. 도착도 이 자세로 판단한다
            est, locked = self._fix(ranges, angle_min, angle_increment, range_min, est)
            self.mapret.locked = est if locked else None   # 출발 스캔에 맞춘 자세가 지도 맞추기보다 정확하다
            if locked:
                self.mapret.est = est
            tol = self.hcfg.homing_tolerance if locked else m.home_tolerance
            if math.hypot(self.home[0] - est[0], self.home[1] - est[1]) < tol:
                self.phase = 'DONE'
                return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
            cmd = self.mapret.step(ranges, angle_min, angle_increment, range_min, pose, t, dt)
            if cmd is not None:
                return cmd
            # 경로가 없거나 움직이지 못하면 갔던 길을 벽 따라 되짚는다
            self.fallback_reason = self.mapret.failed
            self._start_turn(pose)

        if self.phase == 'TURN':
            self.turn_left -= abs(_wrap(pose[2] - self.last_yaw))
            self.last_yaw = pose[2]
            if self.turn_left > 0.0:
                # 왼쪽으로 돈다. 오른쪽 벽을 따라왔으므로 왼쪽(통로 안쪽)이 대개 더 넓다.
                return DriveCommand(0.0, cfg.turn_in_place, math.pi, math.inf, True)
            self.phase = 'RETURN'
            self.wall.reset(side=+1.0)

        pose, locked = self._fix(ranges, angle_min, angle_increment, range_min, pose)
        dx, dy = self.home[0] - pose[0], self.home[1] - pose[1]
        dist = math.hypot(dx, dy)
        bearing = _wrap(math.atan2(dy, dx) - pose[2])
        if dist < (self.hcfg.homing_tolerance if locked else m.home_tolerance):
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

        # APPROACH: 출발 위치로 직접 간다. 출발 위치 앞에 장애물이 있어 막히면 잠시 벽 따라가기로 돌아간다.
        # 출발 위치가 벽에서 stop_distance만큼 떨어져 있으면 도착 직전 정면 벽이 stop_distance와 같아진다.
        # 출발 위치보다 먼 벽은 길을 막은 것이 아니므로 막힘으로 보지 않는다 (허용 오차 1 cm에서 맴돌았다).
        if abs(bearing) < math.pi / 2 and ((front < cfg.stop_distance and front < dist + 0.03) or front_unknown):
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
