"""임무: 경기장 중앙(큐브 자리)까지 경로를 계획해 가고, 큐브를 잡으면 출발 위치로 돌아온다.

복귀 조건은 "큐브 확보"다. approach_node가 그리퍼를 닫아 잡은 것을 확인하면 ~/return_home을 불러
start_return()이 실행된다. explore_time이 0보다 크면 그 시간이 지나도 복귀한다(큐브 없이 시험할 때).

단계:
  GOTO        카메라로 아직 못 본 바닥 중 (경로 거리 + goal_bias × 중앙까지 거리)가 가장 작은 곳을 골라
              지도 경로(최단 거리 + 최소 곡률, map_return.py)로 간다. replan_period마다 다시 고른다.
              중앙(goal_x, goal_y)은 규정의 큐브 자리라 그쪽을 먼저 보지만, 시험 코스처럼 중앙이 아니어도 갈 수 있는 곳을 다 본다.
              goal_auto면 출발 스캔에서 가까운 바깥 벽 두 면의 반대 대각선 쪽을 중앙으로 고른다.
              가다가 막히면 그 목표 주변(blacklist_radius)을 빼고 다시 고른다.
              큐브가 1.2 m 안에 보이면 approach_node가 twist_mux 우선순위로 넘겨받는다.
  LOOK        그리퍼가 빈손으로 닫혔다(resume_search). 그리퍼가 열리기를 기다렸다가 물러나서 멈춘 채 본다. 큐브는 대개 카메라
              사각지대에 있어서 그 자리에서는 안 보인다. 보이면 approach_node가 다시 넘겨받고, 안 보이면 GOTO로 탐색을 이어 간다.
  SEARCH      갈 수 있는 곳을 다 봤으면 제자리에서 한 바퀴 돌며 카메라로 큐브를 찾는다.
  WAIT        다 돌았는데 큐브 확보 신호가 없으면 그 자리에서 기다린다.
  MAP_RETURN  지도에서 출발 위치까지 최단 경로로 돌아온다. 출발점 가까이에서는 출발 스캔 맞추기(homing.py)로 정밀 도착.
  DONE        출발 위치 home_tolerance 안에 도착. 정지.

경로가 없거나 움직이지 못하면 경로를 지우고 다시 계획한다 (fallback_reason에 이유를 남긴다).
ROS에 의존하지 않는다.
"""
import math
from dataclasses import dataclass

import numpy as np

from robot_navigation.gap_follower import DriveCommand, GapConfig, _wrap
from robot_navigation.homing import HomeLocator, HomingConfig, scan_points
from robot_navigation.map_return import MapConfig, MapReturn


@dataclass
class MissionConfig:
    explore_time: float = 0.0       # 0이면 시간으로는 복귀하지 않고 ~/return_home(큐브 확보)만 기다린다. 0보다 크면 이 시간(초) 뒤 복귀
    home_tolerance: float = 0.01    # 출발 위치 이 거리 안이면 도착 (오도메트리·지도 기준). 스캔 맞추기가 되면 homing_tolerance를 쓴다
    # 출발 스캔으로 잰 실제 거리가 near_done_dist 안인데 near_done_time초 동안 1 cm도 더 가까워지지 못하면 거기서 도착으로 본다.
    # 큐브를 든 채 바퀴가 헛돌아(바퀴로는 32 cm 갔는데 실제로는 그대로) 출발점 6 cm 앞에서 맴돌았다 (2026-10-27 실기 rec16).
    near_done_dist: float = 0.08
    near_done_time: float = 2.0
    # 탐색 목표: 출발 자세 기준 앞(goal_x), 왼쪽(goal_y) 거리 (m). 규정: 출발 칸 (1,9)에서 중앙 (5,5)까지 가로·세로 1.6 m
    goal_x: float = 1.6
    goal_y: float = 1.6
    goal_auto: float = 1.0          # 1이면 goal_x·goal_y의 부호를 출발 스캔으로 정한다 (가까운 바깥 벽의 반대쪽). 0이면 적힌 부호대로
    search_speed: float = 0.8       # 둘러볼 때 제자리 회전 속도 (rad/s)
    # 빈손으로 닫혔을 때 (LOOK)
    retry_open_wait: float = 1.5    # 그리퍼가 열릴 때까지 기다린 뒤 물러난다. 닫힌 채 물러나면 큐브를 끌고 간다 (초)
    retry_backup_m: float = 0.35    # 물러날 거리 (m, 오도메트리)
    retry_backup_speed: float = 0.12  # 그 후진 속도 (m/s)
    retry_look: float = 2.5         # 물러난 뒤 큐브가 보이기를 기다리는 시간 (초)


class Mission:
    def __init__(self, cfg: GapConfig, mcfg: MissionConfig, mapcfg: MapConfig = None, hcfg: HomingConfig = None):
        self.cfg, self.mcfg = cfg, mcfg
        self.mapcfg = mapcfg or MapConfig()
        self.hcfg = hcfg or HomingConfig()
        self.homefix = HomeLocator(cfg, self.hcfg)
        self.fixed = False                # 마지막 스텝에 출발 스캔 맞추기로 자세를 쟀는지
        self.odom_fix = None              # 출발점을 오도메트리 없이 알아본 뒤 오도메트리에 더할 보정 (dx, dy, dyaw)
        self.home_found = False           # 그렇게 출발점을 알아본 적이 있는지 (로그용)
        # 오도메트리가 고장 났다는 증거(회전 명령을 내는데 방향이 거의 안 바뀜: 바퀴가 떠서 헛돎)가 있으면 True.
        # 이때만 오도메트리 없이 출발점을 알아본다. 평소에도 하면 생김새가 같은 다른 곳을 출발점으로 오인했다 (시뮬레이션).
        self.odom_suspect = False
        self._rot_cmd = 0.0                # 마지막 명령 회전 속도
        self._rot_win = [0.0, 0.0, 0.0]    # [명령 회전 누적, 실제 회전 누적, 시간]
        self._last_yaw = None
        self.cube_visible = False         # 카메라에 큐브가 보이는지 (drive_node가 넣는다. 로그용)
        self.near_best = math.inf          # 출발 스캔으로 잰 가장 가까운 거리와 그때 시각 (near_done 판단용)
        self.near_t = 0.0
        self.done_reason = ''
        self.mapret = None
        self.fallback_reason = ''         # 마지막으로 경로를 다시 계획한 이유
        self.replans = 0                  # 실패해서 다시 계획한 횟수
        self.goal = None                  # 중앙 (오도메트리 좌표 x, y). 첫 스텝에 출발 스캔으로 정한다. 탐색 목표를 고를 때 치우침에 쓴다
        self.target = None                # 지금 가는 탐색 목표 (못 본 바닥)
        self.blacklist = []               # 가다가 막힌 탐색 목표들
        self.next_target = 0.0
        self.phase = 'IDLE'
        self.home = None
        self.t_start = 0.0
        self.search_left = 0.0            # SEARCH에서 더 돌아야 하는 각도 (rad)
        self.last_yaw = None
        self.look_from = None             # LOOK: 물러나기 시작한 자리
        self.back_from = 0.0              # LOOK: 물러나기 시작할 시각
        self.back_until = 0.0             # LOOK: 바퀴가 헛돌아도 이 시각에는 그만 물러난다
        self.look_until = None            # LOOK: 다 물러난 뒤 큐브를 기다릴 시각

    def start(self, pose, t):
        """출발. pose = (x, y, yaw) 오도메트리."""
        self.home = pose
        self.t_start = t
        self.phase = 'GOTO'
        self.mapret = MapReturn(self.cfg, self.mapcfg, pose)
        self.goal = None
        self.target = None
        self.blacklist = []
        self.next_target = 0.0
        self.fallback_reason = ''
        self.replans = 0
        self.homefix.reset()
        self.fixed = False
        self.odom_fix = None
        self.home_found = False
        self.odom_suspect = False
        self.near_best = math.inf
        self.done_reason = ''
        self._rot_win = [0.0, 0.0, 0.0]
        self._last_yaw = None

    def _rel(self, pose):
        """출발 자세를 원점·방향 0으로 본 자세."""
        hx, hy, hth = self.home
        dx, dy = pose[0] - hx, pose[1] - hy
        return (math.cos(hth) * dx + math.sin(hth) * dy, -math.sin(hth) * dx + math.cos(hth) * dy, _wrap(pose[2] - hth))

    def _abs(self, rel):
        hx, hy, hth = self.home
        return (hx + math.cos(hth) * rel[0] - math.sin(hth) * rel[1], hy + math.sin(hth) * rel[0] + math.cos(hth) * rel[1],
                _wrap(hth + rel[2]))

    def _corrected(self, pose):
        """오도메트리 자세에 출발점 보정(odom_fix)을 적용한다."""
        if self.odom_fix is None:
            return pose
        fx, fy, fth = self.odom_fix
        c, s_ = math.cos(fth), math.sin(fth)
        return (fx + c * pose[0] - s_ * pose[1], fy + s_ * pose[0] + c * pose[1], _wrap(pose[2] + fth))

    def _fix(self, ranges, angle_min, inc, range_min, pose, t, odom=None):
        """출발 위치가 가까우면 출발 때 찍은 스캔에 지금 스캔을 맞춰 자세를 다시 잰다. (자세, 맞췄는지).

        오도메트리로 본 자세가 멀어도 지금 스캔이 출발 스캔과 확실히 같으면 출발점으로 본다(locate_global).
        그때 odom이 주어지면 이후 오도메트리에 더할 보정을 기억해 둔다.
        """
        rel = self.homefix.locate(ranges, angle_min, inc, range_min, self._rel(pose))
        if rel is None and self.odom_suspect:
            guess = self._rel(pose)
            rel = self.homefix.locate_global(ranges, angle_min, inc, range_min, t, guess[2])
            if rel is not None and math.hypot(rel[0] - guess[0], rel[1] - guess[1]) > self.hcfg.homing_global_dist:
                rel = None
            if rel is not None:
                self.home_found = True
                if odom is not None:
                    p = self._abs(rel)
                    fth = _wrap(p[2] - odom[2])
                    c, s_ = math.cos(fth), math.sin(fth)
                    self.odom_fix = (p[0] - (c * odom[0] - s_ * odom[1]), p[1] - (s_ * odom[0] + c * odom[1]), fth)
        self.fixed = rel is not None
        return (self._abs(rel), True) if rel is not None else (pose, False)

    def _arrived(self, dist, locked, t):
        """도착 판단. 출발 스캔으로 잰 자세면 homing_tolerance, 아니면 home_tolerance.
        출발 스캔으로 잰 거리가 near_done_dist 안에서 near_done_time초 동안 줄지 않아도 도착으로 본다."""
        m = self.mcfg
        if dist < (self.hcfg.homing_tolerance if locked else m.home_tolerance):
            self.done_reason = ''
            return True
        if not locked or dist >= m.near_done_dist:
            self.near_best = math.inf
            return False
        if dist < self.near_best - 0.01:
            self.near_best, self.near_t = dist, t
        elif t - self.near_t >= m.near_done_time:
            self.done_reason = f'출발점 {dist * 100:.0f} cm 앞에서 더 가까워지지 못함'
            return True
        return False

    def start_return(self, pose):
        self.phase = 'MAP_RETURN'
        self.mapret.set_goal(self.home[:2], unknown_free=False)

    def resume_search(self, pose, t):
        """그리퍼가 빈손으로 닫혔다. 물러나서 큐브를 다시 본다. 탐색 중이 아니면 무시한다."""
        if self.phase not in ('GOTO', 'SEARCH', 'WAIT', 'LOOK'):
            return
        m = self.mcfg
        self.phase = 'LOOK'
        self.look_from = pose[:2]
        self.back_from = t + m.retry_open_wait
        self.back_until = self.back_from + 2.0 * m.retry_backup_m / m.retry_backup_speed
        self.look_until = None

    def _rear_clear(self, ranges, angle_min, inc, range_min):
        ang, dist = scan_points(ranges, angle_min, inc, range_min, self.cfg, max_range=0.5)
        x, y = np.cos(ang) * dist, np.sin(ang) * dist
        behind = (x < 0.0) & (np.abs(y) <= self.cfg.front_half_width)
        return not np.any(-x[behind] < self.mapcfg.rear_clear)

    def _look(self, ranges, angle_min, inc, range_min, pose, t):
        """LOOK: 기다림 → 물러남 → 멈춰서 봄 → GOTO. 뒤가 막히면 거기서 멈춰서 본다."""
        m, stop = self.mcfg, DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        if t < self.back_from:
            self.look_from = pose[:2]
            return stop
        if self.look_until is None:
            backed = math.hypot(pose[0] - self.look_from[0], pose[1] - self.look_from[1])
            if backed < m.retry_backup_m and t < self.back_until and self._rear_clear(ranges, angle_min, inc, range_min):
                return DriveCommand(-m.retry_backup_speed, 0.0, math.pi, math.inf, True)
            self.look_until = t + m.retry_look
        if t < self.look_until:
            return stop
        self.phase = 'GOTO'
        self.next_target = t
        self.mapret.next_plan = -math.inf     # 물러난 자리에서 바로 다시 계획한다
        return stop

    def _pick_goal(self, ranges, angle_min, inc, range_min):
        """출발 자세 기준 목표 (앞, 왼쪽). goal_auto면 앞·뒤, 왼쪽·오른쪽 중 벽이 먼 쪽으로 부호를 정한다.

        출발 칸은 경기장 모서리라 바깥 벽 두 면이 가깝다. 중앙은 두 벽에서 멀어지는 대각선 쪽이다.
        """
        m, cfg = self.mcfg, self.cfg
        if m.goal_auto <= 0.0:
            return m.goal_x, m.goal_y
        r = np.asarray(ranges, dtype=np.float64)
        a = math.radians(cfg.scan_yaw_deg) + cfg.scan_direction * (angle_min + np.arange(len(r)) * inc)
        a = np.arctan2(np.sin(a), np.cos(a))
        ok = np.isfinite(r) & (r >= max(range_min, cfg.self_filter_range))

        def clearance(direction):
            near = ok & (np.abs(np.arctan2(np.sin(a - direction), np.cos(a - direction))) < math.radians(20))
            return float(np.median(r[near])) if near.any() else math.inf

        sx = 1.0 if clearance(0.0) >= clearance(math.pi) else -1.0
        sy = 1.0 if clearance(math.pi / 2) >= clearance(-math.pi / 2) else -1.0
        return sx * abs(m.goal_x), sy * abs(m.goal_y)

    def _follow(self, ranges, angle_min, inc, range_min, pose, t, dt):
        """지도 경로 따라가기. 경로가 없거나 움직이지 못하면 경로를 지우고 정지 명령 (다음 스텝에 다시 계획)."""
        cmd = self.mapret.step(ranges, angle_min, inc, range_min, pose, t, dt)
        if cmd is not None:
            return cmd
        self.fallback_reason = self.mapret.failed
        self.replans += 1
        if self.phase == 'GOTO' and self.target is not None:
            self.blacklist.append(self.target)       # 이 목표는 빼고 다시 고른다
            self.target = None
            self.next_target = t
        self.mapret.reset_follow()
        self.mapret.next_plan = t + self.mapret.mcfg.replan_period   # 지도가 더 쌓일 때까지 잠시 기다렸다가 다시 계획한다
        return DriveCommand(0.0, 0.0, 0.0, math.inf, True)

    def step(self, ranges, angle_min, angle_increment, range_min, pose, t, dt):
        self._watch_rotation(pose, dt)
        cmd = self._step(ranges, angle_min, angle_increment, range_min, pose, t, dt)
        self._rot_cmd = cmd.angular
        return cmd

    def _watch_rotation(self, pose, dt):
        """회전 명령에 비해 실제 회전(오도메트리 방향, IMU)이 거의 없으면 오도메트리를 의심한다.
        2026-10-27 실기(rec14, rec15): 큐브를 잡으며 앞이 들려 1 rad/s 회전 명령에도 10초 넘게 거의 돌지 않았다."""
        if pose is None:
            return
        # 탐색 중에는 approach_node가 twist_mux 우선순위로 제어를 가져가 이 노드의 명령이 무시될 때가 있어(실기 rec12에서 오판),
        # 이 노드가 실제로 제어하는 복귀 단계에서만 본다.
        if self._last_yaw is not None and self.phase == 'MAP_RETURN':
            w = self._rot_win
            w[0] += abs(self._rot_cmd) * dt
            w[1] += abs(_wrap(pose[2] - self._last_yaw))
            w[2] += dt
            if w[2] >= 1.5:
                if w[0] > 1.0 and w[1] < 0.3 * w[0]:
                    self.odom_suspect = True
                self._rot_win = [0.0, 0.0, 0.0]
        self._last_yaw = pose[2]

    def _step(self, ranges, angle_min, angle_increment, range_min, pose, t, dt):
        m = self.mcfg
        if self.phase in ('IDLE', 'DONE'):
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)

        if self.phase in ('GOTO', 'SEARCH', 'WAIT', 'LOOK'):
            if m.explore_time > 0.0 and t - self.t_start >= m.explore_time:
                self.start_return(pose)
            else:
                self.homefix.collect(ranges, angle_min, angle_increment, range_min, self._rel(pose))
                if self.goal is None:
                    gx, gy = self._pick_goal(ranges, angle_min, angle_increment, range_min)
                    self.goal = self._abs((gx, gy, 0.0))[:2]
                return self._explore(ranges, angle_min, angle_increment, range_min, pose, t, dt)

        # MAP_RETURN
        if self.mapret.path is None and t < self.mapret.next_plan:
            # 실패 뒤 잠시 기다리는 중에도 지도는 갱신한다
            self.mapret.update(ranges, angle_min, angle_increment, range_min, pose)
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        est = self.mapret.est or pose  # 오도메트리를 지도에 맞춰 보정한 자세. 도착도 이 자세로 판단한다
        est, locked = self._fix(ranges, angle_min, angle_increment, range_min, est, t)
        self.mapret.locked = est if locked else None   # 출발 스캔에 맞춘 자세가 지도 맞추기보다 정확하다
        if locked:
            self.mapret.est = est
        if self._arrived(math.hypot(self.home[0] - est[0], self.home[1] - est[1]), locked, t):
            self.phase = 'DONE'
            return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
        return self._follow(ranges, angle_min, angle_increment, range_min, pose, t, dt)

    def _explore(self, ranges, angle_min, inc, range_min, pose, t, dt):
        """GOTO → SEARCH → WAIT. 빈손이면 LOOK을 거쳐 GOTO로."""
        m, mr = self.mcfg, self.mapret
        if self.phase == 'LOOK':
            mr.update(ranges, angle_min, inc, range_min, pose)
            return self._look(ranges, angle_min, inc, range_min, pose, t)
        if self.phase == 'GOTO':
            if mr.est is None:
                mr.update(ranges, angle_min, inc, range_min, pose)       # 첫 스캔: 지도부터 만든다
                return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
            explored = False
            if self.target is not None and math.hypot(self.target[0] - mr.est[0], self.target[1] - mr.est[1]) < 0.25:
                # 목표에 닿았다: 다시 고르지 않게 빼고 바로 다음 목표를 고른다
                self.blacklist.append(self.target)
                self.target = None
                self.next_target = t
            if t >= self.next_target:
                self.next_target = t + mr.mcfg.replan_period
                target = mr.explore_target(mr.est, self.goal, self.blacklist, self.target)
                if target is None:
                    self.target = None
                    explored = True
                elif self.target is None or math.hypot(target[0] - self.target[0], target[1] - self.target[1]) > 0.2:
                    self.target = target
                    mr.goal, mr.unknown_free = target, False
                    mr.next_plan = -math.inf             # 바로 다시 계획한다 (진행 기록은 그대로)
            if self.target is not None:
                if mr.path is None and t < mr.next_plan:
                    mr.update(ranges, angle_min, inc, range_min, pose)
                    return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
                return self._follow(ranges, angle_min, inc, range_min, pose, t, dt)
            if not explored:
                # 막혀서 목표를 지운 직후: 다음 스텝에 다시 고른다
                mr.update(ranges, angle_min, inc, range_min, pose)
                return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
            # 갈 수 있는 곳을 다 봤다: 둘러본다
            self.phase = 'SEARCH'
            self.search_left = 2.0 * math.pi
            self.last_yaw = pose[2]
        mr.update(ranges, angle_min, inc, range_min, pose)
        if self.phase == 'SEARCH':
            self.search_left -= abs(_wrap(pose[2] - self.last_yaw))
            self.last_yaw = pose[2]
            if self.search_left > 0.0:
                return DriveCommand(0.0, m.search_speed, math.pi / 2, math.inf, True)
            self.phase = 'WAIT'
        return DriveCommand(0.0, 0.0, 0.0, math.inf, True)
