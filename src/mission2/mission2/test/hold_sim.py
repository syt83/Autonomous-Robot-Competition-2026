"""HOLD 탈출 뒤 동작 비교 시뮬레이션 창 (fsm.md 4절). 큐브를 잡은 직후부터 상대가 쫓아오는 상황을 돌린다.

노드(node.py on_timer)의 HOLD 경로를 그대로 쓴다: tracker → FSM → controller.override(탈락선·회피) → behaviors.
설정은 config/mission2.yaml 값이다. 같은 시드로 after_escape 세 가지(farthest_corner, home, roam)를 한 창에 나란히 보여 준다.

모델 (avoid_sim.py와 같다):
  - 운동학만 쓴다. 부딪히면 겹친 만큼 우리가 밀린다 (마찰 무시, 가장 나쁜 경우)
  - 오도메트리는 정확하다. 카메라 선 검출은 없고 탈락선은 LiDAR 벽 맞춤으로만 안다
  - 상대: 지름 0.36 m, 0.35 m/s (fsm.md 8절 "실제처럼 크고 빠르게"). 상대는 탈락선 0.1 m 안쪽까지만 온다
  - 탈락: 우리 축(중심)이 탈락선을 넘으면. "선 밟음"은 몸 가장자리(반지름 0.15 m)가 선에 닿은 시간
  - 빼앗김: 상대가 앞쪽(큐브 쪽 ±50도)에 3초 연속 붙어 있거나, camera 상대가 큐브를 보는 채로 상대 앞부분이
    큐브에서 GRAB_REACH_M 안에 GRAB_S 연속 있으면 (우리가 계속 돌면 앞쪽 접촉이 끊겨 첫째 조건만으로는 안 걸렸다)
  - 상대 행동: chase는 CHASE_SENSE_M 안에 우리가 보이면 최대 CHASE_MAX_S 쫓고, 그 뒤 CHASE_REST_S 동안
    중앙으로 가 큐브를 찾는다 (실제 상대도 놓치거나 다른 목표로 바꾼다고 가정). hunt는 끝까지 쫓는다 (가장 나쁜 경우).
    camera는 앞 카메라(시야 CAMERA_FOV_DEG, 거리 CAMERA_RANGE_M)에 우리 큐브가 보일 때만 큐브로 간다. 큐브는 집게 끝(축 앞
    CUBE_AHEAD)에 있고, 카메라에서 큐브까지의 직선이 우리 몸(반지름 BODY_OCCLUDER_M)을 지나면 가려져 안 보인다.
    놓치면 마지막 본 자리로 CAMERA_MEMORY_S 동안 가고, 그 밖에는 wander처럼 돌아다닌다 (상대가 우리를 작정하고 쫓는 것은
    큐브가 상대 카메라에 잡힐 때뿐이라는 팀 가정).
    wander는 우리를 보지 않고 경기장 안 아무 점으로 곧게 가기를 되풀이한다 (큐브를 구석에 두면 상대가 못 보므로 우연히 부딪히는 경우)

  python3 test/hold_sim.py                                # 모든 시나리오, 시드 0
  python3 test/hold_sim.py --scenario chase2 --runs 5 --speed 8
"""
import argparse
from dataclasses import dataclass, fields
import math
from pathlib import Path
import sys
from typing import List, Optional

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
import avoid_sim  # noqa: E402
from avoid_sim import AXLE_AHEAD_OF_LIDAR, ANGLE_INC, ANGLE_MIN, ARENA, INNER, raycast, scan_to_points  # noqa: E402
from mission2.behaviors import BehaviorConfig, Behaviors  # noqa: E402
from mission2.controller import Mission2Config, Mission2Controller, Mission2Input, sector_clearances  # noqa: E402
from mission2.field import FieldConfig, estimate_field  # noqa: E402
from mission2.fsm import FsmConfig, FsmInput, HoldPhase, Mission2Fsm, State  # noqa: E402
from mission2.tracker import OpponentTracker, TrackerConfig, avoid_flags  # noqa: E402

OPPONENT_RADIUS = 0.18
OPPONENT_SPEED = 0.35
OPPONENT_LINE_MARGIN = 0.1     # 상대 중심이 탈락선에서 이만큼 안쪽까지만 온다
OUR_RADIUS = 0.15
CUBE_AHEAD = 0.131             # 축에서 집게 끝까지
DT = 0.05
SCAN_EVERY = 2                 # 10 Hz 스캔
CAMERA_FOV_DEG = 70.0          # 상대 카메라 가로 시야 (가정. 대회장에서 확인)
CAMERA_RANGE_M = 2.0           # 상대가 큐브를 알아보는 거리 (가정)
CAMERA_MEMORY_S = 2.0          # 큐브를 놓친 뒤 마지막 본 자리로 가는 시간
CAMERA_AHEAD_M = 0.15          # 상대 카메라는 몸 앞쪽
BODY_OCCLUDER_M = 0.10         # 우리 몸통(바퀴 간격 0.16 m, 폭 약 0.18 m). 큐브(축 앞 0.131 m)는 그 바로 앞
CHASE_SENSE_M = 1.5
CHASE_MAX_S = 10.0
CHASE_REST_S = 6.0
STEAL_S = 3.0
GRAB_REACH_M = 0.12
GRAB_S = 1.5
STEAL_HALF_ANGLE = math.radians(50.0)
START_XY = (0.6, 0.6)          # 출발 칸 중심 (오도메트리 원점)
START_YAW = math.radians(45.0)
OPPONENT_HOMES = ((3.0, 0.6), (0.6, 3.0), (3.0, 3.0))
MODES = ('farthest_corner', 'home', 'roam')
# 시나리오: 상대마다 chase(보이면 쫓다가 쉼), hunt(끝까지 쫓음), sit(자기 구석에 섬), camp(우리 출발 구석 앞에 섬)
SCENARIOS = {
    'chase1': ('chase', 'sit', 'sit'),
    'chase2': ('chase', 'chase', 'sit'),
    'chase3': ('chase', 'chase', 'chase'),
    'camp_home': ('chase', 'camp', 'sit'),
    'hunt1': ('hunt', 'sit', 'sit'),
    'wander1': ('wander', 'sit', 'sit'),
    'wander2': ('wander', 'wander', 'sit'),
    'wander3': ('wander', 'wander', 'wander'),
    'camera1': ('camera', 'sit', 'sit'),
    'camera2': ('camera', 'camera', 'sit'),
    'camera3': ('camera', 'camera', 'camera'),
}


def load_configs(overrides=()):
    """config/mission2.yaml 값. overrides는 'fsm_escape_trigger_m=0.5' 같은 덮어쓸 값들."""
    params = yaml.safe_load((HERE.parent / 'config' / 'mission2.yaml').read_text(encoding='utf-8'))
    params = params['mission2_node']['ros__parameters']
    for item in overrides:
        key, value = item.split('=', 1)
        if key not in params:
            raise SystemExit(f'unknown parameter {key}')
        params[key] = yaml.safe_load(value)

    def build(config_type, prefix):
        names = {f.name for f in fields(config_type)}
        return config_type(**{k[len(prefix):]: v for k, v in params.items()
                              if k.startswith(prefix) and k[len(prefix):] in names})

    return (build(Mission2Config, ''), build(FsmConfig, 'fsm_'), build(BehaviorConfig, 'behavior_'),
            build(TrackerConfig, 'tracker_'))


def to_odom_pose(x, y, yaw):
    dx, dy = x - START_XY[0], y - START_XY[1]
    c, s = math.cos(START_YAW), math.sin(START_YAW)
    return (c * dx + s * dy, -s * dx + c * dy, yaw - START_YAW)


def to_world(p):
    c, s = math.cos(START_YAW), math.sin(START_YAW)
    return (START_XY[0] + c * p[0] - s * p[1], START_XY[1] + s * p[0] + c * p[1])


def line_distance(x, y) -> float:
    return min(x - INNER[0], INNER[1] - x, y - INNER[0], INNER[1] - y)


@dataclass
class Result:
    mode: str
    scenario: str
    seed: int
    time_s: float = 0.0
    outcome: str = 'held'          # held | eliminated | stolen
    min_line_m: float = math.inf   # 우리 축에서 탈락선까지 최소
    on_line_s: float = 0.0         # 몸이 선에 닿은 시간
    contact_s: float = 0.0
    escapes: int = 0
    parked_s: float = 0.0
    corners: str = ''              # 들른 대기 자리 순서
    bumps: int = 0
    closest_m: float = math.inf
    seen_s: float = 0.0            # camera 상대 중 하나라도 큐브를 본 시간


class Episode:
    def __init__(self, mode, scenario, seed, configs, opponent_speed=OPPONENT_SPEED, start='center'):
        self.opponent_speed = opponent_speed
        ctrl_cfg, fsm_cfg, beh_cfg, trk_cfg = configs
        self.rng = np.random.default_rng(seed)
        self.controller = Mission2Controller(ctrl_cfg)
        self.fsm = Mission2Fsm(FsmConfig(**{**fsm_cfg.__dict__, 'after_escape': mode}))
        self.behaviors = Behaviors(self.controller, beh_cfg)
        self.tracker = OpponentTracker(trk_cfg)
        self.field_cfg = FieldConfig()
        self.policies = SCENARIOS[scenario]
        self.result = Result(mode, scenario, seed)
        # 중앙 큐브를 막 잡은 자리 (출발 방향 그대로)
        self.x = 1.8 - CUBE_AHEAD * math.cos(START_YAW)
        self.y = 1.8 - CUBE_AHEAD * math.sin(START_YAW)
        self.yaw = START_YAW
        if start == 'park':        # 이미 출발 칸 옆 대기 자리에서 구석을 보고 있음
            (sx, sy), face = beh_cfg.park_spots()[0]
            self.x, self.y = to_world((sx, sy))
            self.yaw = face + START_YAW
        # 상대도 중앙으로 오던 중: 중앙에서 자기 출발 칸 쪽으로 0.9~1.1 m
        self.opponents: List[np.ndarray] = []
        for home in OPPONENT_HOMES:
            d = np.array(home) - 1.8
            self.opponents.append(1.8 + d / np.linalg.norm(d) * self.rng.uniform(0.9, 1.4)
                                  + self.rng.normal(0.0, 0.05, 2))
        self.history = []          # 상대가 볼 우리 위치 (반응 지연)
        self.chase_t = [0.0] * 3   # 상대별 이번 추격 시간
        self.rest_until = [-1.0] * 3
        self.wander = [None] * 3   # 쉬는 동안 갈 중앙 근처 점
        # 상대가 보는 방향 (움직인 방향). 처음에는 중앙으로 오던 중이다
        self.opp_heading = [math.atan2(1.8 - o[1], 1.8 - o[0]) for o in self.opponents]
        self.cube_seen_at = [-math.inf] * 3
        self.cube_seen_xy = [None] * 3
        self.sees_cube = [False] * 3
        self.grab_t = [0.0] * 3
        self.t = 0.0
        self.done = False
        self.estimate = None
        self.clearances = None
        self.command = None
        self.front_contact = 0.0
        self.fsm.start(0.0)
        self.fsm.step(FsmInput(now_s=0.0, pose_xy=to_odom_pose(self.x, self.y, self.yaw)[:2], gripper='HOLDING'))
        self.behaviors.reset_park()
        self._last_phase = self.fsm.hold_phase
        self.result.corners = '0'
        self.closest = math.inf    # 상대 중심까지 가장 가까웠던 거리
        self.bumps = 0             # 부딪힌 횟수
        self._touching = False

    def step(self):
        if self.done:
            return
        r = self.result
        pose = to_odom_pose(self.x, self.y, self.yaw)
        if int(round(self.t / DT)) % SCAN_EVERY == 0:
            lx = self.x - AXLE_AHEAD_OF_LIDAR * math.cos(self.yaw)
            ly = self.y - AXLE_AHEAD_OF_LIDAR * math.sin(self.yaw)
            avoid_sim.OPPONENT_RADIUS = OPPONENT_RADIUS
            ranges = raycast(lx, ly, self.yaw, [tuple(o) for o in self.opponents], self.rng)
            self.clearances = sector_clearances(ranges, ANGLE_MIN, ANGLE_INC, 0.12, 8.0, 0.0, 1.0, 0.12)
            self.estimate = estimate_field(scan_to_points(ranges), self.field_cfg)
            ahead = self.field_cfg.axle_ahead_of_lidar_m
            centres = []
            for cx, cy in self.estimate.threat_centers:
                fx, fy = cx - ahead, cy
                centres.append((pose[0] + fx * math.cos(pose[2]) - fy * math.sin(pose[2]),
                                pose[1] + fx * math.sin(pose[2]) + fy * math.cos(pose[2])))
            self.tracker.update(self.t, centres)
        est = self.estimate
        obs = Mission2Input(
            now_s=self.t, enabled=True, scan_age_s=0.05, clearances_m=self.clearances,
            boundary_valid=est.valid, boundary_age_s=0.05,
            boundary_distance_m=est.boundary_distance_m, boundary_bearing_rad=est.boundary_bearing_rad,
            boundary_all_round=est.valid, boundary_lines=est.boundary_lines,
            cube_age_s=math.inf, possession=True, pose_xy_m=pose[:2], pose_yaw_rad=pose[2],
            threats=est.threats, avoid_suppressed=self.fsm.hold_phase is HoldPhase.ESCAPE,
        )
        opponents = self.tracker.confirmed(self.t)
        cc = self.controller.cfg
        if cc.avoid_approaching_only:   # node._approaching_threats와 같다
            ahead = self.field_cfg.axle_ahead_of_lidar_m
            centres = [(pose[0] + (x - ahead) * math.cos(pose[2]) - y * math.sin(pose[2]),
                        pose[1] + (x - ahead) * math.sin(pose[2]) + y * math.cos(pose[2]))
                       for x, y in est.threat_centers]
            flags = avoid_flags(centres, opponents, pose[:2], cc.avoid_closing_mps, cc.avoid_match_m)
            obs.avoid_threats = tuple(t for t, keep in zip(est.threats, flags) if keep)
        park_available = True
        if self.fsm.hold_phase is HoldPhase.ESCAPE:
            park_available = self.behaviors.choose_park(pose, opponents, self.fsm.cfg.after_escape)
        self.fsm.step(FsmInput(now_s=self.t, pose_xy=pose[:2], gripper='HOLDING',
                               threats_xy=tuple(o.xy for o in opponents), opponents=opponents,
                               at_park=self.behaviors.at_park, park_available=park_available))
        phase = self.fsm.hold_phase
        if phase is not self._last_phase:
            if phase is HoldPhase.ESCAPE:
                r.escapes += 1
            if phase is HoldPhase.RETURN and self._last_phase is HoldPhase.ESCAPE:
                r.corners += f'>{self.behaviors.park_index}'
            self._last_phase = phase
        command = self.controller.override(obs)
        if command is None:
            if phase is HoldPhase.ESCAPE:
                command = self.behaviors.escape(obs, pose, opponents)
            elif phase is HoldPhase.PARK:
                command = self.behaviors.park(obs, pose, opponents)
            else:
                command = self.behaviors.return_to_park(obs, pose, opponents)
        self.command = command
        r.parked_s += DT * (command.phase == 'PARK_WAIT')

        self.yaw += command.angular_rps * DT
        self.x += command.linear_mps * math.cos(self.yaw) * DT
        self.y += command.linear_mps * math.sin(self.yaw) * DT
        self._move_opponents()
        touching = front = False
        for o in self.opponents:
            delta = np.array((self.x, self.y)) - o
            norm = float(np.hypot(*delta))
            overlap = OUR_RADIUS + OPPONENT_RADIUS - norm
            if overlap > 0.0 and norm > 1e-6:
                self.x += float(delta[0]) / norm * overlap
                self.y += float(delta[1]) / norm * overlap
                touching = True
                rel = math.atan2(-delta[1], -delta[0]) - self.yaw
                front |= abs(math.atan2(math.sin(rel), math.cos(rel))) < STEAL_HALF_ANGLE
        self.x = min(max(self.x, OUR_RADIUS), ARENA - OUR_RADIUS)
        self.y = min(max(self.y, OUR_RADIUS), ARENA - OUR_RADIUS)
        r.contact_s += DT * touching
        r.seen_s += DT * any(self.sees_cube)
        cube = np.array((self.x + CUBE_AHEAD * math.cos(self.yaw), self.y + CUBE_AHEAD * math.sin(self.yaw)))
        grabbed = False
        for i, o in enumerate(self.opponents):
            nose = o + OPPONENT_RADIUS * np.array((math.cos(self.opp_heading[i]), math.sin(self.opp_heading[i])))
            near = self.sees_cube[i] and float(np.hypot(*(nose - cube))) < GRAB_REACH_M
            self.grab_t[i] = self.grab_t[i] + DT if near else 0.0
            grabbed |= self.grab_t[i] >= GRAB_S
        self.bumps += touching and not self._touching
        self._touching = touching
        self.closest = min(self.closest, min(float(np.hypot(self.x - o[0], self.y - o[1])) for o in self.opponents))
        self.front_contact = self.front_contact + DT if front else 0.0
        line = line_distance(self.x, self.y)
        r.min_line_m = min(r.min_line_m, line)
        r.on_line_s += DT * (line < OUR_RADIUS)
        self.t += DT
        r.time_s = self.t
        r.bumps, r.closest_m = self.bumps, self.closest
        if line < 0.0:
            r.outcome, self.done = 'eliminated', True
        elif self.front_contact >= STEAL_S or grabbed:
            r.outcome, self.done = 'stolen', True

    def _move_opponents(self):
        self.history.append((self.x, self.y))
        seen = self.history[max(0, len(self.history) - 1 - int(0.3 / DT))]   # 0.3초 반응 지연
        lo, hi = INNER[0] + OPPONENT_LINE_MARGIN, INNER[1] - OPPONENT_LINE_MARGIN
        cube = np.array((self.x + CUBE_AHEAD * math.cos(self.yaw), self.y + CUBE_AHEAD * math.sin(self.yaw)))
        for i, policy in enumerate(self.policies):
            resting = self.t < self.rest_until[i]
            if policy == 'camera':
                self.sees_cube[i] = self._camera_sees(i, cube)
                if self.sees_cube[i]:
                    self.cube_seen_at[i], self.cube_seen_xy[i] = self.t, cube.copy()
            sees = float(np.hypot(*(np.array(seen) - self.opponents[i]))) <= CHASE_SENSE_M
            if policy == 'chase' and not resting and sees:
                self.chase_t[i] += DT
                if self.chase_t[i] >= CHASE_MAX_S:
                    self.chase_t[i], self.rest_until[i] = 0.0, self.t + CHASE_REST_S
                    self.wander[i] = 1.8 + self.rng.normal(0.0, 0.3, 2)
            if policy == 'camera' and self.t - self.cube_seen_at[i] <= CAMERA_MEMORY_S:
                target = self.cube_seen_xy[i]
            elif policy in ('wander', 'camera'):
                if self.wander[i] is None or float(np.hypot(*(self.wander[i] - self.opponents[i]))) < 0.05:
                    self.wander[i] = self.rng.uniform(lo, hi, 2)
                target = self.wander[i]
            elif policy == 'hunt' or (policy == 'chase' and not resting and sees):
                target = np.array(seen)
            elif policy == 'chase':
                if self.wander[i] is None or (not resting and not sees and self.rng.random() < DT / 3.0):
                    self.wander[i] = 1.8 + self.rng.normal(0.0, 0.3, 2)
                target = self.wander[i]
            elif policy == 'camp':
                target = np.array((1.25, 1.25))       # 우리 출발 구석 대기 자리 앞
            else:
                home = np.array(OPPONENT_HOMES[i])
                target = 1.8 + (home - 1.8) * (0.95 / 1.2)   # 자기 구석 대기 자리 쯤
            delta = target - self.opponents[i]
            norm = float(np.hypot(*delta))
            step = min(self.opponent_speed * DT, norm)
            if norm > 1e-6:
                self.opponents[i] = np.clip(self.opponents[i] + delta / norm * step, lo, hi)
                if step > 1e-4:
                    self.opp_heading[i] = math.atan2(delta[1], delta[0])
        for i in range(len(self.opponents)):           # 상대끼리는 겹치지 않는다
            for j in range(i + 1, len(self.opponents)):
                delta = self.opponents[i] - self.opponents[j]
                norm = float(np.hypot(*delta))
                overlap = 2 * OPPONENT_RADIUS - norm
                if overlap > 0.0 and norm > 1e-6:
                    push = delta / norm * overlap / 2.0
                    self.opponents[i] = np.clip(self.opponents[i] + push, lo, hi)
                    self.opponents[j] = np.clip(self.opponents[j] - push, lo, hi)


    def _camera_sees(self, i, cube) -> bool:
        """상대 i의 앞 카메라에 우리 큐브가 보이는지 (시야각, 거리, 우리 몸에 가림)."""
        h = self.opp_heading[i]
        cam = self.opponents[i] + CAMERA_AHEAD_M * np.array((math.cos(h), math.sin(h)))
        d = cube - cam
        dist = float(np.hypot(*d))
        if dist > CAMERA_RANGE_M or dist < 1e-6:
            return False
        off = math.atan2(d[1], d[0]) - h
        if abs(math.atan2(math.sin(off), math.cos(off))) > math.radians(CAMERA_FOV_DEG) / 2.0:
            return False
        # 카메라 → 큐브 직선이 우리 몸통을 지나면 가려진다
        body = np.array((self.x, self.y))
        t = max(0.0, min(1.0, float(np.dot(body - cam, d)) / (dist * dist)))
        return float(np.hypot(*(cam + d * t - body))) > BODY_OCCLUDER_M


def make_window(speed):
    import cv2

    scale, margin, header = 125, 14, 92
    panel = int(ARENA * scale) + 2 * margin
    frame_ms = max(1, int(DT * 1000 / speed))

    def draw_panel(ep: Episode):
        img = np.full((panel + header, panel, 3), 150, np.uint8)

        def pix(px, py):
            return int(margin + px * scale), int(header + panel - margin - py * scale)

        cv2.rectangle(img, pix(0, ARENA), pix(ARENA, 0), (60, 60, 60), 3)
        cv2.rectangle(img, pix(INNER[0], INNER[1]), pix(INNER[1], INNER[0]), (0, 220, 255), 2)
        for i, (spot, _) in enumerate(ep.behaviors._spots):
            wx, wy = to_world(spot)
            chosen = i == ep.behaviors.park_index
            cv2.rectangle(img, pix(wx - 0.05, wy + 0.05), pix(wx + 0.05, wy - 0.05),
                          (0, 140, 0) if chosen else (90, 90, 90), -1 if chosen else 1)
        for i, (o, policy) in enumerate(zip(ep.opponents, ep.policies)):
            if policy == 'camera':
                h, half = ep.opp_heading[i], math.radians(CAMERA_FOV_DEG) / 2.0
                fan = [pix(*o)] + [pix(o[0] + CAMERA_RANGE_M * math.cos(h + a), o[1] + CAMERA_RANGE_M * math.sin(h + a))
                                   for a in np.linspace(-half, half, 9)]
                cv2.polylines(img, [np.array(fan, np.int32)], True,
                              (0, 0, 255) if ep.sees_cube[i] else (120, 120, 120), 1)
            cv2.circle(img, pix(*o), int(OPPONENT_RADIUS * scale), (40, 40, 200), -1 if ep.sees_cube[i] else 2)
            cv2.putText(img, policy[0], pix(o[0] - 0.04, o[1] - 0.05), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (40, 40, 200), 1)
        for o in ep.tracker.confirmed(ep.t):
            wx, wy = to_world(o.xy)
            fx, fy = to_world(o.predict(1.0))
            cv2.arrowedLine(img, pix(wx, wy), pix(fx, fy), (0, 200, 255), 1)
        r = ep.result
        color = {'eliminated': (0, 0, 255), 'stolen': (160, 0, 160)}.get(r.outcome, (220, 90, 20))
        cv2.circle(img, pix(ep.x, ep.y), int(OUR_RADIUS * scale), color, 2)
        cx, cy = ep.x + CUBE_AHEAD * math.cos(ep.yaw), ep.y + CUBE_AHEAD * math.sin(ep.yaw)
        cv2.circle(img, pix(cx, cy), 4, (0, 0, 220), -1)
        phase = ep.fsm.hold_phase.value if ep.fsm.hold_phase else ep.fsm.state.value
        text = (f'{r.mode}  t={ep.t:5.1f}s  {r.outcome.upper() if ep.done else phase}',
                f'cmd {ep.command.phase if ep.command else "-"}',
                f'line min {r.min_line_m:.2f} m  on-line {r.on_line_s:.1f}s',
                f'contact {r.contact_s:.1f}s  escapes {r.escapes}  corners {r.corners}')
        for i, line in enumerate(text):
            cv2.putText(img, line, (8, 20 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 1)
        return img

    def draw(episodes, title):
        img = np.hstack([draw_panel(ep) for ep in episodes])
        cv2.putText(img, title, (8, img.shape[0] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        cv2.imshow('mission2 HOLD sim', img)
        return cv2.waitKey(frame_ms) & 0xFF not in (ord('q'), 27)

    return draw


def run(scenario, seed, seconds, configs, draw=None, opponent_speed=OPPONENT_SPEED, start='center'):
    episodes = [Episode(mode, scenario, seed, configs, opponent_speed, start) for mode in MODES]
    t = 0.0
    while t < seconds and not all(ep.done for ep in episodes):
        for ep in episodes:
            ep.step()
        t += DT
        if draw is not None and int(round(t / DT)) % 2 == 0:
            if not draw(episodes, f'{scenario} seed {seed}  opponents {opponent_speed:.2f} m/s  (q: skip)'):
                break
    return [ep.result for ep in episodes]


def main():
    global CAMERA_FOV_DEG, CAMERA_RANGE_M
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scenario', choices=tuple(SCENARIOS), default=None)
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--seconds', type=float, default=120.0)
    parser.add_argument('--speed', type=float, default=6.0, help='화면 재생 배속')
    parser.add_argument('--set', action='append', default=[], metavar='KEY=VALUE',
                        help='mission2.yaml 값 덮어쓰기 (예: --set fsm_escape_trigger_m=0.5)')
    parser.add_argument('--camera-fov', type=float, default=CAMERA_FOV_DEG, help='camera 상대 시야각 (도)')
    parser.add_argument('--camera-range', type=float, default=CAMERA_RANGE_M, help='camera 상대 인식 거리 (m)')
    parser.add_argument('--start', choices=('center', 'park'), default='center',
                        help='center: 중앙에서 막 잡음, park: 이미 대기 자리에 있음')
    parser.add_argument('--opponent-speed', type=float, default=OPPONENT_SPEED, help='상대 속도 m/s')
    args = parser.parse_args()
    configs = load_configs(args.set)
    CAMERA_FOV_DEG, CAMERA_RANGE_M = args.camera_fov, args.camera_range
    draw = make_window(args.speed)
    rows = []
    for scenario in ((args.scenario,) if args.scenario else tuple(SCENARIOS)):
        for run_i in range(args.runs):
            for r in run(scenario, args.seed + run_i, args.seconds, configs, draw, args.opponent_speed, args.start):
                rows.append(r)
                print(f'{r.scenario:10s} seed {r.seed:2d} {r.mode:16s} {r.outcome:10s} {r.time_s:6.1f}s  '
                      f'line min {r.min_line_m:5.2f}  on-line {r.on_line_s:5.1f}s  contact {r.contact_s:5.1f}s  '
                      f'escapes {r.escapes:2d}  parked {r.parked_s:5.1f}s  seen {r.seen_s:5.1f}s  bumps {r.bumps:2d}  closest {r.closest_m:4.2f}  corners {r.corners}', flush=True)
    print('\n요약 (모드별): 끝까지 지킴 / 탈락 / 빼앗김, 평균 버틴 시간, 선 밟은 시간 합, 축-선 최소 거리')
    for mode in MODES:
        rs = [r for r in rows if r.mode == mode]
        print(f'  {mode:16s} {sum(r.outcome == "held" for r in rs)}/{sum(r.outcome == "eliminated" for r in rs)}'
              f'/{sum(r.outcome == "stolen" for r in rs)}  평균 {np.mean([r.time_s for r in rs]):5.1f}s  '
              f'선 밟음 {sum(r.on_line_s for r in rs):5.1f}s  최소 {min(r.min_line_m for r in rs):.2f} m')


if __name__ == '__main__':
    main()
