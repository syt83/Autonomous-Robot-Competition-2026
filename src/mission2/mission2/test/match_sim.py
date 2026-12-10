"""임무 2 경기 전체 시뮬레이션 창. 출발부터 경기 끝까지 노드(node.py on_timer)의 흐름을 그대로 돈다.

hold_sim.py는 큐브를 든 뒤(HOLD)만 본다. 이 시뮬레이션은 우리가 큐브를 못 잡았거나 빼앗긴 뒤
ROAM → SCAN → APPROACH로 되찾으러 가는 것까지 본다.

우리 로봇 (node.py와 같은 순서): FSM → 출발 돌진 → 안전 규칙(override, AVOID는 다가오는 상대만) → 상태별 동작.
  큐브 접근은 실제 cube_perception Approach, 설정은 config/mission2.yaml과 mission2_approach.yaml이다.
  우리 카메라: D435i 컬러(fx 608.6, 가로 640 px → 시야 약 55°), 렌즈는 축 앞 0.095 m, 렌즈 앞 0.12 m부터 바닥이 보인다.
  큐브 위치는 렌즈 기준으로 넘긴다(camera.yaml lens_x_mm: 0과 같게). 다른 로봇 몸에 가리면 안 보인다.
  그리퍼: 닫는 데 CLOSE_S. 닫을 때 큐브 중심이 집게 안(축 앞 GRIP_X, 옆 ±GRIP_Y)이면 잡는다.
  상대가 든 큐브도 집게 안이면 가져온다. 아니면 빈손(node: approach.missed, FSM capture_failed).
  --our-grab code는 이것만(지금 코드: 서행을 마쳐야 닫는다). contact는 상대와 같은 규칙도 더한다: APPROACH 중
  (렌즈 앞 0.12 m는 사각이라 카메라 대신) 집게 끝이 큐브에서 hold_sim GRAB_REACH_M 안에 GRAB_S 있으면 가져온다 ("닿으면 닫는 코드"가 있다면).
상대: 출발 칸에서 중앙으로 간다. 앞 카메라(hold_sim CAMERA_*)에 큐브가 보이면 쫓고, 앞부분이 큐브에 닿으면 집는다.
  우리 큐브를 빼앗는 규칙은 hold_sim과 같다. 큐브를 든 상대는 --holder corner(자기 구석 쪽 빈 곳에 큐브를 바깥쪽으로
  두고 섬) 또는 wander(든 채 돌아다님). 상대끼리도 같은 규칙으로 빼앗는다.
모델 한계: 운동학만, 부딪히면 우리가 다 밀린다(가장 나쁜 경우). 카메라 검출은 시야·거리·가림만 보고 잡음이 없다.

  python3 test/match_sim.py                              # race, lost1, lost3 각 시드 0
  python3 test/match_sim.py --scenario lost1 --runs 5 --speed 20 --holder wander
"""
import argparse
from dataclasses import dataclass, field, fields
import math
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1] / 'cube_perception'))
import avoid_sim  # noqa: E402
import hold_sim as H  # noqa: E402
from avoid_sim import AXLE_AHEAD_OF_LIDAR, ANGLE_INC, ANGLE_MIN, ARENA, INNER, raycast, scan_to_points  # noqa: E402
from cube_perception.approach import Approach, ApproachConfig  # noqa: E402
from mission2.behaviors import Behaviors  # noqa: E402
from mission2.controller import Mission2Controller, Mission2Input, sector_clearances  # noqa: E402
from mission2.field import FieldConfig, estimate_field  # noqa: E402
from mission2.fsm import FsmInput, HoldPhase, Mission2Fsm, State, relative_to, to_odom  # noqa: E402
from mission2.tracker import OpponentTracker, avoid_flags  # noqa: E402

DT = H.DT
MATCH_S = 300.0
# 2026-11-04 실기 기록 5개(~/bags/mission2/rec_20261104_*)에서 잰 값. 괄호는 예전 가정
OUR_CAM_FOV_DEG = 64.0       # 1~2 m 큐브 방위각 최대 ±32° (55.5)
OUR_CAM_RANGE_M = 2.5        # 2 m 넘는 큐브도 21번 확정, 최대 3.78 m (2.0)
OUR_MAX_TURN_RPS = 1.86      # 명령 2.84 rad/s에도 오도메트리 회전 속도 상위 1%가 1.86 rad/s (제한 없음)
REOPEN_S = 2.5               # 빈손으로 닫힌 뒤 다시 열리기까지 2.42 + 2.51초의 열기 부분 (0)
# LiDAR 가까운 잡음 (없음): 벽이 모두 0.35 m 밖일 때 스캔의 16%에 0.12~0.20 m 점이 한 방향에 몰려 나온다
# (스캔 전체 평균 3점, 나온 스캔에서는 약 19점). 그 스캔에서 한 방향에 SELF_CLUTTER_BEAMS개 빔을 그 거리로 바꾼다
SELF_CLUTTER_P = 0.16
SELF_CLUTTER_BEAMS = (5, 25)
SELF_CLUTTER_RANGE = (0.12, 0.20)
LENS_AHEAD = 0.095
LENS_MIN_X = 0.12
CLOSE_S = 1.95               # 닫기 시작 → HOLDING 1.76~2.07초, 중앙값 1.95 (0.8)
GRIP_X = (0.03, 0.14)
GRIP_Y = 0.02
OPP_TAKE_M = 0.06            # 상대 앞부분이 빈 큐브에서 이 안이면 집는다
# 상대 강도 (실제 상대를 보기 전 가정): 빈 큐브 앞에 OPP_GRAB_S 머물러야 집고,
# 큐브를 든 로봇(우리 포함)은 다른 로봇과 새로 부딪힐 때 다가온 속도(m/s) × DROP_GAIN 확률로 그 자리에 떨어뜨린다.
# 예전 모델(legacy)은 OPP_GRAB_S 0(닿으면 집음), DROP_GAIN 0(절대 안 떨어뜨림)이다
PROFILES = {
    'weak': dict(speed=0.20, OPP_GRAB_S=2.0, DROP_GAIN=3.0),
    'normal': dict(speed=0.25, OPP_GRAB_S=1.0, DROP_GAIN=1.5),
    'strong': dict(speed=0.35, OPP_GRAB_S=0.3, DROP_GAIN=0.5),
    'legacy': dict(speed=0.35, OPP_GRAB_S=0.0, DROP_GAIN=0.0),
}
OPP_GRAB_S = 0.0
DROP_GAIN = 0.0
# 수정 하나씩 끄기 실험용 (기본은 node.py와 같다)
PASS_LAUNCHING = True        # FSM에 출발 돌진 중임을 알림 (돌진 중 본 큐브를 기준으로 쓰지 않음)
RUSH_FAR_ONLY = True         # APPROACH에서 큐브가 engage_m 밖일 때만 곧게 감
HOLDER_CUBE_AHEAD = H.OPPONENT_RADIUS - 0.03   # 상대가 든 큐브: 상대 몸 앞 집게 안
SCENARIOS = {
    'race': ('camera', 'camera', 'camera'),
    'lost1': ('holder', 'sit', 'sit'),
    'lost3': ('holder', 'camera', 'camera'),
}


APPROACH_OVERRIDES = {}       # --approach로 덮어쓸 값 (mission2_approach.yaml 위에)


def self_filter_m():
    params = yaml.safe_load((HERE.parent / 'config' / 'mission2.yaml').read_text(encoding='utf-8'))
    return float(params['mission2_node']['ros__parameters']['self_filter_range_m'])


SELF_FILTER_M = None   # main()·Match에서 config 값으로 채운다 (실험에서 덮어쓸 수 있다)


def configs_field():
    """config/mission2.yaml의 field_* 값 (node와 같다)."""
    params = yaml.safe_load((HERE.parent / 'config' / 'mission2.yaml').read_text(encoding='utf-8'))
    params = params['mission2_node']['ros__parameters']
    names = {f.name for f in fields(FieldConfig)}
    return FieldConfig(**{k[6:]: v for k, v in params.items() if k.startswith('field_') and k[6:] in names})


def load_approach_config():
    base = yaml.safe_load((HERE.parents[1] / 'cube_perception' / 'config' / 'approach.yaml').read_text(encoding='utf-8'))
    base = base['approach_node']['ros__parameters']
    over = yaml.safe_load((HERE.parent / 'config' / 'mission2_approach.yaml').read_text(encoding='utf-8'))
    over = over['mission2_node']['approach_overrides']
    values = {f.name: base.get(f.name, getattr(ApproachConfig(), f.name)) for f in fields(ApproachConfig)}
    values.update(over)
    values.update(APPROACH_OVERRIDES)
    return ApproachConfig(**values)


@dataclass
class MatchResult:
    scenario: str
    seed: int
    holder: str
    end_holder: str = 'none'        # 경기 끝에 큐브를 가진 쪽: us, opp0~2, none
    eliminated_at: float = -1.0
    our_hold_s: float = 0.0
    first_capture_s: float = -1.0
    captures: int = 0
    empty_grasps: int = 0
    stolen: int = 0
    drops: int = 0                  # 부딪혀 떨어진 횟수 (누가 들고 있었든)
    states: dict = field(default_factory=dict)


class Match:
    def __init__(self, scenario, seed, configs, opponent_speed, holder_policy, our_grab='code',
                 ready_turn_deg=0.0, anchor=False):
        # ready 뒤 로봇을 손으로 돌려 놓은 각도. 오도메트리 기준(ready 때 정면)이 출발 정면과 이만큼 어긋난다
        # (2026-11-04 대회 임무 2: 169.4°). anchor면 node.py처럼 출발 신호 때 자세를 기준으로 다시 잡는다
        self.ready_turn = math.radians(ready_turn_deg)
        self.anchor = None
        self.our_grab = our_grab
        self.our_grab_t = 0.0
        ctrl_cfg, fsm_cfg, beh_cfg, trk_cfg = configs
        self.rng = np.random.default_rng(seed)
        self.controller = Mission2Controller(ctrl_cfg)
        self.fsm = Mission2Fsm(fsm_cfg)
        self.behaviors = Behaviors(self.controller, beh_cfg)
        self.tracker = OpponentTracker(trk_cfg)
        self.approach = Approach(load_approach_config())
        self.field_cfg = configs_field()
        global SELF_FILTER_M
        if SELF_FILTER_M is None:
            SELF_FILTER_M = self_filter_m()
        self.result = MatchResult(scenario, seed, holder_policy)
        self.opponent_speed = opponent_speed
        self.holder_policy = holder_policy
        self.x, self.y, self.yaw = H.START_XY[0], H.START_XY[1], H.START_YAW
        self.opponents = [np.array(h, dtype=float) + self.rng.normal(0.0, 0.02, 2) for h in H.OPPONENT_HOMES]
        self.opp_heading = [math.atan2(1.8 - o[1], 1.8 - o[0]) for o in self.opponents]
        self.policies = list(SCENARIOS[scenario])
        lo, hi = INNER[0] + H.OPPONENT_LINE_MARGIN, INNER[1] - H.OPPONENT_LINE_MARGIN
        self.target = [self.rng.uniform(lo, hi, 2) for _ in range(3)]   # 큐브를 못 볼 때 돌아다닐 점
        self.target_at = [0.0] * 3
        self.cube_seen_at = [0.0] * 3
        self.cube_seen_xy = [np.array((1.8, 1.8)) for _ in range(3)]
        self.sees = [False] * 3
        self.grab_t = [0.0] * 3
        self.free_grab_t = [0.0] * 3
        self._touching_pairs = set()
        self._prev_pos = None
        self.front_contact = 0.0
        self.cube = np.array((1.8, 1.8)) + self.rng.normal(0.0, 0.01, 2)
        self.owner = None              # None(바닥), 'us', 0~2
        if 'holder' in self.policies:
            k = self.policies.index('holder')
            self.owner = k
            self.opponents[k] = self.cube - HOLDER_CUBE_AHEAD * np.array(
                (math.cos(self.opp_heading[k]), math.sin(self.opp_heading[k])))
            self.policies[k] = 'camera'
        self.t = 0.0
        self.done = False
        self.gripper = 'OPEN'
        self.closing_until = None
        self.reopen_until = -1.0
        self.capture_failed = False
        self.last_cube_xy = None
        self.last_cube_at = None
        self.estimate = None
        self.clearances = None
        self.points = []
        self.command = None
        self.our_sees = False
        self.fsm.start(0.0)
        self.controller.start_match(0.0)
        self.approach.start()
        self.behaviors.start_launch(0.0)
        if anchor:
            self.anchor = self.raw_pose()

    # --- 좌표 ---

    def raw_pose(self):
        x, y, yaw = H.to_odom_pose(self.x, self.y, self.yaw)
        c, s = math.cos(self.ready_turn), math.sin(self.ready_turn)
        return (c * x - s * y, s * x + c * y, yaw + self.ready_turn)

    def pose(self):
        return relative_to(self.raw_pose(), self.anchor)

    def cube_world(self):
        if self.owner == 'us':
            return np.array((self.x + H.CUBE_AHEAD * math.cos(self.yaw), self.y + H.CUBE_AHEAD * math.sin(self.yaw)))
        if isinstance(self.owner, int):
            h = self.opp_heading[self.owner]
            return self.opponents[self.owner] + HOLDER_CUBE_AHEAD * np.array((math.cos(h), math.sin(h)))
        return self.cube

    def _blocked(self, cam, target, skip=()):
        """cam → target 직선이 상대 몸(skip 제외)에 가리는지."""
        d = target - cam
        n2 = float(np.dot(d, d))
        for i, o in enumerate(self.opponents):
            if i in skip:
                continue
            t = max(0.0, min(1.0, float(np.dot(o - cam, d)) / max(n2, 1e-9)))
            if float(np.hypot(*(cam + d * t - o))) < H.OPPONENT_RADIUS and t < 0.98:
                return True
        return False

    # --- 우리 카메라 ---

    def our_detection(self):
        if self.owner == 'us':
            return None
        c = self.cube_world()
        lens = np.array((self.x + LENS_AHEAD * math.cos(self.yaw), self.y + LENS_AHEAD * math.sin(self.yaw)))
        d = c - lens
        fx = d[0] * math.cos(self.yaw) + d[1] * math.sin(self.yaw)
        fy = -d[0] * math.sin(self.yaw) + d[1] * math.cos(self.yaw)
        dist = math.hypot(fx, fy)
        if fx < LENS_MIN_X or dist > OUR_CAM_RANGE_M or abs(math.atan2(fy, fx)) > math.radians(OUR_CAM_FOV_DEG) / 2:
            return None
        if self._blocked(lens, c):      # 큐브를 든 상대 몸을 포함해 다른 로봇에 가림
            return None
        return SimpleNamespace(state=1, x=fx, y=fy, distance=dist, bearing=math.atan2(fy, fx), confidence=0.9)

    # --- 한 주기 ---

    def step(self):
        if self.done:
            return
        r = self.result
        now = self.t
        pose = self.pose()
        if int(round(now / DT)) % H.SCAN_EVERY == 0:
            lx = self.x - AXLE_AHEAD_OF_LIDAR * math.cos(self.yaw)
            ly = self.y - AXLE_AHEAD_OF_LIDAR * math.sin(self.yaw)
            avoid_sim.OPPONENT_RADIUS = H.OPPONENT_RADIUS
            ranges = raycast(lx, ly, self.yaw, [tuple(o) for o in self.opponents], self.rng)
            if self.rng.random() < SELF_CLUTTER_P:
                start, width = self.rng.integers(0, len(ranges)), self.rng.integers(*SELF_CLUTTER_BEAMS)
                idx = (start + np.arange(width)) % len(ranges)
                ranges[idx] = self.rng.uniform(*SELF_CLUTTER_RANGE, width)
            # node와 같이 self_filter_range_m 안의 점은 버린다 (방향별 거리와 점 모두)
            self.clearances = sector_clearances(ranges, ANGLE_MIN, ANGLE_INC, 0.12, 8.0, 0.0, 1.0, SELF_FILTER_M)
            pts = scan_to_points(ranges)
            pts = pts[np.hypot(pts[:, 0], pts[:, 1]) >= SELF_FILTER_M]
            self.estimate = estimate_field(pts, self.field_cfg)
            self.points = [(px - AXLE_AHEAD_OF_LIDAR, py) for px, py in pts]
            ahead = self.field_cfg.axle_ahead_of_lidar_m
            self.tracker.update(now, [to_odom(pose, cx - ahead, cy) for cx, cy in self.estimate.threat_centers])
        est = self.estimate
        det = self.our_detection()
        self.our_sees = det is not None
        opponents = self.tracker.confirmed(now)
        cube_xy = to_odom(pose, det.x + LENS_AHEAD, det.y) if det is not None else None
        if cube_xy is not None:
            self.last_cube_xy, self.last_cube_at = cube_xy, now
        committed = self.approach.phase in ('CREEP', 'CAPTURED') or (det is not None and det.distance <= 0.5)
        obs = Mission2Input(
            now_s=now, enabled=True, scan_age_s=0.05, clearances_m=self.clearances,
            boundary_valid=est.valid, boundary_age_s=0.05,
            boundary_distance_m=est.boundary_distance_m, boundary_bearing_rad=est.boundary_bearing_rad,
            boundary_all_round=est.valid, boundary_lines=est.boundary_lines, threats=est.threats,
            avoid_suppressed=(committed and self.owner != 'us')
            or (self.fsm.state is State.HOLD and self.fsm.hold_phase is HoldPhase.ESCAPE),
            cube_age_s=0.0 if det else math.inf,
            cube_range_m=det.distance if det else None, cube_bearing_rad=det.bearing if det else None,
            cube_confidence=0.9 if det else 0.0, possession=self.owner == 'us',
            pose_xy_m=pose[:2], pose_yaw_rad=pose[2],
        )
        if self.controller.cfg.avoid_approaching_only:
            centres = [to_odom(pose, cx - self.field_cfg.axle_ahead_of_lidar_m, cy) for cx, cy in est.threat_centers]
            flags = avoid_flags(centres, opponents, pose[:2], self.controller.cfg.avoid_closing_mps,
                                self.controller.cfg.avoid_match_m)
            obs.avoid_threats = tuple(th for th, keep in zip(est.threats, flags) if keep)

        # 1) 상태 전환
        before = self.fsm.state
        park_available = True
        if self.fsm.state is State.HOLD and self.fsm.hold_phase is HoldPhase.ESCAPE:
            park_available = self.behaviors.choose_park(pose, opponents, self.fsm.cfg.after_escape)
        state = self.fsm.step(FsmInput(
            now_s=now, pose_xy=pose[:2], gripper=self.gripper, cube_xy=cube_xy,
            threats_xy=tuple(o.xy for o in opponents), capture_failed=self.capture_failed,
            approach_committed=self.approach.phase in ('CREEP', 'CAPTURED'),
            scan_done=self.behaviors.scan_done, opponents=opponents,
            at_park=self.behaviors.at_park, park_available=park_available,
            launching=self.behaviors.launching and PASS_LAUNCHING))
        self.capture_failed = False
        if state is not before:
            self._on_state_change(before, state)
        r.states[state.value] = r.states.get(state.value, 0.0) + DT

        # 그리퍼 닫는 중에는 멈춘다 (node: CAPTURE_PENDING)
        if self.closing_until is not None:
            command = SimpleNamespace(phase='CAPTURE_PENDING', linear_mps=0.0, angular_rps=0.0)
            if now >= self.closing_until:
                self._finish_close()
        elif now < self.reopen_until:
            command = SimpleNamespace(phase='CAPTURE_PENDING', linear_mps=0.0, angular_rps=0.0)
        else:
            command = None
            if state is State.RUSH:
                command = self.behaviors.launch(pose, self.fsm.center, now)
            else:
                self.behaviors.launching = False
            if command is None:
                command = self.controller.override(obs)
            if command is None:
                command = self._state_command(state, obs, pose, det, cube_xy, opponents, now)
        self.command = command

        self._prev_pos = {'us': np.array((self.x, self.y)), **{i: self.opponents[i].copy() for i in range(3)}}
        self.yaw += max(-OUR_MAX_TURN_RPS, min(OUR_MAX_TURN_RPS, command.angular_rps)) * DT
        self.x += command.linear_mps * math.cos(self.yaw) * DT
        self.y += command.linear_mps * math.sin(self.yaw) * DT
        self._move_opponents()
        self._contacts()
        self._impacts()
        r.our_hold_s += DT * (self.owner == 'us')
        self.t += DT
        if H.line_distance(self.x, self.y) < 0.0:
            r.eliminated_at = self.t
            self.done = True
        if self.t >= MATCH_S:
            self.done = True
        if self.done:
            r.end_holder = ('us' if self.owner == 'us' and r.eliminated_at < 0 else
                            f'opp{self.owner}' if isinstance(self.owner, int) else 'none')

    def _on_state_change(self, before, state):
        if state in (State.RUSH, State.APPROACH):
            if self.approach.phase in ('IDLE', 'DONE'):
                self.approach.start()
        elif self.closing_until is None:
            self.approach.stop()
        if state is State.SCAN:
            self.behaviors.start_scan()
        if state is State.HOLD:
            self.behaviors.reset_park()
        if before is State.HOLD and state is not State.HOLD:
            self.gripper = 'OPEN'

    def _state_command(self, state, obs, pose, det, cube_xy, opponents, now):
        b = self.behaviors
        if state in (State.RUSH, State.APPROACH):
            handoff = (state is State.APPROACH or self.approach.phase in ('ALIGN', 'APPROACH', 'CREEP', 'CAPTURED')
                       or (det is not None and det.distance <= b.cfg.rush_handoff_m))
            if handoff:
                a = self.approach.step(det, pose, self.points, now)
                if self.approach.phase == 'CAPTURED' and self.closing_until is None:
                    self.closing_until = now + CLOSE_S
                    return SimpleNamespace(phase='CAPTURE', linear_mps=0.0, angular_rps=0.0)
                if a is not None:
                    return SimpleNamespace(phase='APPROACH_' + self.approach.phase, linear_mps=a.linear, angular_rps=a.angular)
            if state is State.RUSH:
                return b.rush(obs, pose, cube_xy or self.fsm.center)
            if cube_xy is not None and (det.distance > self.approach.cfg.engage_m or not RUSH_FAR_ONLY):
                return b.rush(obs, pose, cube_xy)      # node._approach_or와 같다
            return b.search_cube(pose, self.approach.cube_odom)
        if state is State.HOLD:
            phase = self.fsm.hold_phase
            if phase is HoldPhase.ESCAPE:
                return b.escape(obs, pose, opponents)
            if phase is HoldPhase.PARK:
                return b.park(obs, pose, opponents)
            return b.return_to_park(obs, pose, opponents)
        if state is State.SCAN:
            return b.scan(obs, pose)
        memory = b.cfg.roam_cube_memory_s
        watch = self.last_cube_xy if self.last_cube_at is not None and now - self.last_cube_at <= memory else None
        return b.roam(obs, pose, self.fsm.center, opponents, watch)

    def _finish_close(self):
        r = self.result
        self.closing_until = None
        c = self.cube_world()
        d = c - np.array((self.x, self.y))
        fx = d[0] * math.cos(self.yaw) + d[1] * math.sin(self.yaw)
        fy = -d[0] * math.sin(self.yaw) + d[1] * math.cos(self.yaw)
        if self.owner != 'us' and GRIP_X[0] <= fx <= GRIP_X[1] and abs(fy) <= GRIP_Y:
            self.owner = 'us'
            self.gripper = 'HOLDING'
            r.captures += 1
            if r.first_capture_s < 0:
                r.first_capture_s = self.t
            self.approach.finish()
        else:
            r.empty_grasps += 1
            self.gripper = 'OPEN'
            self.reopen_until = self.t + REOPEN_S     # node: 빈손 → 다시 열기를 기다린 뒤 approach.missed
            self.approach.missed(self.t)
            self.capture_failed = True

    # --- 상대 ---

    def _opp_sees(self, i):
        if self.owner == i:
            return False
        h = self.opp_heading[i]
        cam = self.opponents[i] + H.CAMERA_AHEAD_M * np.array((math.cos(h), math.sin(h)))
        c = self.cube_world()
        d = c - cam
        dist = float(np.hypot(*d))
        if dist > H.CAMERA_RANGE_M or dist < 1e-6:
            return False
        off = math.atan2(d[1], d[0]) - h
        if abs(math.atan2(math.sin(off), math.cos(off))) > math.radians(H.CAMERA_FOV_DEG) / 2.0:
            return False
        if self.owner == 'us':      # 우리 몸에 가림
            body = np.array((self.x, self.y))
            t = max(0.0, min(1.0, float(np.dot(body - cam, d)) / (dist * dist)))
            if float(np.hypot(*(cam + d * t - body))) <= H.BODY_OCCLUDER_M:
                return False
        return not self._blocked(cam, c, skip=(i,))

    def _move_opponents(self):
        lo, hi = INNER[0] + H.OPPONENT_LINE_MARGIN, INNER[1] - H.OPPONENT_LINE_MARGIN
        for i in range(3):
            self.sees[i] = self._opp_sees(i)
            if self.sees[i]:
                self.cube_seen_at[i], self.cube_seen_xy[i] = self.t, self.cube_world().copy()
            if self.owner == i:
                target = self._holder_target(i)
            elif self.policies[i] == 'sit':
                home = np.array(H.OPPONENT_HOMES[i])
                target = 1.8 + (home - 1.8) * (0.95 / 1.2)
            elif self.t - self.cube_seen_at[i] <= H.CAMERA_MEMORY_S or (self.t < 8.0 and self.owner is None):
                target = self.cube_seen_xy[i]          # 큐브를 봤거나, 출발 직후 중앙 큐브로
            else:
                # 도착했거나 6초 안에 못 가면(다른 로봇에 막힘) 새 점
                if float(np.hypot(*(self.target[i] - self.opponents[i]))) < 0.05 or self.t - self.target_at[i] > 6.0:
                    self.target[i], self.target_at[i] = self.rng.uniform(lo, hi, 2), self.t
                target = self.target[i]
            delta = target - self.opponents[i]
            norm = float(np.hypot(*delta))
            if self.owner == i and norm < 0.03:
                # 자리에 왔으면 큐브를 바깥쪽(중앙 반대)으로 두고 선다
                want = math.atan2(self.opponents[i][1] - 1.8, self.opponents[i][0] - 1.8)
                err = math.atan2(math.sin(want - self.opp_heading[i]), math.cos(want - self.opp_heading[i]))
                self.opp_heading[i] += max(-1.5 * DT, min(1.5 * DT, err))
                continue
            stepm = min(self.opponent_speed * DT, norm)
            if norm > 1e-6:
                self.opponents[i] = np.clip(self.opponents[i] + delta / norm * stepm, lo, hi)
                if stepm > 1e-4:
                    self.opp_heading[i] = math.atan2(delta[1], delta[0])
            # 빈 큐브를 집는다 (OPP_GRAB_S 동안 큐브 앞에 있어야)
            if self.owner is None:
                nose = self.opponents[i] + H.OPPONENT_RADIUS * np.array((math.cos(self.opp_heading[i]), math.sin(self.opp_heading[i])))
                if float(np.hypot(*(nose - self.cube))) < OPP_TAKE_M + 0.025:
                    self.free_grab_t[i] += DT
                    if self.free_grab_t[i] >= OPP_GRAB_S:
                        self.owner = i
                        self.free_grab_t = [0.0] * 3
                else:
                    self.free_grab_t[i] = 0.0
        for i in range(3):
            for j in range(i + 1, 3):
                delta = self.opponents[i] - self.opponents[j]
                norm = float(np.hypot(*delta))
                overlap = 2 * H.OPPONENT_RADIUS - norm
                if overlap > 0.0 and norm > 1e-6:
                    push = delta / norm * overlap / 2.0
                    self.opponents[i] = np.clip(self.opponents[i] + push, lo, hi)
                    self.opponents[j] = np.clip(self.opponents[j] - push, lo, hi)

    def _impacts(self):
        """큐브를 든 로봇이 새로 부딪히면 다가온 속도 × DROP_GAIN 확률로 그 자리에 떨어뜨린다."""
        pos = {'us': np.array((self.x, self.y)), **{i: self.opponents[i] for i in range(3)}}
        rad = {'us': H.OUR_RADIUS, 0: H.OPPONENT_RADIUS, 1: H.OPPONENT_RADIUS, 2: H.OPPONENT_RADIUS}
        keys = list(pos)
        now = set()
        for a in range(len(keys)):
            for b in range(a + 1, len(keys)):
                ka, kb = keys[a], keys[b]
                if float(np.hypot(*(pos[ka] - pos[kb]))) < rad[ka] + rad[kb] + 0.01:
                    now.add((ka, kb))
        new = now - self._touching_pairs
        self._touching_pairs = now
        holder = self.owner
        if holder is None or DROP_GAIN <= 0.0:
            return
        for ka, kb in new:
            if holder not in (ka, kb):
                continue
            other = kb if ka == holder else ka
            d = pos[holder] - pos[other]
            n = d / max(float(np.hypot(*d)), 1e-6)
            v_other = (pos[other] - self._prev_pos[other]) / DT
            v_holder = (pos[holder] - self._prev_pos[holder]) / DT
            closing = float(np.dot(v_other - v_holder, n))
            if closing > 0.0 and self.rng.random() < min(1.0, DROP_GAIN * closing):
                self.cube = self.cube_world().copy()
                self.owner = None
                self.result.drops += 1
                if holder == 'us':
                    self.gripper = 'LOST'
                return

    def _holder_target(self, i):
        if self.holder_policy == 'wander':
            lo, hi = INNER[0] + H.OPPONENT_LINE_MARGIN, INNER[1] - H.OPPONENT_LINE_MARGIN
            if float(np.hypot(*(self.target[i] - self.opponents[i]))) < 0.05 or self.t - self.target_at[i] > 6.0:
                self.target[i], self.target_at[i] = self.rng.uniform(lo, hi, 2), self.t
            return self.target[i]
        home = np.array(H.OPPONENT_HOMES[i])
        return 1.8 + (home - 1.8) * (0.85 / 1.2)       # 자기 구석 쪽 빈 곳

    def _contacts(self):
        """밀기와 빼앗기. 우리는 겹친 만큼 밀린다."""
        r = self.result
        touching_front = False
        for o in self.opponents:
            delta = np.array((self.x, self.y)) - o
            norm = float(np.hypot(*delta))
            overlap = H.OUR_RADIUS + H.OPPONENT_RADIUS - norm
            if overlap > 0.0 and norm > 1e-6:
                self.x += float(delta[0]) / norm * overlap
                self.y += float(delta[1]) / norm * overlap
                rel = math.atan2(-delta[1], -delta[0]) - self.yaw
                touching_front |= abs(math.atan2(math.sin(rel), math.cos(rel))) < H.STEAL_HALF_ANGLE
        self.x = min(max(self.x, H.OUR_RADIUS), ARENA - H.OUR_RADIUS)
        self.y = min(max(self.y, H.OUR_RADIUS), ARENA - H.OUR_RADIUS)
        self.front_contact = self.front_contact + DT if touching_front else 0.0
        if self.owner is None:
            return
        c = self.cube_world()
        if self.our_grab == 'contact' and isinstance(self.owner, int):
            tip = np.array((self.x + H.CUBE_AHEAD * math.cos(self.yaw), self.y + H.CUBE_AHEAD * math.sin(self.yaw)))
            # 큐브가 집게 바로 앞이면 렌즈 앞 0.12 m 사각이라 안 보이므로, 보이는지 대신 APPROACH 중인지를 본다
            near = self.fsm.state is State.APPROACH and float(np.hypot(*(tip - c))) < H.GRAB_REACH_M
            self.our_grab_t = self.our_grab_t + DT if near else 0.0
            if self.our_grab_t >= H.GRAB_S:
                self.owner, self.gripper, self.our_grab_t = 'us', 'HOLDING', 0.0
                r.captures += 1
                if r.first_capture_s < 0:
                    r.first_capture_s = self.t
                return
        for i in range(3):
            if self.owner == i:
                self.grab_t[i] = 0.0
                continue
            nose = self.opponents[i] + H.OPPONENT_RADIUS * np.array((math.cos(self.opp_heading[i]), math.sin(self.opp_heading[i])))
            near = self.sees[i] and float(np.hypot(*(nose - c))) < H.GRAB_REACH_M
            self.grab_t[i] = self.grab_t[i] + DT if near else 0.0
            if self.grab_t[i] >= H.GRAB_S or (self.owner == 'us' and self.front_contact >= H.STEAL_S and near):
                if self.owner == 'us':
                    r.stolen += 1
                    self.gripper = 'LOST'
                self.owner = i
                self.grab_t = [0.0] * 3
                break


def make_window(speed):
    import cv2

    scale, margin, header = 150, 16, 80
    size = int(ARENA * scale) + 2 * margin
    frame_ms = max(1, int(DT * 1000 / speed))

    def pix(px, py):
        return int(margin + px * scale), int(header + size - margin - py * scale)

    def draw(m: Match, title):
        img = np.full((size + header, size, 3), 150, np.uint8)
        cv2.rectangle(img, pix(0, ARENA), pix(ARENA, 0), (60, 60, 60), 3)
        cv2.rectangle(img, pix(INNER[0], INNER[1]), pix(INNER[1], INNER[0]), (0, 220, 255), 2)
        for i, o in enumerate(m.opponents):
            h, half = m.opp_heading[i], math.radians(H.CAMERA_FOV_DEG) / 2.0
            if m.policies[i] != 'sit':
                fan = [pix(*o)] + [pix(o[0] + H.CAMERA_RANGE_M * math.cos(h + a), o[1] + H.CAMERA_RANGE_M * math.sin(h + a))
                                   for a in np.linspace(-half, half, 9)]
                cv2.polylines(img, [np.array(fan, np.int32)], True, (0, 0, 255) if m.sees[i] else (120, 120, 120), 1)
            cv2.circle(img, pix(*o), int(H.OPPONENT_RADIUS * scale), (40, 40, 200), 2)
            cv2.line(img, pix(*o), pix(o[0] + 0.2 * math.cos(h), o[1] + 0.2 * math.sin(h)), (40, 40, 200), 2)
            cv2.putText(img, str(i), pix(o[0] - 0.03, o[1] - 0.04), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (40, 40, 200), 1)
        lens_h, lens_half = m.yaw, math.radians(OUR_CAM_FOV_DEG) / 2.0
        lx, ly = m.x + LENS_AHEAD * math.cos(m.yaw), m.y + LENS_AHEAD * math.sin(m.yaw)
        fan = [pix(lx, ly)] + [pix(lx + OUR_CAM_RANGE_M * math.cos(lens_h + a), ly + OUR_CAM_RANGE_M * math.sin(lens_h + a))
                               for a in np.linspace(-lens_half, lens_half, 9)]
        cv2.polylines(img, [np.array(fan, np.int32)], True, (0, 160, 0) if m.our_sees else (200, 200, 200), 1)
        cv2.circle(img, pix(m.x, m.y), int(H.OUR_RADIUS * scale), (220, 90, 20), 2)
        cv2.line(img, pix(m.x, m.y), pix(m.x + 0.2 * math.cos(m.yaw), m.y + 0.2 * math.sin(m.yaw)), (220, 90, 20), 2)
        c = m.cube_world()
        cv2.circle(img, pix(*c), 6, (0, 0, 230), -1)
        owner = {None: 'floor', 'us': 'US'}.get(m.owner, f'opp{m.owner}')
        phase = m.fsm.state.value + (f'/{m.fsm.hold_phase.value}' if m.fsm.hold_phase else '')
        r = m.result
        lines = (f'{title}  t={m.t:5.1f}s  cube: {owner}',
                 f'{phase}  {m.command.phase if m.command else "-"}  approach {m.approach.phase}',
                 f'held {r.our_hold_s:5.1f}s  captures {r.captures}  empty {r.empty_grasps}  stolen {r.stolen}')
        for i, line in enumerate(lines):
            cv2.putText(img, line, (8, 22 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.47, (0, 0, 0), 1)
        cv2.imshow('mission2 match sim', img)
        return cv2.waitKey(frame_ms) & 0xFF not in (ord('q'), 27)

    return draw


def main():
    global MATCH_S
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--scenario', choices=tuple(SCENARIOS), default=None)
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--speed', type=float, default=10.0, help='화면 재생 배속')
    parser.add_argument('--opponent-speed', type=float, default=H.OPPONENT_SPEED)
    parser.add_argument('--holder', choices=('corner', 'wander'), default='corner', help='큐브를 든 상대의 행동')
    parser.add_argument('--set', action='append', default=[], metavar='KEY=VALUE', help='mission2.yaml 값 덮어쓰기')
    parser.add_argument('--seconds', type=float, default=MATCH_S)
    parser.add_argument('--approach', action='append', default=[], metavar='KEY=VALUE',
                        help='mission2_approach.yaml 값 덮어쓰기 (예: --approach obstacle_margin_m=0.35)')
    parser.add_argument('--ready-turn-deg', type=float, default=0.0,
                        help='ready 뒤 손으로 돌려 놓은 각도 (2026-11-04 대회 169.4)')
    parser.add_argument('--anchor', action='store_true', help='출발 신호 때 자세를 경기장 기준으로 (node.py 2026-11-12 수정)')
    parser.add_argument('--our-grab', choices=('code', 'contact'), default='code',
                        help='우리가 상대 큐브를 가져오는 방식 (위 설명)')
    args = parser.parse_args()
    configs = H.load_configs(args.set)
    for item in args.approach:
        key, value = item.split('=', 1)
        APPROACH_OVERRIDES[key] = yaml.safe_load(value)
    draw = make_window(args.speed)
    MATCH_S = args.seconds
    for scenario in ((args.scenario,) if args.scenario else tuple(SCENARIOS)):
        for k in range(args.runs):
            m = Match(scenario, args.seed + k, configs, args.opponent_speed, args.holder, args.our_grab,
                      ready_turn_deg=args.ready_turn_deg, anchor=args.anchor)
            while not m.done:
                m.step()
                if int(round(m.t / DT)) % 2 == 0 and not draw(m, f'{scenario} s{m.result.seed} holder={args.holder} grab={args.our_grab}'):
                    break
            r = m.result
            states = ' '.join(f'{k}={v:.0f}' for k, v in sorted(r.states.items(), key=lambda kv: -kv[1]))
            print(f'{scenario:6s} seed {r.seed:2d} holder={r.holder:6s} end={r.end_holder:5s} '
                  f'elim={r.eliminated_at:6.1f} held={r.our_hold_s:6.1f}s first={r.first_capture_s:6.1f} '
                  f'captures={r.captures} empty={r.empty_grasps} stolen={r.stolen}  {states}', flush=True)


if __name__ == '__main__':
    main()
