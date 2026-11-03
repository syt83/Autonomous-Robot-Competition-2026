"""임무 2 상태별 주행 (ROS 없음). 상태 전환은 fsm.py, 안전 규칙은 controller.override()가 맡는다.

| 상태 | 함수 | 담당 | 지금 |
|---|---|---|---|
| RUSH 출발 | launch() | FSM | 출발 직후 안전 규칙 없이 중앙으로 최고 회전·최고 속도. launch_distance_m 가거나 launch_timeout_s 지나면 끝 |
| RUSH | rush() | FSM | 목표(큐브, 안 보이면 중앙)로 rush_speed. 가까워지면 노드가 Approach 상태 머신에 넘긴다 |
| APPROACH | search_cube() | FSM | Approach가 제어를 안 잡았을 때만 쓴다. 마지막으로 본 큐브 쪽으로 돈다 |
| SCAN | scan() | FSM | 제자리 한 바퀴 |
| HOLD RETURN | return_to_park() | FSM | 대기 자리로 곧게 간다 |
| HOLD PARK | park() | FSM | 대기 자리에서 구석을 보고 선다 |
| HOLD ESCAPE | escape() | 자율주행 담당 팀원 | **임시**: 가장 가까운 상대의 1초 뒤 위치 반대쪽으로 간다 |
| ROAM | roam() | 자율주행 담당 팀원 | 큐브(마지막으로 본 곳, 없으면 중앙)에서 roam_watch_m 떨어진 빈 곳으로 가서 큐브 쪽을 본다 |

hold_spot: free면 HOLD RETURN·PARK·ESCAPE가 free_spot.py의 빈 곳을 쓴다. 경기장 안쪽(두 탈락선에서 park_line_m,
중앙에서 free_center_min_m 밖) 상대가 없는 점에 가서 중앙 반대쪽을 보고 서고, 탈출도 그 비용으로 다시 고른 점으로 간다.
곧 부딪힐 상대에게는 상대 반대쪽 + 중앙 쪽으로 바로 비킨다(_shield_heading).

ESCAPE(hold_spot: corner)의 임시 동작은 FSM 시험용이다. 팀원 코드로 바꿀 때 함수 모양(obs, pose, ... → Mission2Command)만 지키면 된다.

대기 자리 (HOLD PARK): 출발 칸 중심은 탈락선 두 개에서 0.2 m라 EDGE_ESCAPE(0.35 m)에 걸리고, 밀리면 바로 탈락한다.
그래서 두 탈락선에서 park_line_m(0.45 m)씩 떨어진 자리에서 구석(두 탈락선 사이)을 보고 선다.
멀리서는 오도메트리 좌표(park_odom_*)로 가고, park_lidar_refine_m 안에 오면 LiDAR로 잰 두 탈락선 거리로 자리를 다시 잡는다.
큐브를 잡으러 가는 동안 부딪혀 오도메트리가 틀어졌어도 마지막 자리는 벽 기준으로 맞는다.

대기 자리는 네 구석에 하나씩 있다 (park_spots). 처음에는 출발 칸 옆(0번)으로 간다.
탈출 뒤에는 FsmConfig.after_escape에 따라 choose_park()가 고른다. farthest_corner면 1초 뒤 상대 위치에서 가장 먼 자리,
단 가는 직선이 상대 park_path_clear_m 안을 지나는 자리는 뺀다. 고른 자리는 다시 탈출할 때까지 바꾸지 않는다.
"""
from dataclasses import dataclass
import math
from typing import Optional, Sequence, Tuple

from mission2.controller import Mission2Command, Mission2Controller, Mission2Input
from mission2.free_spot import FreeSpotPlanner
from mission2.tracker import Opponent

XY = Tuple[float, float]
HOLD_SPOTS = ('corner', 'free')


@dataclass(frozen=True)
class BehaviorConfig:
    rush_speed_mps: float = 0.26       # 펌웨어 최대 (XM430 75 rpm)
    # 큐브가 이 거리 안에 보이면 Approach 상태 머신(정렬·서행·집기)에 넘긴다. 그 밖은 rush_speed로 곧게 간다
    rush_handoff_m: float = 0.8
    # 출발 돌진 (팀 결정 2026-11-03). 출발 칸 중심은 두 탈락선에서 0.2 m라 EDGE_ESCAPE(0.35 m)가 RUSH를 덮고
    # 0.08 m/s로 기어 나간다. 출발 직후에는 안전 규칙(override)을 건너뛰고 중앙으로 곧장 간다.
    # 0.5 m 가면 두 탈락선에서 약 0.55 m(edge_recover_m)라 EDGE_ESCAPE가 다시 걸리지 않는다
    launch_distance_m: float = 0.5
    launch_timeout_s: float = 4.0      # 0.5 m는 0.26 m/s로 약 1.9초 + 반 바퀴 회전 약 1.1초
    # 최고 회전 속도. 바퀴 간격 0.160 m, 바퀴 최고 0.26 m/s면 이론상 3.25 rad/s이고 burger 펌웨어 기본 제한은
    # 2.84 rad/s다. 75 rpm으로 고친 펌웨어의 회전 제한은 실기에서 확인한다
    launch_turn_rps: float = 2.84
    launch_turn_kp: float = 4.0        # 각도 오차(rad)당 회전. 크게 둬 목표 직전까지 최고 회전을 쓴다
    launch_aim_tol_deg: float = 15.0   # 중앙과 이 각도 안이면 달리기 시작 (달리면서도 방향을 맞춘다)
    scan_turn_rps: float = 1.5         # 한 바퀴 약 4.2초
    search_turn_rps: float = 0.6       # APPROACH 중 큐브를 놓쳤을 때 도는 속도
    # 대기 자리. 출발 칸 중심 (0.6, 0.6) m에서 중앙을 보고 출발했다면 두 탈락선에서 0.45 m인 (0.85, 0.85) m는
    # 출발 자세 기준 앞으로 0.35 m다. 구석은 출발 자세 기준 뒤쪽(180도)이다
    park_odom_x_m: float = 0.35
    park_odom_y_m: float = 0.0
    park_face_odom_deg: float = 180.0
    park_line_m: float = 0.45          # 두 탈락선에서 이만큼 떨어진 자리 (edge_danger_m 0.35보다 0.1 m 여유)
    park_inner_side_m: float = 2.8     # 마주 보는 탈락선 사이 거리 (3.6 m 경기장, 벽에서 0.4 m 안쪽). 다른 구석 자리 계산용
    # 직사각형 연습장: 위 값은 출발 자세에서 오른쪽 뒤 탈락선과 그 맞은편 선 사이, 이 값은 왼쪽 뒤 선과 맞은편 선 사이.
    # 0이면 위 값과 같은 정사각형 (대회 경기장)
    park_inner_side_y_m: float = 0.0
    park_path_clear_m: float = 0.5     # 다른 구석으로 갈 때 가는 직선이 상대(지금·예측 위치)에서 이만큼은 떨어져야 한다
    park_predict_s: float = 1.0        # 자리를 고를 때 상대 위치를 이만큼 뒤로 예측한다
    park_lidar_refine_m: float = 0.6   # 오도메트리 대기 자리 이 안에서 LiDAR 탈락선으로 자리를 다시 잡는다
    park_tol_m: float = 0.05           # 이 안에 오면 도착
    park_leave_m: float = 0.15         # 대기 중 이보다 밀려나면 다시 RETURN
    park_yaw_tol_deg: float = 8.0
    park_turn_rps: float = 0.8
    return_speed_mps: float = 0.2
    return_kp: float = 1.0             # 남은 거리(m)당 속도. 도착 직전에 느려진다
    escape_flee_m: float = 1.5         # (임시 ESCAPE) 이 안의 상대 반대쪽으로 간다
    escape_speed_mps: float = 0.22     # (임시 ESCAPE) 도주 속도
    escape_predict_s: float = 1.0      # (임시 ESCAPE) 상대 위치를 이만큼 뒤로 예측해 피한다
    escape_directions: int = 16        # (임시 ESCAPE) 살펴볼 방향 수
    escape_line_keep_m: float = 0.8    # (임시 ESCAPE) 탈락선에서 이보다 가까워지는 방향은 깎는다
    escape_line_weight: float = 2.0    # (임시 ESCAPE) 탈락선 쪽 1 m당 깎는 점수 (상대 거리 m와 같은 단위)
    escape_keep_bonus_m: float = 0.05  # (임시 ESCAPE) 지난번 방향에 더하는 점수
    roam_turn_rps: float = 0.5         # ROAM: 큐브 쪽을 바라볼 때 회전 상한
    # ROAM 감시 자리: 큐브(마지막으로 본 곳, 없으면 중앙)에서 roam_watch_m 떨어진 빈 곳 (free_spot.py watch)
    roam_watch_m: float = 0.9
    roam_w_watch: float = 1.0
    roam_speed_mps: float = 0.2
    roam_replan_s: float = 1.0
    roam_cube_memory_s: float = 5.0    # 큐브를 이 시간 안에 봤으면 그 자리를, 아니면 중앙을 감시
    # HOLD에서 설 자리. corner: 구석 대기 자리(위 park_*, fsm.md 4절)와 임시 ESCAPE
    #                 free: 경기장 안쪽 빈 곳에 서고, 탈출도 빈 곳으로 (free_spot.py)
    hold_spot: str = 'corner'
    free_center_min_m: float = 0.7     # 중앙에서 이 안의 점은 고르지 않는다 (상대가 큐브를 찾으러 모인다)
    free_grid_m: float = 0.2           # 후보 점 간격. 후보는 두 탈락선에서 park_line_m 안쪽
    free_replan_s: float = 1.0         # RETURN·PARK 중 다시 고르는 간격
    free_escape_replan_s: float = 0.2  # ESCAPE 중 다시 고르는 간격
    free_hysteresis: float = 0.3       # 지금 목표보다 이만큼 좋아야 바꾼다 (비용 단위)
    free_w_move: float = 0.3
    free_w_line: float = 40.0
    free_line_soft_m: float = 0.6
    free_w_threat: float = 4.0
    free_threat_scale_m: float = 0.35
    free_predict_s: float = 0.6
    free_opp_speed_mps: float = 0.3    # 상대 속도를 이보다 느리게 보지 않는다 (서 있는 상대도 곧 올 수 있다)
    free_w_race: float = 1.5
    free_race_safety_s: float = 1.5
    free_w_center_side: float = 3.0
    free_side_scale_m: float = 0.8
    free_w_path: float = 6.0
    free_path_clear_m: float = 0.4
    # 곧 부딪힐 상대(이 안에서 이보다 빠르게 다가옴)는 목표점 대신 바로 비킨다: 상대 반대쪽 + gain × 중앙 쪽
    free_shield_dist_m: float = 0.5
    free_shield_closing_mps: float = 0.12
    free_shield_center_gain: float = 1.0
    # 비키는 방향이 뒤쪽인데 상대가 앞(큐브 쪽) 이 각도 안에 있으면, 똑바로 후진하지 않고 후진하면서 앞을 상대 반대쪽으로
    # free_shield_turn_rps로 돌린다. 똑바로 후진하면 큐브를 상대 쪽으로 내민 채 붙어 다녀 빼앗겼다 (hold_sim chase1, 5판 중 4판)
    free_shield_front_deg: float = 70.0
    free_shield_turn_rps: float = 1.5
    # 큐브 감추기: hide_range_m 안의 가장 가까운 상대에게 등을 돌려 큐브가 우리 몸에 가리게 한다. 상대가 우리를 쫓는 것은
    # 큐브가 상대 카메라에 보일 때뿐이라고 본다 (hold_sim camera 시나리오: 한 번 보이면 거의 끝까지 따라붙었다).
    # 대기(PARK)와 빈 곳에 멈춰 있을 때 그 상대 반대쪽을 보고, 빈 곳으로 갈 때 후진이면(큐브를 내밂) 상대가
    # hide_pivot_min_m 밖일 때 제자리에서 돌아 앞으로 간다
    hide_enabled: bool = True
    hide_range_m: float = 1.5
    hide_pivot_min_m: float = 0.6

    def __post_init__(self):
        values = (self.rush_speed_mps, self.rush_handoff_m, self.scan_turn_rps, self.search_turn_rps,
                  self.launch_distance_m, self.launch_timeout_s, self.launch_turn_rps, self.launch_turn_kp,
                  self.launch_aim_tol_deg,
                  self.park_line_m, self.park_inner_side_m, self.park_path_clear_m, self.park_predict_s,
                  self.park_lidar_refine_m, self.park_tol_m, self.park_leave_m,
                  self.park_yaw_tol_deg, self.park_turn_rps, self.return_speed_mps, self.return_kp,
                  self.escape_flee_m, self.escape_speed_mps, self.escape_predict_s,
                  self.escape_line_keep_m, self.escape_line_weight, self.escape_keep_bonus_m, self.roam_turn_rps,
                  self.roam_watch_m, self.roam_w_watch, self.roam_speed_mps, self.roam_replan_s,
                  self.roam_cube_memory_s)
        if not all(math.isfinite(v) and v > 0.0 for v in values):
            raise ValueError('behavior speeds and distances must be finite and positive')
        if not all(math.isfinite(v) for v in (self.park_odom_x_m, self.park_odom_y_m, self.park_face_odom_deg)):
            raise ValueError('park position must be finite')
        if self.escape_directions < 8:
            raise ValueError('escape_directions must be >= 8')
        if self.park_leave_m <= self.park_tol_m:
            raise ValueError('park_leave_m must be > park_tol_m')
        if min(self.inner_sides()) <= 2.0 * self.park_line_m:
            raise ValueError('park_inner_side_m (and _y_m) must be > 2 * park_line_m')
        if not (math.isfinite(self.park_inner_side_y_m) and self.park_inner_side_y_m >= 0.0):
            raise ValueError('park_inner_side_y_m must be finite and nonnegative')
        if self.hold_spot not in HOLD_SPOTS:
            raise ValueError(f'hold_spot must be one of {HOLD_SPOTS}')
        free = (self.free_center_min_m, self.free_grid_m, self.free_replan_s, self.free_escape_replan_s,
                self.free_threat_scale_m, self.free_opp_speed_mps, self.free_side_scale_m, self.free_shield_dist_m,
                self.free_shield_front_deg, self.free_shield_turn_rps, self.hide_range_m, self.hide_pivot_min_m)
        if not all(math.isfinite(v) and v > 0.0 for v in free):
            raise ValueError('free spot distances and times must be finite and positive')
        weights = (self.free_hysteresis, self.free_w_move, self.free_w_line, self.free_line_soft_m,
                   self.free_w_threat, self.free_predict_s, self.free_w_race, self.free_race_safety_s,
                   self.free_w_center_side, self.free_w_path, self.free_path_clear_m,
                   self.free_shield_closing_mps, self.free_shield_center_gain)
        if not all(math.isfinite(v) and v >= 0.0 for v in weights):
            raise ValueError('free spot weights must be finite and nonnegative')
        if self.free_center_min_m >= min(self.inner_sides()) / 2.0 - self.park_line_m:
            raise ValueError('free_center_min_m leaves no spot between the centre and the lines')

    def arena_frame(self) -> Tuple[XY, XY, XY]:
        """(출발 구석 두 탈락선의 교점, 첫째 선 쪽 단위 벡터, 둘째 선 쪽 단위 벡터). 모두 오도메트리.

        0번 대기 자리에서 구석을 보는 방향의 ±45도가 두 탈락선 쪽이고, 대기 자리는 두 선에서 park_line_m씩 떨어져 있다."""
        face = math.radians(self.park_face_odom_deg)
        n1 = (math.cos(face + math.pi / 4.0), math.sin(face + math.pi / 4.0))
        n2 = (math.cos(face - math.pi / 4.0), math.sin(face - math.pi / 4.0))
        corner = (self.park_odom_x_m + self.park_line_m * (n1[0] + n2[0]),
                  self.park_odom_y_m + self.park_line_m * (n1[1] + n2[1]))
        return corner, n1, n2

    def inner_sides(self) -> Tuple[float, float]:
        """(첫째 탈락선 쪽 축의 선~선 거리, 둘째 쪽). arena_frame()의 n1, n2와 같은 순서."""
        return self.park_inner_side_m, self.park_inner_side_y_m or self.park_inner_side_m

    def park_spots(self) -> Tuple[Tuple[XY, float], ...]:
        """네 구석 대기 자리 ((오도메트리 x, y), 구석을 보는 방향 rad). 0번이 출발 칸 옆.

        0번 자리에서 구석을 보는 방향의 ±45도가 두 탈락선 쪽이다. 다른 구석은 그 반대쪽으로
        park_inner_side_m - 2 * park_line_m만큼 떨어져 있고, 그쪽 탈락선을 본다."""
        face = math.radians(self.park_face_odom_deg)
        n1 = (math.cos(face + math.pi / 4.0), math.sin(face + math.pi / 4.0))
        n2 = (math.cos(face - math.pi / 4.0), math.sin(face - math.pi / 4.0))
        side1, side2 = self.inner_sides()
        gap1, gap2 = side1 - 2.0 * self.park_line_m, side2 - 2.0 * self.park_line_m
        spots = []
        for a, b in ((0, 0), (1, 0), (0, 1), (1, 1)):
            x = self.park_odom_x_m - a * gap1 * n1[0] - b * gap2 * n2[0]
            y = self.park_odom_y_m - a * gap1 * n1[1] - b * gap2 * n2[1]
            s1, s2 = 1 - 2 * a, 1 - 2 * b
            spots.append(((x, y), math.atan2(s1 * n1[1] + s2 * n2[1], s1 * n1[0] + s2 * n2[0])))
        return tuple(spots)


def bearing_to(pose, target: XY) -> Tuple[float, float]:
    """오도메트리 목표까지 (거리, 로봇 기준 방위각)."""
    x, y, yaw = pose
    dx, dy = target[0] - x, target[1] - y
    return math.hypot(dx, dy), _wrap(math.atan2(dy, dx) - yaw)


class Behaviors:
    def __init__(self, controller: Mission2Controller, cfg: Optional[BehaviorConfig] = None):
        self.controller = controller
        self.cfg = cfg or BehaviorConfig()
        self._scan_last_yaw: Optional[float] = None
        self._scan_turned = 0.0
        self.scan_done = False
        self.at_park = False
        self.park_source = 'odom'      # 마지막 대기 자리 계산에 쓴 것: odom 또는 lidar
        self._spots = self.cfg.park_spots()
        self.park_index = 0            # 지금 가는 대기 자리 (park_spots 번호)
        self._escape_heading: Optional[float] = None
        # hold_spot: free일 때만. 대기 자리 대신 빈 곳을 고른다
        self.free = FreeSpotPlanner(self.cfg) if self.cfg.hold_spot == 'free' else None
        self.roam_spot = FreeSpotPlanner(self.cfg)   # ROAM 감시 자리 (HOLD 빈 곳과 따로 기억)
        self.launching = False         # 출발 돌진 중
        self._launch_started: Optional[float] = None
        self._launch_origin: Optional[XY] = None

    def reset_park(self) -> None:
        """큐브를 새로 잡았을 때: 출발 칸 옆 자리부터 (free면 빈 곳을 새로 고른다)."""
        self.park_index = 0
        self.at_park = False
        if self.free is not None:
            self.free.reset()

    def choose_park(self, pose, opponents: Sequence[Opponent], mode: str) -> bool:
        """탈출 중에 매 주기 부른다. 돌아갈 자리를 고르고, 갈 수 있는 자리가 있으면 True.

        home: 늘 0번.  farthest_corner: 상대를 지나치지 않는 자리 중 예측 상대 위치에서 가장 먼 곳.
        roam: FSM이 돌아가지 않으므로 고르지 않는다.
        hold_spot: free면 mode와 관계없이 escape()가 고르는 빈 곳으로 돌아가므로 늘 True."""
        if self.free is not None:
            return True
        if mode != 'farthest_corner':
            self.park_index = 0
            return True
        if pose is None:
            return False
        c = self.cfg
        here = (pose[0], pose[1])
        points = [o.xy for o in opponents] + [o.predict(c.park_predict_s) for o in opponents]
        best = None
        for i, (spot, _) in enumerate(self._spots):
            if any(_segment_distance(p, here, spot) < c.park_path_clear_m for p in points):
                continue
            score = min((math.hypot(p[0] - spot[0], p[1] - spot[1]) for p in points), default=math.inf)
            # 상대가 없으면(점수가 모두 무한대) 가까운 자리
            key = (score, -math.hypot(spot[0] - here[0], spot[1] - here[1]))
            if best is None or key > best[0]:
                best = (key, i)
        if best is None:
            return False
        self.park_index = best[1]
        return True

    # --- FSM 담당 ---

    def start_launch(self, now_s: float) -> None:
        """출발 신호에서 부른다. 출발 위치는 첫 launch() 때 오도메트리로 잡는다."""
        self.launching = True
        self._launch_started = now_s
        self._launch_origin = None

    def launch(self, pose, target: XY, now_s: float) -> Optional[Mission2Command]:
        """출발 돌진. 안전 규칙(override)보다 먼저 부르고, 끝났으면 None을 돌려준다.

        중앙 쪽으로 launch_turn_rps까지 돌고, launch_aim_tol_deg 안이면 rush_speed_mps로 달린다.
        탈락선·상대·센서 신선도는 보지 않는다. 오도메트리가 없으면 노드가 그 전에 멈춘다."""
        c = self.cfg
        if not self.launching or pose is None:
            return None
        if self._launch_origin is None:
            self._launch_origin = (pose[0], pose[1])
        moved = math.hypot(pose[0] - self._launch_origin[0], pose[1] - self._launch_origin[1])
        if moved >= c.launch_distance_m or now_s - self._launch_started >= c.launch_timeout_s:
            self.launching = False
            return None
        _, bearing = bearing_to(pose, target)
        turn = max(-c.launch_turn_rps, min(c.launch_turn_rps, c.launch_turn_kp * bearing))
        if abs(bearing) > math.radians(c.launch_aim_tol_deg):
            return Mission2Command('LAUNCH_TURN', 0.0, turn, f'face the centre {math.degrees(bearing):.0f} deg')
        return Mission2Command('LAUNCH', c.rush_speed_mps, turn, f'launch to centre, {moved:.2f} m')

    def rush(self, obs: Mission2Input, pose, target: XY) -> Mission2Command:
        if pose is None:
            return Mission2Command('RUSH_WAIT', 0.0, 0.0, 'odometry missing')
        _, bearing = bearing_to(pose, target)
        return self.controller.drive_toward(obs, bearing, self.cfg.rush_speed_mps,
                                            'RUSH', 'drive to cube at full speed')

    def search_cube(self, pose, last_cube: Optional[XY]) -> Mission2Command:
        if pose is None or last_cube is None:
            return Mission2Command('APPROACH_SEARCH', 0.0, self.cfg.search_turn_rps, 'turn to find cube')
        _, bearing = bearing_to(pose, last_cube)
        turn = math.copysign(self.cfg.search_turn_rps, bearing)
        return Mission2Command('APPROACH_SEARCH', 0.0, turn, 'turn toward last cube position')

    def start_scan(self) -> None:
        self._scan_last_yaw = None
        self._scan_turned = 0.0
        self.scan_done = False

    def scan(self, obs: Mission2Input, pose) -> Mission2Command:
        """제자리에서 한 바퀴. 다 돌거나 돌 자리가 없으면 scan_done이 True가 된다."""
        c = self.controller.cfg
        if pose is None:
            self.scan_done = True
            return Mission2Command('SCAN_ABORT', 0.0, 0.0, 'odometry missing')
        if min(obs.clearances_m) < c.rotation_clearance_m:
            self.scan_done = True
            return Mission2Command('SCAN_ABORT', 0.0, 0.0, 'too close to something to spin')
        yaw = pose[2]
        if self._scan_last_yaw is not None:
            self._scan_turned += abs(_wrap(yaw - self._scan_last_yaw))
        self._scan_last_yaw = yaw
        if self._scan_turned >= 2.0 * math.pi:
            self.scan_done = True
            return Mission2Command('SCAN_DONE', 0.0, 0.0, 'full turn complete')
        return Mission2Command('SCAN', 0.0, self.cfg.scan_turn_rps,
                               f'360 scan {math.degrees(self._scan_turned):.0f} deg')

    def park_target(self, obs: Mission2Input, pose):
        """대기 자리를 로봇 기준 ((전방, 좌측), 바라볼 방위각)으로 돌려준다."""
        c = self.cfg
        if self.free is not None and self.free.goal is not None:
            # 빈 곳은 경기장 안쪽이라 가까운 두 탈락선으로 자리를 맞출 수 없다. 오도메트리로만 간다
            spot, spot_face = self.free.goal, self.free.face(self.free.goal)
        else:
            spot, spot_face = self._spots[self.park_index]
        distance, bearing = bearing_to(pose, spot)
        target = (distance * math.cos(bearing), distance * math.sin(bearing))
        face = _wrap(spot_face - pose[2])
        self.park_source = 'odom' if self.free is None else 'free'
        if self.free is None and distance <= c.park_lidar_refine_m and obs.boundary_all_round:
            pair = _corner_lines(obs.boundary_lines, c.park_lidar_refine_m + c.park_line_m)
            if pair is not None:
                (d1, b1), (d2, b2) = pair
                target = ((d1 - c.park_line_m) * math.cos(b1) + (d2 - c.park_line_m) * math.cos(b2),
                          (d1 - c.park_line_m) * math.sin(b1) + (d2 - c.park_line_m) * math.sin(b2))
                face = math.atan2(math.sin(b1) + math.sin(b2), math.cos(b1) + math.cos(b2))
                self.park_source = 'lidar'
        return target, face

    def _update_at_park(self, remaining: float) -> None:
        self.at_park = remaining <= (self.cfg.park_leave_m if self.at_park else self.cfg.park_tol_m)

    def _replan_free(self, obs: Mission2Input, pose, opponents: Sequence[Opponent], period_s: float, speed: float):
        if self.free is not None:
            self.free.update(obs.now_s, pose, opponents, period_s, speed, self.controller.cfg.max_turn_rps)

    def return_to_park(self, obs: Mission2Input, pose, opponents: Sequence[Opponent] = ()) -> Mission2Command:
        """대기 자리로 곧게 간다. 대기 자리는 두 탈락선에서 park_line_m 안쪽이고 지금 자리도 탈락선에서 떨어져 있으므로
        (EDGE_ESCAPE가 보장) 그 사이 직선은 탈락선에 더 가까워지지 않는다. 그래서 탈락선 쪽 방향 금지를 쓰지 않는다.
        hold_spot: free면 free_replan_s마다 빈 곳을 다시 고른다 (빈 곳 후보도 두 탈락선에서 park_line_m 안쪽이다)."""
        if pose is None:
            return Mission2Command('RETURN_WAIT', 0.0, 0.0, 'odometry missing')
        self._replan_free(obs, pose, opponents, self.cfg.free_replan_s, self.cfg.return_speed_mps)
        cc = self.controller.cfg
        (tx, ty), _ = self.park_target(obs, pose)
        remaining = math.hypot(tx, ty)
        self._update_at_park(remaining)
        if self.at_park:
            return Mission2Command('RETURN_ARRIVED', 0.0, 0.0, f'at park spot ({self.park_source})')
        bearing = math.atan2(ty, tx)
        turn = max(-cc.max_turn_rps, min(cc.max_turn_rps, cc.heading_kp * bearing))
        if abs(bearing) > cc.pivot_angle_rad:
            return Mission2Command('RETURN', 0.0, turn, 'turn toward park spot')
        clearance = obs.clearances_m[int(round(bearing / (math.pi / 4.0))) % 8]
        if clearance < cc.obstacle_stop_m + cc.clearance_margin_m:
            return Mission2Command('RETURN_BLOCKED', 0.0, 0.0, 'something between us and the park spot')
        scale = min(1.0, max(0.0, (clearance - cc.obstacle_stop_m) / cc.speed_clearance_m))
        speed = min(self.cfg.return_speed_mps, self.cfg.return_kp * remaining) * scale
        return Mission2Command('RETURN', speed, turn, f'drive to park spot {remaining:.2f} m ({self.park_source})')

    def park(self, obs: Mission2Input, pose, opponents: Sequence[Opponent] = ()) -> Mission2Command:
        """대기 자리에서 구석을 보고 선다. 밀려나면 at_park가 False가 되어 FSM이 RETURN으로 보낸다.
        hold_spot: free면 중앙 반대쪽을 보고 서고, 더 나은 빈 곳이 생기면 at_park가 False가 되어 그리로 옮긴다."""
        if pose is None:
            return Mission2Command('PARK_WAIT', 0.0, 0.0, 'odometry missing')
        self._replan_free(obs, pose, opponents, self.cfg.free_replan_s, self.cfg.return_speed_mps)
        (tx, ty), face = self.park_target(obs, pose)
        self._update_at_park(math.hypot(tx, ty))
        if not self.at_park:
            return Mission2Command('PARK_LEFT', 0.0, 0.0, 'pushed off the park spot')
        hide = self._hide_heading(pose, opponents)
        if hide is not None:
            face = _wrap(hide[0] - pose[2])     # 가까운 상대에게 등을 돌려 큐브를 감춘다
        if abs(face) <= math.radians(self.cfg.park_yaw_tol_deg):
            return Mission2Command('PARK_WAIT', 0.0, 0.0, f'facing the corner ({self.park_source})')
        cc = self.controller.cfg
        turn = max(-self.cfg.park_turn_rps, min(self.cfg.park_turn_rps, cc.heading_kp * face))
        return Mission2Command('PARK_TURN', 0.0, turn, 'turn to face the corner')

    # --- 자율주행 담당 팀원 (임시 동작) ---

    def escape(self, obs: Mission2Input, pose, opponents: Sequence[Opponent]) -> Mission2Command:
        """TODO(자율주행): 큐브를 든 채 다가오는 상대에게서 탈출 (fsm.md 4절). 지금 것은 임시 동작이다.

        opponents는 tracker.py의 확정된 상대 (오도메트리 위치·속도, predict(dt)로 예측).
        escape_directions개 방향마다 escape_predict_s 뒤 내 위치를 셈해
          점수 = 예측 상대 위치까지 최소 거리 - escape_line_weight × (탈락선 escape_line_keep_m 안으로 들어간 깊이)
        가 가장 큰 쪽으로 간다. 그냥 반대쪽으로 도망치면 벽(탈락선) 쪽으로 몰려 밀려 나가기 때문이다 (hold_sim.py).
        그 방향이 뒤쪽이면 제자리에서 돌지 않고 후진한다. 도는 동안 붙잡히기 때문이다.
        노드는 ESCAPE 중 AVOID를 끈다 (avoid_suppressed). EDGE_ESCAPE는 그대로 먼저다.
        """
        self.at_park = False
        c = self.cfg
        cc = self.controller.cfg
        if self.free is not None:
            return self._escape_free(obs, pose, opponents)
        if pose is None or not opponents:
            self._escape_heading = None
            return Mission2Command('ESCAPE_WAIT', 0.0, 0.0, 'no opponent seen')
        h = c.escape_predict_s
        future = [o.predict(h) for o in opponents]
        if min(math.hypot(f[0] - pose[0], f[1] - pose[1]) for f in future) > c.escape_flee_m:
            return Mission2Command('ESCAPE_WAIT', 0.0, 0.0, 'opponents far')
        lines = list(obs.boundary_lines) or [(float(obs.boundary_distance_m), float(obs.boundary_bearing_rad))]
        travel = c.escape_speed_mps * h
        best = None
        for k in range(c.escape_directions):
            rel = _wrap(2.0 * math.pi * k / c.escape_directions)
            sector = int(round(rel / (math.pi / 4.0))) % 8
            clearance = obs.clearances_m[sector]
            if clearance < cc.obstacle_stop_m + cc.clearance_margin_m:
                continue
            step = min(travel, clearance - cc.obstacle_stop_m)
            heading = pose[2] + rel
            q = (pose[0] + step * math.cos(heading), pose[1] + step * math.sin(heading))
            gap = min(math.hypot(f[0] - q[0], f[1] - q[1]) for f in future)
            line = min(d - step * math.cos(rel - b) for d, b in lines)
            score = gap - c.escape_line_weight * max(0.0, c.escape_line_keep_m - line)
            # 지난번 방향(오도메트리 기준)은 조금 더 쳐준다. 비슷한 두 방향 사이를 오가며 제자리걸음하지 않게
            if self._escape_heading is not None and abs(_wrap(heading - self._escape_heading)) < math.pi / c.escape_directions:
                score += c.escape_keep_bonus_m
            if best is None or score > best[0]:
                best = (score, rel, clearance)
        if best is None:
            self._escape_heading = None
            return Mission2Command('ESCAPE_BLOCKED', 0.0, 0.0, 'no clear direction')
        _, rel, clearance = best
        self._escape_heading = _wrap(pose[2] + rel)
        backward = abs(rel) > math.pi / 2.0
        error = _wrap(rel + math.pi) if backward else rel
        turn = max(-cc.max_turn_rps, min(cc.max_turn_rps, cc.heading_kp * error))
        scale = min(1.0, max(0.0, (clearance - cc.obstacle_stop_m) / cc.speed_clearance_m))
        speed = c.escape_speed_mps * scale * max(0.0, math.cos(error))
        return Mission2Command('ESCAPE_BACK' if backward else 'ESCAPE_FLEE', -speed if backward else speed, turn,
                               f'placeholder: away from opponents, {math.degrees(rel):.0f} deg')

    def _escape_free(self, obs: Mission2Input, pose, opponents: Sequence[Opponent]) -> Mission2Command:
        """hold_spot: free의 탈출. free_escape_replan_s마다 빈 곳을 다시 골라 escape_speed로 간다.

        상대가 다가오면 그 근처 점의 비용이 올라 목표가 바뀐다. 비용에 "상대보다 바깥쪽 감점"이 있어
        상대 반대쪽(구석)이 아니라 상대 옆으로 비켜 안쪽으로 빠진다. 목표가 뒤쪽이면 제자리에서 돌지 않고 후진한다
        (도는 동안 멈춰 있어 밀려 나갔다, 위 escape() 설명)."""
        c = self.cfg
        cc = self.controller.cfg
        if pose is None:
            return Mission2Command('ESCAPE_WAIT', 0.0, 0.0, 'odometry missing')
        self._replan_free(obs, pose, opponents, c.free_escape_replan_s, c.escape_speed_mps)
        shield = self._shield_heading(pose, opponents)
        shield_from = None
        if shield is not None:
            o = self._shield_opponent(pose, opponents)
            shield_from = _wrap(math.atan2(o.y - pose[1], o.x - pose[0]) - pose[2])   # 상대의 로봇 기준 방위
            # 곧 부딪힐 상대: 상대 반대쪽과 중앙 쪽을 더한 방향으로 바로 비킨다 (목표점을 고를 겨를이 없다)
            distance, rel = math.inf, _wrap(shield - pose[2])
            phase, reason = 'ESCAPE_SHIELD', 'opponent about to hit; away and toward the centre'
        else:
            distance, rel = bearing_to(pose, self.free.goal)
            hide = self._hide_heading(pose, opponents)
            if distance <= c.park_tol_m:
                if hide is not None:
                    error = _wrap(hide[0] - pose[2])
                    if abs(error) > math.radians(c.park_yaw_tol_deg):
                        turn = max(-c.free_shield_turn_rps, min(c.free_shield_turn_rps, cc.heading_kp * error))
                        return Mission2Command('ESCAPE_HIDE', 0.0, turn, 'turn our back to the nearest opponent')
                return Mission2Command('ESCAPE_HOLD', 0.0, 0.0, 'at the freest spot')
            phase, reason = 'ESCAPE_FREE', f'to free spot {distance:.2f} m'
            if hide is not None and abs(rel) > math.pi / 2.0 and hide[1] > c.hide_pivot_min_m:
                # 후진하면 큐브를 상대 쪽으로 내민다. 아직 멀면 돌아서 앞으로 간다
                turn = max(-c.free_shield_turn_rps, min(c.free_shield_turn_rps, cc.heading_kp * rel))
                return Mission2Command('ESCAPE_FREE_TURN', 0.0, turn, 'turn to drive forward with the cube hidden')
        backward = abs(rel) > math.pi / 2.0
        travel = _wrap(rel + math.pi) if backward else rel
        clearance = obs.clearances_m[int(round(rel / (math.pi / 4.0))) % 8]
        if clearance < cc.obstacle_stop_m + cc.clearance_margin_m:
            return Mission2Command('ESCAPE_BLOCKED', 0.0, 0.0, 'something between us and the free spot')
        turn = max(-cc.max_turn_rps, min(cc.max_turn_rps, cc.heading_kp * travel))
        scale = min(1.0, max(0.0, (clearance - cc.obstacle_stop_m) / cc.speed_clearance_m))
        if backward and shield_from is not None and abs(shield_from) < math.radians(c.free_shield_front_deg):
            # 상대가 큐브 쪽에 있다: 후진하면서 앞을 상대 반대쪽으로 돌려 큐브가 상대에게서 돌아서게 한다
            turn = -math.copysign(c.free_shield_turn_rps, shield_from)
            return Mission2Command('ESCAPE_SHIELD_BACK_TURN', -c.escape_speed_mps * scale, turn,
                                   f'{reason}; turn the cube away from it ({math.degrees(shield_from):.0f} deg)')
        speed = min(c.escape_speed_mps, c.return_kp * distance) * scale * max(0.0, math.cos(travel))
        return Mission2Command(phase + ('_BACK' if backward else ''), -speed if backward else speed, turn,
                               f'{reason}, {math.degrees(rel):.0f} deg')

    def _shield_heading(self, pose, opponents: Sequence[Opponent]) -> Optional[float]:
        """free_shield_dist_m 안에서 free_shield_closing_mps보다 빠르게 다가오는 가장 가까운 상대가 있으면
        (상대 반대쪽 단위 벡터 + free_shield_center_gain × 중앙 쪽 단위 벡터)의 방향 (오도메트리 rad). 없으면 None."""
        c = self.cfg
        here = (pose[0], pose[1])
        o = self._shield_opponent(pose, opponents)
        if o is None:
            return None
        d = math.hypot(here[0] - o.x, here[1] - o.y)
        threat = (d, (here[0] - o.x) / max(d, 1e-6), (here[1] - o.y) / max(d, 1e-6))
        cx, cy = self.free.center[0] - here[0], self.free.center[1] - here[1]
        cn = math.hypot(cx, cy) or 1.0
        return math.atan2(threat[2] + c.free_shield_center_gain * cy / cn,
                          threat[1] + c.free_shield_center_gain * cx / cn)

    def _hide_heading(self, pose, opponents: Sequence[Opponent]):
        """hide_range_m 안의 가장 가까운 상대에게 등을 돌리는 방향 (오도메트리 rad, 그 상대까지 거리). 없으면 None."""
        c = self.cfg
        if not c.hide_enabled or pose is None:
            return None
        best = None
        for o in opponents:
            d = math.hypot(pose[0] - o.x, pose[1] - o.y)
            if d < c.hide_range_m and (best is None or d < best[1]):
                best = (math.atan2(pose[1] - o.y, pose[0] - o.x), d)
        return best

    def _shield_opponent(self, pose, opponents: Sequence[Opponent]) -> Optional[Opponent]:
        """free_shield_dist_m 안에서 free_shield_closing_mps보다 빠르게 다가오는 가장 가까운 상대. 없으면 None."""
        c = self.cfg
        here = (pose[0], pose[1])
        best = None
        for o in opponents:
            d = math.hypot(here[0] - o.x, here[1] - o.y)
            if d < c.free_shield_dist_m and o.closing_speed(here) > c.free_shield_closing_mps:
                if best is None or d < best[0]:
                    best = (d, o)
        return None if best is None else best[1]

    def roam(self, obs: Mission2Input, pose, center: XY, opponents: Sequence[Opponent] = (),
             watch: Optional[XY] = None) -> Mission2Command:
        """큐브가 없을 때. watch(마지막으로 본 큐브, 없으면 center)에서 roam_watch_m 떨어진 빈 곳으로 가서
        watch 쪽을 바라본다. 카메라에 큐브가 다시 들어오면 FSM이 APPROACH로 보낸다.
        감시 자리는 roam_replan_s마다 다시 고르고, 상대가 오면 그 근처 점의 비용이 올라 다른 자리로 옮긴다."""
        if pose is None:
            return Mission2Command('ROAM_WAIT', 0.0, 0.0, 'odometry missing')
        c = self.cfg
        cc = self.controller.cfg
        target = watch or center
        goal = self.roam_spot.update(obs.now_s, pose, opponents, c.roam_replan_s, c.roam_speed_mps,
                                     cc.max_turn_rps, watch=target)
        distance, bearing = bearing_to(pose, goal)
        if distance > 2.0 * c.park_tol_m:
            turn = max(-cc.max_turn_rps, min(cc.max_turn_rps, cc.heading_kp * bearing))
            if abs(bearing) > cc.pivot_angle_rad:
                return Mission2Command('ROAM_TURN', 0.0, turn, 'turn toward watch spot')
            clearance = obs.clearances_m[int(round(bearing / (math.pi / 4.0))) % 8]
            if clearance < cc.obstacle_stop_m + cc.clearance_margin_m:
                return Mission2Command('ROAM_BLOCKED', 0.0, 0.0, 'something between us and the watch spot')
            scale = min(1.0, max(0.0, (clearance - cc.obstacle_stop_m) / cc.speed_clearance_m))
            speed = min(c.roam_speed_mps, c.return_kp * distance) * scale
            return Mission2Command('ROAM_MOVE', speed, turn, f'to watch spot {distance:.2f} m')
        _, look = bearing_to(pose, target)
        turn = max(-c.roam_turn_rps, min(c.roam_turn_rps, cc.heading_kp * look))
        if abs(look) < math.radians(5.0):
            turn = 0.0
        return Mission2Command('ROAM_WATCH', 0.0, turn, 'watching for the cube')


def _segment_distance(p: XY, a: XY, b: XY) -> float:
    """점 p에서 선분 ab까지 거리."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    length2 = dx * dx + dy * dy
    t = 0.0 if length2 < 1e-12 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / length2))
    return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)


def _corner_lines(lines, max_distance: float):
    """가까운 순으로 서로 수직인 탈락선 두 개 (출발 칸 구석). 없으면 None.
    lines에는 카메라 경계점이 섞일 수 있어 가장 가까운 두 개가 아니라 수직인 쌍을 찾는다."""
    near = sorted(line for line in lines if line[0] <= max_distance)
    for i, a in enumerate(near):
        for b in near[i + 1:]:
            if abs(math.cos(a[1] - b[1])) < 0.3:
                return a, b
    return None


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))
