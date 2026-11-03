"""Fail-safe Mission 2 strategy core (ROS independent).

The controller consumes normalized sensor summaries rather than ROS messages so
that strategy decisions can be tested independently. A caller must provide fresh
LiDAR clearances, a fresh estimate of the nearest elimination boundary, cube
observations, and debounced possession state. Missing safety data always stops.

This module is not wired into drive_node yet: the repository does not currently
provide a yellow-line/boundary estimator or a Mission 2 runtime state machine.
"""
from dataclasses import dataclass
import math
from typing import Optional, Tuple


# Eight LiDAR sectors, counter-clockwise from robot-forward (0, 45, ..., 315 deg).
SECTOR_ANGLES = tuple(i * math.pi / 4.0 for i in range(8))


def sector_clearances(ranges, angle_min, angle_increment, range_min, range_max,
                      scan_yaw_deg=180.0, scan_direction=-1.0, self_filter_range=0.12):
    """Reduce a LaserScan to eight robot-frame sectors; unknown sectors are blocked."""
    sectors = [[] for _ in range(8)]
    lower = max(float(range_min), float(self_filter_range))
    for i, raw in enumerate(ranges):
        distance = float(raw)
        if not math.isfinite(distance) or not lower <= distance <= float(range_max):
            continue
        angle = math.radians(scan_yaw_deg) + scan_direction * (
            float(angle_min) + i * float(angle_increment)
        )
        angle = math.atan2(math.sin(angle), math.cos(angle))
        index = int(math.floor((angle + math.pi / 8.0) / (math.pi / 4.0))) % 8
        sectors[index].append(distance)
    return tuple(min(values) if values else 0.0 for values in sectors)


@dataclass
class Mission2Config:
    match_duration_s: float = 300.0
    scan_max_age_s: float = 0.5
    boundary_max_age_s: float = 0.25
    cube_max_age_s: float = 0.5
    cube_min_confidence: float = 0.6
    opponent_max_age_s: float = 0.5
    opponent_min_confidence: float = 0.75
    expected_opponents: int = 3
    opponent_standoff_m: float = 0.45
    opponent_challenge_speed_mps: float = 0.05
    rotation_clearance_m: float = 0.35
    edge_danger_m: float = 0.35
    edge_recover_m: float = 0.55
    obstacle_stop_m: float = 0.28
    clearance_margin_m: float = 0.08
    speed_clearance_m: float = 0.6
    engage_distance_m: float = 1.2
    capture_distance_m: float = 0.24
    capture_wait_s: float = 1.2
    capture_retry_limit: int = 2
    capture_backoff_s: float = 0.5
    capture_failure_pause_s: float = 2.0
    max_speed_mps: float = 0.12
    approach_speed_mps: float = 0.08
    escape_speed_mps: float = 0.08
    search_turn_rps: float = 0.35
    defend_turn_rps: float = 0.25
    heading_kp: float = 1.5
    max_turn_rps: float = 0.8
    pivot_angle_rad: float = math.radians(35.0)
    stuck_timeout_s: float = 2.0
    stuck_distance_m: float = 0.025
    stuck_yaw_rad: float = 0.2
    recovery_duration_s: float = 0.8
    recovery_speed_mps: float = 0.06
    # LiDAR centre range at which a non-wall object triggers avoidance, and where it ends.
    avoid_start_m: float = 0.6
    avoid_clear_m: float = 0.7
    avoid_speed_mps: float = 0.22
    avoid_turn_rps: float = 1.5
    # True면 AVOID는 다가오는 물체만 피한다 (node가 tracker.avoid_flags로 고른 avoid_threats).
    # 멈춰 있거나 멀어지는 로봇은 피하지 않고 장애물로만 다룬다. EDGE_ESCAPE는 계속 모든 물체를 본다
    avoid_approaching_only: bool = False
    avoid_closing_mps: float = 0.1       # 이보다 빠르게 다가와야 "다가옴"
    avoid_match_m: float = 0.35          # LiDAR 물체와 추적 상대를 같은 것으로 보는 거리

    def __post_init__(self):
        positive = (
            self.match_duration_s, self.scan_max_age_s, self.boundary_max_age_s,
            self.cube_max_age_s, self.obstacle_stop_m, self.engage_distance_m,
            self.opponent_max_age_s, self.opponent_standoff_m, self.rotation_clearance_m,
            self.capture_wait_s, self.capture_backoff_s, self.capture_failure_pause_s,
            self.speed_clearance_m, self.stuck_timeout_s,
            self.recovery_duration_s, self.avoid_start_m, self.avoid_speed_mps,
            self.avoid_turn_rps, self.avoid_match_m,
        )
        if not all(math.isfinite(x) and x > 0.0 for x in positive):
            raise ValueError("duration, age, and stopping parameters must be finite and positive")
        nonnegative = (self.edge_danger_m, self.edge_recover_m, self.clearance_margin_m,
                      self.capture_distance_m, self.max_speed_mps, self.approach_speed_mps,
                      self.escape_speed_mps, self.search_turn_rps, self.defend_turn_rps,
                      self.opponent_challenge_speed_mps,
                      self.heading_kp, self.max_turn_rps, self.pivot_angle_rad,
                      self.stuck_distance_m, self.stuck_yaw_rad, self.recovery_speed_mps)
        if not all(math.isfinite(x) and x >= 0.0 for x in nonnegative):
            raise ValueError("speed, distance, and gain parameters must be finite and nonnegative")
        if self.avoid_clear_m < self.avoid_start_m:
            raise ValueError("avoid_clear_m must be >= avoid_start_m")
        if self.edge_recover_m < self.edge_danger_m:
            raise ValueError("edge_recover_m must be >= edge_danger_m")
        if self.capture_distance_m >= self.engage_distance_m:
            raise ValueError("capture_distance_m must be < engage_distance_m")
        if self.capture_retry_limit < 0:
            raise ValueError("capture_retry_limit must be nonnegative")
        if self.expected_opponents < 1:
            raise ValueError("expected_opponents must be positive")


@dataclass
class Mission2Input:
    """Sensor snapshot at `now_s`.

    `boundary_valid` means the boundary estimate is trustworthy, including when
    a calibrated inside-field estimate says the nearest boundary is far away.
    `boundary_bearing_rad` points from the robot toward the nearest elimination
    boundary. Clearances are distances in the eight sectors described above.
    `possession` must be debounced by the gripper layer: True/False/None.
    """

    now_s: float
    enabled: bool
    scan_age_s: float
    clearances_m: Tuple[float, ...]
    boundary_valid: bool
    boundary_age_s: float
    boundary_distance_m: Optional[float]
    boundary_bearing_rad: Optional[float]
    cube_age_s: float = math.inf
    cube_range_m: Optional[float] = None
    cube_bearing_rad: Optional[float] = None
    cube_confidence: float = 0.0
    possession: Optional[bool] = None
    pose_xy_m: Optional[Tuple[float, float]] = None
    pose_yaw_rad: Optional[float] = None
    opponents: Tuple["OpponentTrack", ...] = ()
    # Non-wall objects as (range_m, bearing_rad) from the LiDAR centre.
    threats: Tuple[Tuple[float, float], ...] = ()
    # True when the boundary is known in every direction, not only in camera view.
    boundary_all_round: bool = False
    # (distance_m, bearing_rad) of every known line. Empty means only the nearest one is known.
    boundary_lines: Tuple[Tuple[float, float], ...] = ()
    # True while committed to a cube close enough that backing off would lose it.
    avoid_suppressed: bool = False
    # Objects AVOID reacts to, same form as threats. None means all threats (avoid_approaching_only off).
    avoid_threats: Optional[Tuple[Tuple[float, float], ...]] = None


@dataclass(frozen=True)
class OpponentTrack:
    """One locally observed robot; has_cube is only set by a validated classifier."""

    range_m: float
    bearing_rad: float
    confidence: float
    age_s: float
    has_cube: Optional[bool] = None
    track_id: Optional[str] = None


@dataclass(frozen=True)
class Mission2Command:
    phase: str
    linear_mps: float
    angular_rps: float
    reason: str


class Mission2Controller:
    """Conservative seek/secure/defend controller with edge and sensor fallbacks."""

    def __init__(self, cfg: Optional[Mission2Config] = None):
        self.cfg = cfg or Mission2Config()
        self.started_at: Optional[float] = None
        self._last_pose: Optional[Tuple[float, float]] = None
        self._last_yaw: Optional[float] = None
        self._last_progress_at: Optional[float] = None
        self._recover_until = 0.0
        self._capture_started_at: Optional[float] = None
        self._capture_bearing = 0.0
        self._capture_retries = 0
        self._capture_failed_until = 0.0
        self._backoff_until = 0.0
        self._recovery_attempts = 0
        self._search_sign = 1.0
        self._avoiding = False
        self.ownership_state = "UNKNOWN"

    def start_match(self, now_s: float) -> None:
        """경기 시간을 출발 신호부터 센다. 부르지 않으면 override()가 처음 불린 때부터 센다."""
        self.started_at = now_s

    def reset(self) -> None:
        self.started_at = None
        self._last_pose = None
        self._last_yaw = None
        self._last_progress_at = None
        self._recover_until = 0.0
        self._capture_started_at = None
        self._capture_bearing = 0.0
        self._capture_retries = 0
        self._capture_failed_until = 0.0
        self._backoff_until = 0.0
        self._recovery_attempts = 0
        self._search_sign = 1.0
        self._avoiding = False
        self.ownership_state = "UNKNOWN"

    def override(self, obs: Mission2Input) -> Optional[Mission2Command]:
        """Safety rules checked before any FSM state, in priority order.

        SAFE_STOP (invalid time, stale LiDAR or boundary) > EDGE_ESCAPE > AVOID.
        Also IDLE when disabled and FINISHED after the match timer. Returns None
        when no rule applies, so the caller runs the current state's behavior.
        """
        c = self.cfg
        if not self._finite(obs.now_s):
            return self._stop("SAFE_STOP", "invalid controller timestamp")
        if not obs.enabled:
            self.reset()
            return self._stop("IDLE", "mission disabled")
        if self.started_at is None:
            self.started_at = obs.now_s
        if obs.now_s - self.started_at >= c.match_duration_s:
            return self._stop("FINISHED", "match timer expired")
        if not self._valid_scan(obs):
            return self._stop("SAFE_STOP", "LiDAR data missing, stale, or malformed")
        if not self._valid_boundary(obs):
            return self._stop("SAFE_STOP", "boundary estimate missing or stale")

        # Edge avoidance takes priority over chasing or defending the cube.
        edge_distance = float(obs.boundary_distance_m)
        if edge_distance <= c.edge_danger_m:
            return self._escape_edge(obs)
        if self._should_avoid(obs):
            return self._avoid(obs)
        return None

    def drive_toward(self, obs: Mission2Input, desired: float, speed: float,
                     phase: str, reason: str) -> Mission2Command:
        """Head for a robot-frame bearing through a clear sector, at up to `speed`.

        Unlike the seek/approach paths this is not capped by max_speed_mps, so
        RUSH can use the full drive speed. Slows near obstacles and stops when
        every sector toward the goal is blocked.
        """
        c = self.cfg
        heading, clearance = self._safe_heading(obs, desired)
        if heading is None:
            return self._stop(phase + "_BLOCKED", "no clear sector toward goal")
        error = self._wrap(heading)
        turn = self._clamp(c.heading_kp * error, c.max_turn_rps)
        if abs(error) > c.pivot_angle_rad:
            return Mission2Command(phase, 0.0, turn, reason + "; rotate first")
        scale = min(1.0, max(0.0, (clearance - c.obstacle_stop_m) / c.speed_clearance_m))
        return Mission2Command(phase, speed * scale, turn, reason)

    def step(self, obs: Mission2Input) -> Mission2Command:
        """Return one bounded command; all sensor loss paths fail stopped."""
        c = self.cfg
        command = self.override(obs)
        if command is not None:
            return command

        if obs.possession is not None and not isinstance(obs.possession, bool):
            return self._stop("VERIFY", "malformed possession state; hold position")
        if obs.possession is None:
            self.ownership_state = "UNKNOWN"
            return self._stop("VERIFY", "possession state unknown; hold position")
        opponents = self._fresh_opponents(obs)
        carriers = [track for track in opponents if track.has_cube is True]
        if obs.possession and carriers:
            self.ownership_state = "CONTESTED"
            return self._stop("OWNERSHIP_CONFLICT", "gripper and opponent both report the cube; hold and re-verify")
        if len(carriers) > 1:
            self.ownership_state = "CONTESTED"
            return self._stop("OWNERSHIP_CONFLICT", "multiple opponents report cube possession")
        if obs.possession:
            self.ownership_state = "OUR_SECURED"
        elif carriers:
            self.ownership_state = "OPPONENT_SECURED"
        elif len({track.track_id for track in opponents
                  if track.track_id and track.has_cube is False}) >= c.expected_opponents:
            self.ownership_state = "FREE"
        else:
            self.ownership_state = "UNKNOWN"
        if obs.possession:
            self._capture_started_at = None
            self._capture_retries = 0
            self._capture_failed_until = 0.0
            self._backoff_until = 0.0
            self._update_progress(obs, moving=False)
            nearest_opponent = min(opponents, key=lambda track: track.range_m) if opponents else None
            if nearest_opponent is not None:
                if min(obs.clearances_m) < c.rotation_clearance_m:
                    return self._stop("DEFEND_HOLD", "nearby robots; avoid rotating into them")
                turn = self._clamp(c.heading_kp * nearest_opponent.bearing_rad, c.defend_turn_rps)
                return Mission2Command("DEFEND", 0.0, turn, "cube secured; face nearest opponent")
            return self._stop("DEFEND", "cube secured; hold position")

        if carriers:
            carrier = min(carriers, key=lambda track: track.range_m)
            if carrier.range_m <= c.opponent_standoff_m:
                return self._stop("OPPONENT_HOLD", "opponent has cube nearby; avoid direct contact")
            heading, clearance = self._safe_heading(obs, carrier.bearing_rad)
            if heading is None:
                return self._stop("OPPONENT_BLOCKED", "no safe corridor toward observed cube carrier")
            return self._heading_command("OPPONENT_CHALLENGE", heading,
                                         c.opponent_challenge_speed_mps, clearance,
                                         "approach only to safe standoff; do not ram")

        if self._recover_until > 0.0:
            if obs.now_s < self._recover_until:
                return self._recover(obs)
            self._recover_until = 0.0
            self._last_pose = obs.pose_xy_m
            self._last_yaw = obs.pose_yaw_rad if self._finite(obs.pose_yaw_rad) else None
            self._last_progress_at = obs.now_s
            return self._stop("RECOVERY_PAUSE", "recovery pulse complete; reassess sensors")

        if self._backoff_until > 0.0:
            if obs.now_s < self._backoff_until:
                heading, clearance = self._safe_heading(obs, self._wrap(self._capture_bearing + math.pi))
                if heading is None:
                    return self._stop("CAPTURE_STOP", "capture retry backoff blocked")
                return self._heading_command("CAPTURE_BACKOFF", heading, c.recovery_speed_mps,
                                             clearance, "capture was not confirmed; create space")
            self._backoff_until = 0.0

        if self._capture_failed_until > obs.now_s:
            return self._stop("CAPTURE_FAILED", "retry pause; do not keep pushing the cube")
        if self._capture_failed_until > 0.0:
            self._capture_failed_until = 0.0
            self._capture_retries = 0

        if (self._cube_is_fresh(obs)
                and float(obs.cube_range_m) <= c.capture_distance_m):
            return self._approach_cube(obs)

        if self._stuck(obs):
            return self._recover(obs)

        if self._cube_is_fresh(obs) and float(obs.cube_range_m) <= c.engage_distance_m:
            return self._approach_cube(obs)

        self._capture_started_at = None
        self._update_progress(obs, moving=False)
        if min(obs.clearances_m) < c.rotation_clearance_m:
            return self._stop("CROWD_HOLD", "nearby robots or obstacles; do not spin in place")
        self._search_sign = self._choose_search_turn(obs)
        return Mission2Command("SEEK", 0.0, self._search_sign * c.search_turn_rps,
                               "cube not reliably visible; scan while stationary")

    def _valid_scan(self, obs: Mission2Input) -> bool:
        try:
            return (self._finite(obs.scan_age_s) and 0.0 <= obs.scan_age_s <= self.cfg.scan_max_age_s
                and len(obs.clearances_m) == 8
                and all(self._finite(x) and x >= 0.0 for x in obs.clearances_m))
        except (TypeError, ValueError):
            return False

    def _valid_boundary(self, obs: Mission2Input) -> bool:
        return (obs.boundary_valid and self._finite(obs.boundary_age_s)
            and 0.0 <= obs.boundary_age_s <= self.cfg.boundary_max_age_s
            and self._finite(obs.boundary_distance_m) and obs.boundary_distance_m >= 0.0
            and self._finite(obs.boundary_bearing_rad))

    def _cube_is_fresh(self, obs: Mission2Input) -> bool:
        return (self._finite(obs.cube_range_m) and obs.cube_range_m >= 0.0
            and self._finite(obs.cube_bearing_rad)
            and self._finite(obs.cube_age_s) and 0.0 <= obs.cube_age_s <= self.cfg.cube_max_age_s
            and self._finite(obs.cube_confidence)
                and obs.cube_confidence >= self.cfg.cube_min_confidence)

    def _fresh_opponents(self, obs: Mission2Input):
        tracks = []
        seen_ids = set()
        if not isinstance(obs.opponents, (tuple, list)):
            return tracks
        for track in obs.opponents:
            if (isinstance(track, OpponentTrack)
                    and self._finite(track.range_m) and track.range_m >= 0.0
                    and self._finite(track.bearing_rad)
                    and self._finite(track.confidence)
                    and track.confidence >= self.cfg.opponent_min_confidence
                    and self._finite(track.age_s)
                    and 0.0 <= track.age_s <= self.cfg.opponent_max_age_s
                    and (track.has_cube is None or isinstance(track.has_cube, bool))
                    and (track.track_id is None or isinstance(track.track_id, str))):
                if track.track_id and track.track_id in seen_ids:
                    continue
                if track.track_id:
                    seen_ids.add(track.track_id)
                tracks.append(track)
        return tracks

    def _near_lines(self, obs: Mission2Input):
        near = [line for line in obs.boundary_lines if line[0] <= self.cfg.edge_recover_m]
        return near or [(float(obs.boundary_distance_m), float(obs.boundary_bearing_rad))]

    def _inward(self, lines) -> float:
        """Direction away from the given lines, weighted toward the closest."""
        x = sum(-math.cos(b) / max(d, 0.05) for d, b in lines)
        y = sum(-math.sin(b) / max(d, 0.05) for d, b in lines)
        return math.atan2(y, x)

    def _escape_edge(self, obs: Mission2Input) -> Mission2Command:
        c = self.cfg
        lines = self._near_lines(obs)
        inward = self._inward(lines)
        candidates = []
        for i, angle in enumerate(SECTOR_ANGLES):
            relative = self._wrap(angle)
            # Never choose a direction that points materially toward a line.
            if any(math.cos(self._wrap(relative - b)) > 0.15 for _, b in lines):
                continue
            clearance = obs.clearances_m[i]
            if clearance < c.obstacle_stop_m + c.clearance_margin_m:
                continue
            score = abs(self._wrap(relative - inward)) - 0.15 * min(clearance, 1.0)
            candidates.append((score, relative, clearance))
        if not candidates:
            return self._stop("EDGE_STOP", "near elimination line; no verified escape corridor")
        _, heading, clearance = min(candidates)
        # Back away when the inward direction is behind us. Pivoting first leaves us
        # standing still while a pusher drives us over the line (test/hold_sim.py).
        backward = abs(heading) > math.pi / 2.0
        if self._nearest_threat(obs) < c.avoid_start_m:
            return self._evasive_command("EDGE_ESCAPE", heading, clearance, backward,
                                         "object close to the line; leave at evasion speed")
        if backward:
            return self._evasive_command("EDGE_ESCAPE", heading, clearance, True,
                                         "reverse toward arena interior")
        return self._heading_command("EDGE_ESCAPE", heading, c.escape_speed_mps,
                                     clearance, "retreat toward arena interior")

    def _nearest_threat(self, obs: Mission2Input) -> float:
        return min((rng for rng, _ in obs.threats), default=math.inf)

    @staticmethod
    def _avoid_targets(obs: Mission2Input):
        return obs.threats if obs.avoid_threats is None else obs.avoid_threats

    def _should_avoid(self, obs: Mission2Input) -> bool:
        c = self.cfg
        nearest = min((rng for rng, _ in self._avoid_targets(obs)), default=math.inf)
        limit = c.avoid_clear_m if self._avoiding else c.avoid_start_m
        self._avoiding = nearest < limit and not obs.avoid_suppressed
        return self._avoiding

    def _avoid(self, obs: Mission2Input) -> Mission2Command:
        c = self.cfg
        self._update_progress(obs, moving=False)
        away_x = away_y = 0.0
        targets = self._avoid_targets(obs)
        for rng, bearing in targets:
            if rng < c.avoid_clear_m:
                weight = 1.0 / max(rng, 0.05)
                away_x -= weight * math.cos(bearing)
                away_y -= weight * math.sin(bearing)
        away = math.atan2(away_y, away_x)
        nearest_bearing = min(targets)[1]
        lines = self._near_lines(obs)
        near_line = [line for line in lines if line[0] <= c.edge_recover_m]
        inward = self._inward(near_line) if near_line else None
        options = []
        for i, angle in enumerate(SECTOR_ANGLES):
            relative = self._wrap(angle)
            clearance = obs.clearances_m[i]
            if clearance < c.obstacle_stop_m + c.clearance_margin_m:
                continue
            if math.cos(self._wrap(relative - nearest_bearing)) > 0.5:
                continue
            if any(math.cos(self._wrap(relative - b)) > 0.15 for _, b in near_line):
                continue
            # Backing up is instant, but the camera cannot check for the line behind.
            backward = abs(relative) > math.pi / 2.0 and obs.boundary_all_round
            facing = self._wrap(relative + math.pi) if backward else relative
            score = (math.cos(self._wrap(relative - away)) + 0.2 * min(clearance, 1.0)
                     - 0.15 * abs(facing) / math.pi)
            if inward is not None:
                score += 0.5 * math.cos(self._wrap(relative - inward))
            options.append((score, relative, clearance, backward))
        if not options:
            return self._stop("AVOID_BLOCKED", "object close and no direction clear of it and the line")
        _, heading, clearance, backward = max(options)
        return self._evasive_command("AVOID_MOVE", heading, clearance, backward, "move away from object")

    def _evasive_command(self, phase: str, heading: float, clearance: float, backward: bool,
                         reason: str) -> Mission2Command:
        c = self.cfg
        facing = self._wrap(heading + math.pi) if backward else self._wrap(heading)
        turn = self._clamp(c.heading_kp * 2.0 * facing, c.avoid_turn_rps)
        if abs(facing) > c.pivot_angle_rad:
            return Mission2Command(phase, 0.0, turn, reason + "; rotate first")
        speed = c.avoid_speed_mps * min(1.0, max(0.0, (clearance - c.obstacle_stop_m) / 0.2))
        return Mission2Command(phase, -speed if backward else speed, turn, reason)

    def _approach_cube(self, obs: Mission2Input) -> Mission2Command:
        c = self.cfg
        bearing = self._wrap(float(obs.cube_bearing_rad))
        if float(obs.cube_range_m) <= c.capture_distance_m:
            self._update_progress(obs, moving=False)
            self._capture_bearing = bearing
            if self._capture_started_at is None:
                self._capture_started_at = obs.now_s
            if obs.now_s - self._capture_started_at < c.capture_wait_s:
                return self._stop("CAPTURE", "stop for gripper confirmation")
            if self._capture_retries >= c.capture_retry_limit:
                self._capture_started_at = None
                self._capture_retries = 0
                self._capture_failed_until = obs.now_s + c.capture_failure_pause_s
                return self._stop("CAPTURE_FAILED", "retry limit reached; wait for new cube observation")
            self._capture_retries += 1
            self._capture_started_at = None
            self._backoff_until = obs.now_s + c.capture_backoff_s
            heading, clearance = self._safe_heading(obs, self._wrap(bearing + math.pi))
            if heading is None:
                return self._stop("CAPTURE_STOP", "capture failed; no safe backoff corridor")
            return self._heading_command("CAPTURE_BACKOFF", heading, c.recovery_speed_mps,
                                         clearance, "capture was not confirmed; retry after reposition")
        self._capture_started_at = None
        direction, clearance = self._safe_heading(obs, bearing)
        if direction is None:
            return self._stop("OBSTACLE_STOP", "no safe sector toward cube")
        speed = c.approach_speed_mps
        if float(obs.cube_range_m) > c.engage_distance_m * 0.75:
            speed = min(c.max_speed_mps, speed * 1.5)
        return self._heading_command("APPROACH", direction, speed, clearance,
                                     "approach fresh, confidence-qualified cube observation")

    def _safe_heading(self, obs: Mission2Input, desired: float):
        c = self.cfg
        options = []
        for i, sector in enumerate(SECTOR_ANGLES):
            angle = self._wrap(sector)
            clearance = obs.clearances_m[i]
            if clearance < c.obstacle_stop_m + c.clearance_margin_m:
                continue
            if obs.boundary_distance_m <= c.edge_recover_m:
                edge_alignment = math.cos(self._wrap(angle - float(obs.boundary_bearing_rad)))
                if edge_alignment > 0.0:
                    continue
            score = abs(self._wrap(angle - desired)) - 0.12 * min(clearance, 1.0)
            options.append((score, angle, clearance))
        if not options:
            return None, 0.0
        _, angle, clearance = min(options)
        return angle, clearance

    def _heading_command(self, phase: str, heading: float, speed: float,
                         clearance: float, reason: str) -> Mission2Command:
        c = self.cfg
        error = self._wrap(heading)
        turn = self._clamp(c.heading_kp * error, c.max_turn_rps)
        if abs(error) > c.pivot_angle_rad:
            return Mission2Command(phase, 0.0, turn, reason + "; rotate before translation")
        scale = min(1.0, max(0.0, (clearance - c.obstacle_stop_m) /
                      c.speed_clearance_m))
        return Mission2Command(phase, min(speed, c.max_speed_mps) * scale,
                               turn, reason)

    def _choose_search_turn(self, obs: Mission2Input) -> float:
        # Prefer rotating toward the clearer half-space; alternate only on ties.
        left = min(obs.clearances_m[1:4])
        right = min(obs.clearances_m[5:8])
        if abs(left - right) < 0.05:
            self._search_sign *= -1.0
        else:
            self._search_sign = 1.0 if left > right else -1.0
        return self._search_sign

    def _stuck(self, obs: Mission2Input) -> bool:
        if (not isinstance(obs.pose_xy_m, (tuple, list)) or len(obs.pose_xy_m) != 2
            or not all(self._finite(p) for p in obs.pose_xy_m)):
            self._last_pose = None
            self._last_yaw = None
            self._last_progress_at = None
            return False
        yaw = obs.pose_yaw_rad if self._finite(obs.pose_yaw_rad) else None
        if self._last_pose is None or self._last_progress_at is None:
            self._last_pose = obs.pose_xy_m
            self._last_yaw = yaw
            self._last_progress_at = obs.now_s
            return False
        moved = math.dist(obs.pose_xy_m, self._last_pose)
        turned = (yaw is not None and self._last_yaw is not None
                  and abs(self._wrap(yaw - self._last_yaw)) >= self.cfg.stuck_yaw_rad)
        if moved >= self.cfg.stuck_distance_m or turned:
            self._last_pose = obs.pose_xy_m
            self._last_yaw = yaw
            self._last_progress_at = obs.now_s
            self._recovery_attempts = 0
            return False
        return obs.now_s - self._last_progress_at >= self.cfg.stuck_timeout_s

    def _update_progress(self, obs: Mission2Input, moving: bool) -> None:
        if not moving and isinstance(obs.pose_xy_m, (tuple, list)) and len(obs.pose_xy_m) == 2:
            if all(self._finite(p) for p in obs.pose_xy_m):
                self._last_pose = obs.pose_xy_m
                self._last_yaw = obs.pose_yaw_rad if self._finite(obs.pose_yaw_rad) else None
                self._last_progress_at = obs.now_s

    def _recover(self, obs: Mission2Input) -> Mission2Command:
        c = self.cfg
        if self._recover_until <= obs.now_s:
            if self._recovery_attempts >= 3:
                return self._stop("STUCK_STOP", "recovery limit reached; require external intervention")
            self._recovery_attempts += 1
            self._recover_until = obs.now_s + c.recovery_duration_s
        inward = self._wrap(float(obs.boundary_bearing_rad) + math.pi)
        heading, clearance = self._safe_heading(obs, inward)
        if heading is None:
            return self._stop("RECOVERY_STOP", "stuck and all sectors are blocked")
        if obs.now_s >= self._recover_until:
            self._last_pose = obs.pose_xy_m
            self._last_yaw = obs.pose_yaw_rad if self._finite(obs.pose_yaw_rad) else None
            self._last_progress_at = obs.now_s
            self._recover_until = 0.0
            return self._stop("RECOVERY_PAUSE", "recovery pulse complete; reassess sensors")
        return self._heading_command("RECOVERY", heading, c.recovery_speed_mps,
                                     clearance, "stuck detected; short safe reposition")

    @staticmethod
    def _finite(value) -> bool:
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

    @staticmethod
    def _wrap(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value: float, limit: float) -> float:
        return max(-limit, min(limit, value))

    @staticmethod
    def _stop(phase: str, reason: str) -> Mission2Command:
        return Mission2Command(phase, 0.0, 0.0, reason)
