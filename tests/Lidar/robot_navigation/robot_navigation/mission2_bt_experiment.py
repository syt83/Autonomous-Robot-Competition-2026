"""Isolated Mission 2 experiment: priority Behavior Tree + opponent Kalman tracks + short MPPI.

This is deliberately a separate, ROS-free experiment. It does not replace or edit
Mission2Controller, drive_node, mission1 code, or any runtime launch. Inputs must
come from a future validated detector and are interpreted in a documented frame.
The planner never commands intentional robot-to-robot contact; unknown safety
inputs yield a stop.
"""
from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
import json
import math
from typing import Optional, Sequence, Tuple

import numpy as np

from robot_navigation.mission2 import Mission2Config, OpponentTrack, SECTOR_ANGLES


@dataclass(frozen=True)
class OpponentMeasurement:
    """One detector measurement in arena/world coordinates (metres).

    `track_id` must be stable across frames. `has_cube` is a conservative
    co-motion heuristic result from a separate perception adapter, not proof of
    physical grasp; set it to None when evidence is insufficient.
    """

    track_id: str
    x_m: float
    y_m: float
    confidence: float
    has_cube: Optional[bool] = None
    has_cube_confidence: float = 0.0


def parse_opponent_json(payload: str, now_s: float, expected_frame: str = "odom",
                        max_age_s: float = 0.5) -> Tuple[OpponentMeasurement, ...]:
    """Parse strict detector output; reject stale, wrong-frame, or malformed batches.

    Expected JSON: {"frame_id":"odom", "stamp_s":123.4, "tracks":[
      {"id":"rival-1", "x_m":1.0, "y_m":0.2, "confidence":0.9,
       "has_cube":null, "has_cube_confidence":0.0}]}
    Coordinates are arena/world coordinates. The publisher must keep IDs stable.
    """
    if not isinstance(payload, str) or not math.isfinite(now_s):
        raise ValueError("payload and receive time must be valid")
    try:
        raw = json.loads(payload)
    except json.JSONDecodeError as exc:
        raise ValueError("invalid JSON") from exc
    if not isinstance(raw, dict) or raw.get("frame_id") != expected_frame:
        raise ValueError(f"frame_id must be {expected_frame!r}")
    stamp = raw.get("stamp_s")
    if not isinstance(stamp, (int, float)) or not math.isfinite(stamp):
        raise ValueError("stamp_s must be finite")
    age = now_s - float(stamp)
    if age < 0.0 or age > max_age_s:
        raise ValueError("opponent batch is stale or future-dated")
    entries = raw.get("tracks")
    if not isinstance(entries, list):
        raise ValueError("tracks must be a list")
    tracks = []
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError("each track must be an object")
        track_id = entry.get("id")
        has_cube = entry.get("has_cube")
        if not isinstance(track_id, str) or not track_id:
            raise ValueError("each track needs a stable non-empty id")
        if has_cube is not None and not isinstance(has_cube, bool):
            raise ValueError("has_cube must be true, false, or null")
        try:
            track = OpponentMeasurement(
                track_id=track_id,
                x_m=float(entry["x_m"]),
                y_m=float(entry["y_m"]),
                confidence=float(entry["confidence"]),
                has_cube=has_cube,
                has_cube_confidence=float(entry.get("has_cube_confidence", 0.0)),
            )
        except (KeyError, TypeError, ValueError) as exc:
            raise ValueError("track has missing or invalid numeric fields") from exc
        if not OpponentKalmanTracker._valid_measurement(track):
            raise ValueError("track values are outside valid ranges")
        tracks.append(track)
    return tuple(tracks)


@dataclass(frozen=True)
class FilteredOpponent:
    track_id: str
    x_m: float
    y_m: float
    vx_mps: float
    vy_mps: float
    confidence: float
    age_s: float
    has_cube: Optional[bool]


@dataclass(frozen=True)
class Mission2ExperimentInput:
    now_s: float
    enabled: bool
    elapsed_s: float
    scan_age_s: float
    clearances_m: Tuple[float, ...]
    boundary_valid: bool
    boundary_age_s: float
    boundary_distance_m: Optional[float]
    boundary_bearing_rad: Optional[float]
    robot_pose_world: Optional[Tuple[float, float, float]]
    possession: Optional[bool]
    cube_age_s: float = math.inf
    cube_range_m: Optional[float] = None
    cube_bearing_rad: Optional[float] = None
    cube_confidence: float = 0.0
    opponent_measurements: Tuple[OpponentMeasurement, ...] = ()


@dataclass(frozen=True)
class ExperimentCommand:
    action: str
    linear_mps: float
    angular_rps: float
    behavior_node: str
    reason: str
    predicted_cost: Optional[float] = None


@dataclass
class OpponentFilterConfig:
    measurement_sigma_m: float = 0.10
    acceleration_sigma_mps2: float = 1.0
    initial_velocity_sigma_mps: float = 1.5
    track_timeout_s: float = 0.8
    has_cube_confidence: float = 0.85
    has_cube_confirmations: int = 2
    has_cube_memory_s: float = 0.6


class _CVKalmanTrack:
    """Constant-velocity Kalman filter over [x, y, vx, vy]."""

    def __init__(self, measurement: OpponentMeasurement, now_s: float,
                 cfg: OpponentFilterConfig):
        self.track_id = measurement.track_id
        self.x = np.array([measurement.x_m, measurement.y_m, 0.0, 0.0], dtype=float)
        self.P = np.diag([cfg.measurement_sigma_m ** 2,
                          cfg.measurement_sigma_m ** 2,
                          cfg.initial_velocity_sigma_mps ** 2,
                          cfg.initial_velocity_sigma_mps ** 2])
        self.last_update_s = now_s
        self.last_detection_confidence = measurement.confidence
        self.last_cube_evidence_s = -math.inf
        self.has_cube: Optional[bool] = None
        self._cube_candidate: Optional[bool] = None
        self._cube_streak = 0
        self._predict_to_s = now_s
        self._accept_cube_evidence(measurement, now_s, cfg)

    def predict_to(self, now_s: float, cfg: OpponentFilterConfig) -> None:
        dt = now_s - self._predict_to_s
        if dt <= 0.0:
            return
        F = np.array([[1.0, 0.0, dt, 0.0],
                      [0.0, 1.0, 0.0, dt],
                      [0.0, 0.0, 1.0, 0.0],
                      [0.0, 0.0, 0.0, 1.0]])
        q = cfg.acceleration_sigma_mps2 ** 2
        q_block = np.array([[dt ** 4 / 4.0, dt ** 3 / 2.0],
                            [dt ** 3 / 2.0, dt ** 2]]) * q
        Q = np.zeros((4, 4), dtype=float)
        Q[np.ix_((0, 2), (0, 2))] = q_block
        Q[np.ix_((1, 3), (1, 3))] = q_block
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        self._predict_to_s = now_s

    def update(self, measurement: OpponentMeasurement, now_s: float,
               cfg: OpponentFilterConfig) -> None:
        self.predict_to(now_s, cfg)
        H = np.array([[1.0, 0.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0, 0.0]])
        R = np.eye(2) * cfg.measurement_sigma_m ** 2
        z = np.array([measurement.x_m, measurement.y_m], dtype=float)
        innovation = z - H @ self.x
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ innovation
        identity = np.eye(4)
        # Joseph form preserves positive semidefiniteness better under roundoff.
        self.P = (identity - K @ H) @ self.P @ (identity - K @ H).T + K @ R @ K.T
        self.last_update_s = now_s
        self.last_detection_confidence = measurement.confidence
        self._accept_cube_evidence(measurement, now_s, cfg)

    def _accept_cube_evidence(self, measurement: OpponentMeasurement, now_s: float,
                              cfg: OpponentFilterConfig) -> None:
        label = measurement.has_cube
        reliable = (label is not None and isinstance(label, bool)
                    and math.isfinite(measurement.has_cube_confidence)
                    and measurement.has_cube_confidence >= cfg.has_cube_confidence)
        if not reliable:
            return
        self.last_cube_evidence_s = now_s
        if label == self._cube_candidate:
            self._cube_streak += 1
        else:
            self._cube_candidate = label
            self._cube_streak = 1
        if self._cube_streak >= cfg.has_cube_confirmations:
            self.has_cube = label

    def output(self, now_s: float, cfg: OpponentFilterConfig) -> FilteredOpponent:
        self.predict_to_safely(now_s, cfg)
        age = max(0.0, now_s - self.last_update_s)
        label = self.has_cube
        if now_s - self.last_cube_evidence_s > cfg.has_cube_memory_s:
            label = None
        # Age is checked separately by the BT; confidence decays gently inside the valid window.
        confidence = self.last_detection_confidence * math.exp(-age / (2.0 * cfg.track_timeout_s))
        return FilteredOpponent(self.track_id, float(self.x[0]), float(self.x[1]),
                                float(self.x[2]), float(self.x[3]), confidence, age, label)

    def predict_to_safely(self, now_s: float, cfg: OpponentFilterConfig) -> None:
        # Bound extrapolation: far-stale tracks are removed by the owning tracker.
        self.predict_to(min(now_s, self.last_update_s + cfg.track_timeout_s), cfg)


class OpponentKalmanTracker:
    """Tracks detector-provided stable IDs; it does not detect or identify robots."""

    def __init__(self, cfg: Optional[OpponentFilterConfig] = None):
        self.cfg = cfg or OpponentFilterConfig()
        self._tracks: dict[str, _CVKalmanTrack] = {}
        self._last_time_s: Optional[float] = None

    def reset(self) -> None:
        self._tracks.clear()
        self._last_time_s = None

    def update(self, now_s: float, measurements: Sequence[OpponentMeasurement]) -> Tuple[FilteredOpponent, ...]:
        if not math.isfinite(now_s) or (self._last_time_s is not None and now_s < self._last_time_s):
            raise ValueError("tracker time must be finite and monotonic")
        self._last_time_s = now_s
        accepted: dict[str, OpponentMeasurement] = {}
        for measurement in measurements:
            if self._valid_measurement(measurement):
                # Detector must own data association. Duplicate IDs in one frame are ignored.
                accepted.setdefault(measurement.track_id, measurement)
        for track_id, track in tuple(self._tracks.items()):
            if now_s - track.last_update_s > self.cfg.track_timeout_s:
                del self._tracks[track_id]
        for track_id, measurement in accepted.items():
            if track_id not in self._tracks:
                self._tracks[track_id] = _CVKalmanTrack(measurement, now_s, self.cfg)
            else:
                self._tracks[track_id].update(measurement, now_s, self.cfg)
        return tuple(sorted((track.output(now_s, self.cfg) for track in self._tracks.values()),
                            key=lambda track: track.track_id))

    @staticmethod
    def _valid_measurement(measurement: OpponentMeasurement) -> bool:
        return (isinstance(measurement, OpponentMeasurement)
                and isinstance(measurement.track_id, str) and bool(measurement.track_id)
                and all(math.isfinite(v) for v in (measurement.x_m, measurement.y_m,
                                                    measurement.confidence,
                                                    measurement.has_cube_confidence))
                and 0.0 <= measurement.confidence <= 1.0
                and (measurement.has_cube is None or isinstance(measurement.has_cube, bool)))


@dataclass
class MPPIConfig:
    samples: int = 96
    horizon_steps: int = 10
    dt_s: float = 0.12
    temperature: float = 1.5
    max_speed_mps: float = 0.12
    max_turn_rps: float = 0.8
    robot_radius_m: float = 0.19
    opponent_radius_m: float = 0.20
    contact_margin_m: float = 0.08
    boundary_margin_m: float = 0.05
    linear_noise_mps: float = 0.045
    angular_noise_rps: float = 0.30
    control_cost: float = 0.08
    seed: int = 11

    def __post_init__(self):
        if self.samples < 8 or self.horizon_steps < 2:
            raise ValueError("MPPI needs at least 8 samples and 2 horizon steps")
        positive = (self.dt_s, self.temperature, self.robot_radius_m,
                    self.opponent_radius_m, self.contact_margin_m)
        if not all(math.isfinite(v) and v > 0.0 for v in positive):
            raise ValueError("MPPI time, temperature and radii must be finite and positive")


@dataclass(frozen=True)
class LocalOpponent:
    x_m: float
    y_m: float
    vx_mps: float
    vy_mps: float
    track_id: str


@dataclass(frozen=True)
class MPPIResult:
    linear_mps: float
    angular_rps: float
    cost: float
    safe_rollouts: int


class ShortHorizonMPPI:
    """Small, deterministic-seed MPPI-style sampler for bounded local motion.

    It is intentionally not an end-to-end learned policy. It samples constant-
    horizon differential-drive controls, rejects rollouts that violate hard
    obstacle/opponent/boundary constraints, and softmax-averages the first action.
    """

    def __init__(self, cfg: Optional[MPPIConfig] = None):
        self.cfg = cfg or MPPIConfig()
        self._rng = np.random.default_rng(self.cfg.seed)

    def choose(self, target_xy: Tuple[float, float], desired_speed_mps: float,
               clearances_m: Sequence[float], boundary_distance_m: float,
               boundary_bearing_rad: float,
               opponents: Sequence[LocalOpponent] = (),
               emergency_inward: bool = False) -> Optional[MPPIResult]:
        c = self.cfg
        if (len(clearances_m) != 8 or not all(math.isfinite(float(x)) and x >= 0.0 for x in clearances_m)
                or not all(math.isfinite(v) for v in (*target_xy, desired_speed_mps,
                                                       boundary_distance_m, boundary_bearing_rad))):
            return None
        target = np.asarray(target_xy, dtype=float)
        target_distance = float(np.linalg.norm(target))
        if target_distance < 1e-6:
            return MPPIResult(0.0, 0.0, 0.0, c.samples)
        # With no measured free sector, an apparent stationary rollout is not
        # evidence that translation is safe. Fail closed instead.
        if all(float(distance) <= 0.0 for distance in clearances_m):
            return None
        desired_heading = math.atan2(target[1], target[0])
        nominal_w = float(np.clip(2.0 * desired_heading, -c.max_turn_rps, c.max_turn_rps))
        nominal_v = float(np.clip(desired_speed_mps, 0.0, c.max_speed_mps))
        sectors = np.asarray(clearances_m, dtype=float)
        obstacle_points = []
        unknown_angles = []
        for angle, distance in zip(SECTOR_ANGLES, sectors):
            if distance <= 0.0:
                unknown_angles.append(angle)
            else:
                obstacle_points.append((distance * math.cos(angle), distance * math.sin(angle),
                                        c.robot_radius_m + min(0.14, distance * math.sin(math.pi / 8.0))))
        boundary_unit = np.array([math.cos(boundary_bearing_rad), math.sin(boundary_bearing_rad)])
        opponent_array = tuple(opponents)

        safe_sequences = []
        costs = []
        for sample_index in range(c.samples):
            controls = np.column_stack((
                self._rng.normal(nominal_v, c.linear_noise_mps, c.horizon_steps),
                self._rng.normal(nominal_w, c.angular_noise_rps, c.horizon_steps),
            ))
            controls[:, 0] = np.clip(controls[:, 0], 0.0, min(c.max_speed_mps, desired_speed_mps))
            controls[:, 1] = np.clip(controls[:, 1], -c.max_turn_rps, c.max_turn_rps)
            if emergency_inward and sample_index == 0:
                # Always evaluate a zero-translation pivot toward the arena
                # interior; random sampling alone may miss this safe fallback.
                turn_sign = 1.0 if desired_heading >= 0.0 else -1.0
                controls[:, 0] = 0.0
                controls[:, 1] = turn_sign * min(c.max_turn_rps, max(0.2, abs(nominal_w)))
            state = np.array([0.0, 0.0, 0.0])
            safe = True
            cost = 0.0
            min_boundary = boundary_distance_m
            for step, (v, w) in enumerate(controls, start=1):
                dt = c.dt_s
                yaw_mid = state[2] + 0.5 * w * dt
                state[0] += v * math.cos(yaw_mid) * dt
                state[1] += v * math.sin(yaw_mid) * dt
                state[2] = _wrap_angle(state[2] + w * dt)
                elapsed = step * dt
                predicted_boundary = boundary_distance_m - float(np.dot(state[:2], boundary_unit))
                min_boundary = min(min_boundary, predicted_boundary)
                if emergency_inward:
                    # Emergency policy may start inside the nominal margin, but must move inward.
                    if predicted_boundary < boundary_distance_m - 1e-4:
                        safe = False
                        break
                elif predicted_boundary < c.robot_radius_m + c.boundary_margin_m:
                    safe = False
                    break
                x, y = state[0], state[1]
                for ox, oy, radius in obstacle_points:
                    if math.hypot(x - ox, y - oy) < radius:
                        safe = False
                        break
                if not safe:
                    break
                if any(_angle_difference(math.atan2(y, x), angle) < math.pi / 8.0
                       and math.hypot(x, y) > 0.05 for angle in unknown_angles):
                    safe = False
                    break
                for opponent in opponent_array:
                    ox = opponent.x_m + opponent.vx_mps * elapsed
                    oy = opponent.y_m + opponent.vy_mps * elapsed
                    if math.hypot(x - ox, y - oy) < c.robot_radius_m + c.opponent_radius_m + c.contact_margin_m:
                        safe = False
                        break
                if not safe:
                    break
                cost += c.control_cost * (v * v + 0.3 * w * w) * dt
            if not safe:
                continue
            terminal_distance = math.hypot(target[0] - state[0], target[1] - state[1])
            terminal_heading = abs(_angle_difference(math.atan2(target[1] - state[1],
                                                                  target[0] - state[0]), state[2]))
            cost += 8.0 * terminal_distance + 0.25 * terminal_heading
            if emergency_inward:
                cost -= 3.0 * max(0.0, min_boundary - boundary_distance_m)
            safe_sequences.append(controls)
            costs.append(cost)
        if not safe_sequences:
            return None
        costs_array = np.asarray(costs)
        weights = np.exp(-(costs_array - costs_array.min()) / c.temperature)
        weights /= weights.sum()
        first = np.sum(np.stack(safe_sequences)[:, 0, :] * weights[:, None], axis=0)
        return MPPIResult(float(first[0]), float(first[1]), float(np.dot(weights, costs_array)),
                          len(safe_sequences))


def _wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _angle_difference(a: float, b: float) -> float:
    return abs(_wrap_angle(a - b))


@dataclass(frozen=True)
class ExperimentObservation:
    """Snapshot. Boundary vector, cube, and opponent measurements use base_link/world as stated."""

    now_s: float
    elapsed_s: float
    enabled: bool
    scan_age_s: float
    clearances_m: Tuple[float, ...]
    boundary_valid: bool
    boundary_age_s: float
    boundary_distance_m: Optional[float]
    boundary_bearing_rad: Optional[float]
    robot_pose_world: Optional[Tuple[float, float, float]]
    possession: Optional[bool]
    cube_age_s: float = math.inf
    cube_range_m: Optional[float] = None
    cube_bearing_rad: Optional[float] = None
    cube_confidence: float = 0.0
    opponent_measurements: Tuple[OpponentMeasurement, ...] = ()


@dataclass(frozen=True)
class Decision:
    action: str
    linear_mps: float
    angular_rps: float
    bt_node: str
    reason: str
    ownership: str
    tracked_opponents: Tuple[FilteredOpponent, ...] = ()
    mppi_cost: Optional[float] = None


@dataclass
class BehaviorTreeConfig:
    match_duration_s: float = 300.0
    scan_max_age_s: float = 0.5
    boundary_max_age_s: float = 0.25
    cube_max_age_s: float = 0.5
    cube_min_confidence: float = 0.6
    opponent_standoff_m: float = 0.48
    capture_standoff_m: float = 0.24
    edge_danger_m: float = 0.35
    edge_recover_m: float = 0.55
    search_turn_rps: float = 0.30
    min_rotation_clearance_m: float = 0.35
    max_cube_speed_mps: float = 0.10
    max_carrier_speed_mps: float = 0.045
    expected_opponents: int = 3


class _Rule:
    name = "rule"

    def tick(self, context: "_Context") -> Optional[Decision]:
        raise NotImplementedError


class _PrioritySelector:
    """Behavior Tree selector: first matching higher-priority rule owns the tick."""

    def __init__(self, rules: Sequence[_Rule]):
        self.rules = tuple(rules)

    def tick(self, context: _Context) -> Decision:
        for rule in self.rules:
            decision = rule.tick(context)
            if decision is not None:
                return decision
        return _decision("SAFE_STOP", 0.0, 0.0, "FallbackStop", "no rule produced an action", "UNKNOWN")


class _DisabledOrFinished(_Rule):
    name = "DisabledOrFinished"

    def tick(self, context):
        o = context.obs
        if not o.enabled:
            return _decision("IDLE", 0.0, 0.0, self.name, "mission disabled", "UNKNOWN")
        if o.elapsed_s >= context.cfg.match_duration_s:
            return _decision("FINISHED", 0.0, 0.0, self.name, "match timer expired", "UNKNOWN")
        return None


class _SensorGuard(_Rule):
    name = "SensorGuard"

    def tick(self, context):
        o, c = context.obs, context.cfg
        valid_scan = (math.isfinite(o.scan_age_s) and 0.0 <= o.scan_age_s <= c.scan_max_age_s
                      and len(o.clearances_m) == 8
                      and all(math.isfinite(v) and v >= 0.0 for v in o.clearances_m))
        valid_boundary = (o.boundary_valid and math.isfinite(o.boundary_age_s)
                          and 0.0 <= o.boundary_age_s <= c.boundary_max_age_s
                          and o.boundary_distance_m is not None
                          and math.isfinite(o.boundary_distance_m) and o.boundary_distance_m >= 0.0
                          and o.boundary_bearing_rad is not None
                          and math.isfinite(o.boundary_bearing_rad))
        if not valid_scan or not valid_boundary:
            return _decision("SAFE_STOP", 0.0, 0.0, self.name,
                             "LiDAR or boundary estimate missing/stale/invalid", "UNKNOWN")
        return None


class _BoundaryEscape(_Rule):
    name = "BoundaryEscape"

    def tick(self, context):
        o, c = context.obs, context.cfg
        if o.boundary_distance_m > c.edge_danger_m:
            return None
        inward = _wrap_angle(o.boundary_bearing_rad + math.pi)
        target = (max(0.08, o.boundary_distance_m), 0.0)  # replaced below by inward direction
        target = (target[0] * math.cos(inward), target[0] * math.sin(inward))
        result = context.mppi.choose(target, 0.06, o.clearances_m,
                                     o.boundary_distance_m, o.boundary_bearing_rad,
                                     _relative_opponents(context.opponents, o.robot_pose_world),
                                     emergency_inward=True)
        if result is None:
            return _decision("EDGE_STOP", 0.0, 0.0, self.name,
                             "no collision-free inward rollout", "UNKNOWN")
        return _decision("EDGE_ESCAPE", result.linear_mps, result.angular_rps, self.name,
                         "MPPI selected a short inward escape rollout", "UNKNOWN", result.cost)


class _OwnershipGuard(_Rule):
    name = "OwnershipGuard"

    def tick(self, context):
        o, c = context.obs, context.cfg
        if o.possession not in (True, False, None):
            return _decision("VERIFY", 0.0, 0.0, self.name, "malformed possession state", "UNKNOWN")
        carriers = [track for track in context.opponents if track.has_cube is True]
        distinct = {track.track_id for track in context.opponents
                    if track.track_id and track.has_cube is False}
        if o.possession is None:
            return _decision("VERIFY", 0.0, 0.0, self.name, "our possession is unknown", "UNKNOWN")
        if (o.possession and carriers) or len(carriers) > 1:
            return _decision("OWNERSHIP_CONFLICT", 0.0, 0.0, self.name,
                             "conflicting or multiple cube-carrier reports", "CONTESTED")
        if o.possession:
            return _decision("DEFEND", 0.0, 0.0, self.name,
                             "our gripper confirms possession; hold position", "OUR_SECURED")
        context_ownership = ("OPPONENT_SECURED" if carriers else
                             "FREE" if len(distinct) >= c.expected_opponents else "UNKNOWN")
        context.ownership = context_ownership
        return None


class _OpponentCarrierAction(_Rule):
    name = "OpponentCarrierAction"

    def tick(self, context):
        carriers = [track for track in context.opponents if track.has_cube is True]
        if not carriers:
            return None
        o, c = context.obs, context.cfg
        pose = o.robot_pose_world
        if pose is None:
            return _decision("SAFE_STOP", 0.0, 0.0, self.name, "robot pose unavailable for relative track", "OPPONENT_SECURED")
        carrier = min(carriers, key=lambda track: math.hypot(track.x_m - pose[0], track.y_m - pose[1]))
        dx, dy = carrier.x_m - pose[0], carrier.y_m - pose[1]
        range_m = math.hypot(dx, dy)
        if range_m <= c.opponent_standoff_m:
            return _decision("OPPONENT_HOLD", 0.0, 0.0, self.name,
                             "rival carrier inside no-contact standoff", "OPPONENT_SECURED")
        local = _world_vector_to_local(dx, dy, pose[2])
        target_range = range_m - c.opponent_standoff_m
        target = (local[0] * target_range / range_m, local[1] * target_range / range_m)
        result = context.mppi.choose(target, c.max_carrier_speed_mps, o.clearances_m,
                                     o.boundary_distance_m, o.boundary_bearing_rad,
                                     _relative_opponents(context.opponents, pose))
        if result is None:
            return _decision("OPPONENT_BLOCKED", 0.0, 0.0, self.name,
                             "no safe rollout to rival-carrier standoff", "OPPONENT_SECURED")
        return _decision("OPPONENT_STANDOFF", result.linear_mps, result.angular_rps,
                         self.name, "move to standoff only; no intentional contact",
                         "OPPONENT_SECURED", result.cost)


class _FreshCubeAction(_Rule):
    name = "FreshCubeAction"

    def tick(self, context):
        o, c = context.obs, context.cfg
        fresh = (o.cube_range_m is not None and math.isfinite(o.cube_range_m)
                 and o.cube_range_m >= 0.0 and o.cube_bearing_rad is not None
                 and math.isfinite(o.cube_bearing_rad) and math.isfinite(o.cube_age_s)
                 and 0.0 <= o.cube_age_s <= c.cube_max_age_s
                 and o.cube_confidence >= c.cube_min_confidence)
        if not fresh:
            return None
        if o.cube_range_m <= c.capture_standoff_m:
            return _decision("CAPTURE_REQUEST", 0.0, 0.0, self.name,
                             "cube at capture standoff; request gripper verification", context.ownership)
        target = (o.cube_range_m * math.cos(o.cube_bearing_rad),
                  o.cube_range_m * math.sin(o.cube_bearing_rad))
        result = context.mppi.choose(target, c.max_cube_speed_mps, o.clearances_m,
                                     o.boundary_distance_m, o.boundary_bearing_rad,
                                     _relative_opponents(context.opponents, o.robot_pose_world))
        if result is None:
            return _decision("CUBE_APPROACH_BLOCKED", 0.0, 0.0, self.name,
                             "no safe short-horizon rollout toward cube", context.ownership)
        return _decision("CUBE_APPROACH", result.linear_mps, result.angular_rps,
                         self.name, "MPPI selected a collision-checked cube approach",
                         context.ownership, result.cost)


class _SearchAction(_Rule):
    name = "SearchAction"

    def tick(self, context):
        o, c = context.obs, context.cfg
        # Rotating in a four-robot scrum is unsafe even if there is a narrow nominal gap.
        if min(o.clearances_m) < c.min_rotation_clearance_m:
            return _decision("CROWD_HOLD", 0.0, 0.0, self.name,
                             "nearby body/obstacle; hold instead of pivoting", context.ownership)
        left = min(o.clearances_m[1:4])
        right = min(o.clearances_m[5:8])
        sign = 1.0 if left >= right else -1.0
        return _decision("SEARCH", 0.0, sign * c.search_turn_rps, self.name,
                         "slow stationary scan toward the clearer half-space", context.ownership)


def _decision(action, linear, angular, node, reason, ownership, cost=None):
    return Decision(action, float(linear), float(angular), node, reason, ownership, (), cost)


def _world_vector_to_local(dx, dy, yaw):
    return (dx * math.cos(yaw) + dy * math.sin(yaw),
            -dx * math.sin(yaw) + dy * math.cos(yaw))


def _relative_opponents(opponents, pose):
    if pose is None:
        return ()
    out = []
    for track in opponents:
        dx, dy = track.x_m - pose[0], track.y_m - pose[1]
        x, y = _world_vector_to_local(dx, dy, pose[2])
        vx, vy = _world_vector_to_local(track.vx_mps, track.vy_mps, pose[2])
        out.append(LocalOpponent(x, y, vx, vy, track.track_id))
    return tuple(out)


class Mission2BTExperiment:
    """New experimental BT wrapper. Does not modify/use existing Mission2Controller."""

    def __init__(self, mission_cfg: Optional[Mission2Config] = None,
                 tree_cfg: Optional[BehaviorTreeConfig] = None,
                 tracker_cfg: Optional[OpponentFilterConfig] = None,
                 mppi_cfg: Optional[MPPIConfig] = None):
        self.mission_cfg = mission_cfg or Mission2Config()
        self.cfg = tree_cfg or BehaviorTreeConfig(match_duration_s=self.mission_cfg.match_duration_s,
                                                   expected_opponents=self.mission_cfg.expected_opponents,
                                                   edge_danger_m=self.mission_cfg.edge_danger_m,
                                                   edge_recover_m=self.mission_cfg.edge_recover_m,
                                                   opponent_standoff_m=self.mission_cfg.opponent_standoff_m,
                                                   max_cube_speed_mps=self.mission_cfg.approach_speed_mps,
                                                   max_carrier_speed_mps=self.mission_cfg.opponent_challenge_speed_mps)
        self.tracker = OpponentKalmanTracker(tracker_cfg)
        self.mppi = ShortHorizonMPPI(mppi_cfg)
        self.ownership = "UNKNOWN"
        self.tree = _PrioritySelector((
            _DisabledOrFinished(),
            _SensorGuard(),
            _BoundaryEscape(),
            _OwnershipGuard(),
            _OpponentCarrierAction(),
            _FreshCubeAction(),
            _SearchAction(),
        ))

    def step(self, obs: ExperimentObservation) -> Decision:
        tracks = self.tracker.update(obs.now_s, obs.opponent_measurements)
        tracks = tuple(track for track in tracks
                       if track.age_s <= self.mission_cfg.opponent_max_age_s
                       and track.confidence >= self.mission_cfg.opponent_min_confidence)
        context = _Context(obs, self.cfg, tracks, self.mppi)
        context.ownership = self.ownership
        decision = self.tree.tick(context)
        self.ownership = decision.ownership
        return Decision(decision.action, decision.linear_mps, decision.angular_rps,
                        decision.bt_node, decision.reason, decision.ownership,
                        tracks, decision.mppi_cost)


class _Context:
    def __init__(self, obs, cfg, opponents, mppi):
        self.obs, self.cfg, self.opponents, self.mppi = obs, cfg, opponents, mppi
        self.ownership = "UNKNOWN"
