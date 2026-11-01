"""ROS-free second experiment; never wired to motors by default.

Arena bounds are inner elimination lines, not outer walls. A trusted pose/bounds
estimate must come from validated onboard localization; odometry alone is not
such a guarantee. start_signal means a pre-authorized ONBOARD start event, never
an instruction to send external messages during a match.
"""
from dataclasses import dataclass, replace
import math
from pathlib import Path

import yaml
from typing import Optional

from robot_navigation.mission2 import Mission2Config
from robot_navigation.mission2_bt_experiment import (
    BehaviorTreeConfig, Decision, ExperimentObservation, Mission2BTExperiment,
    MPPIConfig, OpponentFilterConfig,
)


@dataclass(frozen=True)
class ReviewConfig:
    duration_s: float = 300.0
    teams: int = 4
    evidence_max_age_s: float = 0.25
    pose_max_age_s: float = 0.20
    bounds_max_age_s: float = 0.20
    robot_radius_m: float = 0.20
    boundary_margin_m: float = 0.08
    localization_error_m: float = 0.05
    max_speed_mps: float = 0.08
    max_turn_rps: float = 0.5
    validation_horizon_s: float = 0.8
    validation_dt_s: float = 0.02
    opponent_radius_m: float = 0.20
    opponent_margin_m: float = 0.12
    opponent_acceleration_mps2: float = 1.0
    carrier_confidence: float = 0.75

    def __post_init__(self):
        if type(self.teams) is not int or not 2 <= self.teams <= 4:
            raise ValueError("teams must be 2, 3, or 4")
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if self.carrier_confidence > 1:
            raise ValueError("carrier_confidence must be <= 1")


def load_review_config(path):
    """Load a pre-match configuration; no runtime parameter mutation interface."""
    values = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    if not isinstance(values, dict):
        raise ValueError("configuration must be a mapping")
    return ReviewConfig(**values)


@dataclass(frozen=True)
class ReviewInput:
    observation: ExperimentObservation
    start_signal: bool = False
    # Fresh sustained grasp feedback, NOT a latched close-service response.
    grasp_confirmed: Optional[bool] = None
    grasp_age_s: float = math.inf
    pose_age_s: float = math.inf
    # (xmin, xmax, ymin, ymax) in the same frame as robot_pose_world.
    inner_bounds: Optional[tuple[float, float, float, float]] = None
    bounds_age_s: float = math.inf
    bounds_trusted: bool = False


def _stop(action, reason):
    return Decision(action, 0.0, 0.0, "ReviewGuard", reason, "UNKNOWN")


class Mission2ReviewExperiment:
    """Wrap the previous experiment with explicit lifecycle and final validation.

    Sensor loss stops but does not reset the timer. Fresh validated inputs permit
    autonomous continuation. Finish/time reversal latch until a new instance is
    created before the next match. No external re-arm is needed during a match.
    """
    def __init__(self, cfg=None):
        self.cfg = cfg or ReviewConfig()
        c = self.cfg
        self.core = Mission2BTExperiment(
            Mission2Config(match_duration_s=c.duration_s, expected_opponents=c.teams-1),
            BehaviorTreeConfig(match_duration_s=c.duration_s, expected_opponents=c.teams-1,
                               max_cube_speed_mps=c.max_speed_mps),
            OpponentFilterConfig(has_cube_confidence=c.carrier_confidence),
            MPPIConfig(max_speed_mps=c.max_speed_mps, max_turn_rps=c.max_turn_rps,
                       robot_radius_m=c.robot_radius_m,
                       boundary_margin_m=c.boundary_margin_m),
        )
        self.started_at = None
        self.last_time = None
        self.finished = False
        self.clock_fault = False

    @staticmethod
    def _fresh(age, limit):
        return math.isfinite(age) and 0 <= age <= limit

    def step(self, data):
        o, c = data.observation, self.cfg
        if (not math.isfinite(o.now_s) or
                (self.last_time is not None and o.now_s < self.last_time)):
            self.clock_fault = True
        if self.clock_fault:
            return _stop("CLOCK_FAULT", "invalid or reversed clock; new match instance required")
        self.last_time = o.now_s
        if self.finished:
            return _stop("FINISHED", "match finished")
        if not o.enabled:
            return _stop("DISABLED", "local motion permission absent")
        if self.started_at is None:
            if not data.start_signal:
                return _stop("WAIT_START", "waiting for authorized onboard start event")
            self.started_at = o.now_s
        elapsed = o.now_s - self.started_at
        if elapsed >= c.duration_s:
            self.finished = True
            return _stop("FINISHED", "match timer expired")
        if not (type(data.grasp_confirmed) is bool and
                self._fresh(data.grasp_age_s, c.evidence_max_age_s)):
            return _stop("VERIFY_GRASP", "fresh sustained grasp feedback unavailable")
        bounds, pose = data.inner_bounds, o.robot_pose_world
        if not (data.bounds_trusted and bounds is not None and len(bounds) == 4
                and all(math.isfinite(v) for v in bounds)
                and bounds[0] < bounds[1] and bounds[2] < bounds[3]
                and pose is not None and len(pose) == 3
                and all(math.isfinite(v) for v in pose)
                and self._fresh(data.pose_age_s, c.pose_max_age_s)
                and self._fresh(data.bounds_age_s, c.bounds_max_age_s)):
            return _stop("LOCALIZATION_STOP", "trusted inner boundary and fresh pose required")
        x, y, yaw = pose
        distances = (x-bounds[0], bounds[1]-x, y-bounds[2], bounds[3]-y)
        margin = c.robot_radius_m + c.boundary_margin_m + c.localization_error_m
        if min(distances) <= margin:
            return _stop("BOUNDARY_STOP", "footprint too close to elimination boundary")
        # Map fallback only when fresh trusted localization exists. Missing yellow
        # detection by itself is NEVER interpreted as an open/safe field.
        side = min(range(4), key=lambda i: distances[i])
        bearing = (math.pi, 0.0, -math.pi/2, math.pi/2)[side] - yaw
        normalized = replace(o, elapsed_s=elapsed, possession=data.grasp_confirmed,
                             boundary_valid=True, boundary_age_s=data.bounds_age_s,
                             boundary_distance_m=distances[side], boundary_bearing_rad=bearing)
        # Visible yellow-line estimate is an additional guard; it cannot be
        # overridden by a map estimate farther from the line.
        if (o.boundary_valid and self._fresh(o.boundary_age_s, c.bounds_max_age_s)
                and o.boundary_distance_m is not None
                and math.isfinite(o.boundary_distance_m)
                and o.boundary_distance_m <= margin):
            return _stop("BOUNDARY_STOP", "visible boundary inside footprint margin")
        if o.boundary_valid and self._fresh(o.boundary_age_s, c.bounds_max_age_s):
            if (o.boundary_distance_m is None or o.boundary_bearing_rad is None
                    or not math.isfinite(o.boundary_distance_m)
                    or not math.isfinite(o.boundary_bearing_rad)):
                return _stop("BOUNDARY_STOP", "malformed visible boundary")
            if o.boundary_distance_m < normalized.boundary_distance_m:
                normalized = replace(normalized,
                    boundary_distance_m=o.boundary_distance_m,
                    boundary_bearing_rad=o.boundary_bearing_rad,
                    boundary_age_s=o.boundary_age_s)
        try:
            proposal = self.core.step(normalized)
            if not self.validate_command(normalized, proposal, bounds):
                return _stop("COMMAND_REJECTED", "final averaged command failed rollout validation")
            return proposal
        except (ValueError, FloatingPointError, ArithmeticError):
            return _stop("CONTROLLER_STOP", "invalid controller input/result")

    def validate_command(self, observation, command, bounds):
        """Validate the actual clipped command, including all tracked candidates.

        Hold this command for the complete horizon, conservatively inflate each
        interval by its travel distance, and expand opponent uncertainty with age
        and bounded acceleration. This is a model check, not a safety proof.
        """
        c, o = self.cfg, observation
        v, w = command.linear_mps, command.angular_rps
        if not (math.isfinite(v) and math.isfinite(w)
                and 0 <= v <= c.max_speed_mps and abs(w) <= c.max_turn_rps):
            return False
        if v == 0 and w == 0:
            return True
        if (len(o.clearances_m) != 8 or
                not all(math.isfinite(d) and d >= 0 for d in o.clearances_m)):
            return False
        px, py, yaw = o.robot_pose_world
        n = math.ceil(c.validation_horizon_s / c.validation_dt_s)
        dt = c.validation_horizon_s / n
        travel_margin = v * dt
        radius = c.robot_radius_m + c.localization_error_m + travel_margin
        x = y = heading = 0.0
        obstacles = [(d*math.cos(i*math.pi/4), d*math.sin(i*math.pi/4))
                     for i, d in enumerate(o.clearances_m) if d > 0]
        for step in range(n+1):
            t = step*dt
            wx = px + math.cos(yaw)*x - math.sin(yaw)*y
            wy = py + math.sin(yaw)*x + math.cos(yaw)*y
            if min(wx-bounds[0], bounds[1]-wx, wy-bounds[2], bounds[3]-wy) <= radius+c.boundary_margin_m:
                return False
            if (o.boundary_valid and o.boundary_distance_m is not None
                    and o.boundary_bearing_rad is not None):
                remaining = o.boundary_distance_m - (
                    x*math.cos(o.boundary_bearing_rad) + y*math.sin(o.boundary_bearing_rad))
                if remaining <= radius+c.boundary_margin_m:
                    return False
            if any(math.hypot(x-ox, y-oy) <= radius for ox, oy in obstacles):
                return False
            if any(d <= 0 and math.hypot(x, y) > 0.01 and
                   abs(math.atan2(math.sin(math.atan2(y,x)-i*math.pi/4),
                                   math.cos(math.atan2(y,x)-i*math.pi/4))) <= math.pi/8
                   for i, d in enumerate(o.clearances_m)):
                return False
            for track in command.tracked_opponents:
                uncertain = (0.5*c.opponent_acceleration_mps2*(t+track.age_s)**2
                             + math.hypot(track.vx_mps, track.vy_mps)*dt)
                separation = radius+c.opponent_radius_m+c.opponent_margin_m+uncertain
                if math.hypot(wx-track.x_m-track.vx_mps*t,
                              wy-track.y_m-track.vy_mps*t) <= separation:
                    return False
            if step < n:
                if abs(w) < 1e-9:
                    x += v*math.cos(heading)*dt
                    y += v*math.sin(heading)*dt
                else:
                    x += v/w*(math.sin(heading+w*dt)-math.sin(heading))
                    y += v/w*(math.cos(heading)-math.cos(heading+w*dt))
                heading += w*dt
        return True
