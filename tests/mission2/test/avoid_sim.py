"""Mission 2 opponent-avoidance model with three scripted opponents, shown in a window.

Kinematic only: contact is a simple push, not a rigid-body simulation. The camera
line detector is not modelled, so the boundary comes from the LiDAR wall fit alone.
The cube approach uses Mission2Controller rather than the Approach state machine, and
the cube counts as held on reaching capture distance. A push moves us by the full
overlap, which is the worst case because traction is ignored.

  python3 test/avoid_sim.py                         # every scenario, one window at a time
  python3 test/avoid_sim.py --scenario chase --runs 3 --speed 4
  python3 test/avoid_sim.py --no-avoid              # same scenarios without avoidance
"""
import argparse
from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import sys
from typing import List, Optional

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from mission2.controller import Mission2Config, Mission2Controller, Mission2Input, sector_clearances  # noqa: E402
from mission2.field import FieldConfig, estimate_field  # noqa: E402

ARENA = 3.6
INNER = (0.4, 3.2)
OPPONENT_RADIUS = 0.15
OUR_RADIUS = 0.15
AXLE_AHEAD_OF_LIDAR = 0.033
BEAMS = 426
ANGLE_MIN = -math.pi
ANGLE_INC = 2.0 * math.pi / BEAMS
DT = 0.05
SCAN_EVERY = 2
# 규정의 시작 칸 (2,2), (8,2), (2,8), (8,8)의 중심
OUR_START = (0.6, 0.6)
OPPONENT_STARTS = ((3.0, 0.6), (0.6, 3.0), (3.0, 3.0))
SCENARIOS = ('race_center', 'one_chase', 'chase_all', 'wall_row', 'crowd_wall')


def raycast(x, y, yaw, opponents, rng: Optional[np.random.Generator] = None) -> np.ndarray:
    """Return LaserScan-style ranges (robot frame, yaw 0, CCW) from the LiDAR at (x, y)."""
    angles = yaw + ANGLE_MIN + np.arange(BEAMS) * ANGLE_INC
    dx, dy = np.cos(angles), np.sin(angles)
    with np.errstate(divide='ignore', invalid='ignore'):
        tx = np.where(dx > 0, (ARENA - x) / dx, np.where(dx < 0, -x / dx, np.inf))
        ty = np.where(dy > 0, (ARENA - y) / dy, np.where(dy < 0, -y / dy, np.inf))
    ranges = np.minimum(tx, ty)
    for ox, oy in opponents:
        fx, fy = x - ox, y - oy
        b = fx * dx + fy * dy
        disc = b * b - (fx * fx + fy * fy - OPPONENT_RADIUS ** 2)
        hit = np.where(disc > 0.0, -b - np.sqrt(np.maximum(disc, 0.0)), np.inf)
        ranges = np.where((hit > 0.0) & (hit < ranges), hit, ranges)
    if rng is not None:
        ranges = ranges + rng.normal(0.0, 0.005, BEAMS)
        ranges[rng.random(BEAMS) < 0.1] = np.inf
    return ranges


def scan_to_points(ranges: np.ndarray) -> np.ndarray:
    angles = ANGLE_MIN + np.arange(BEAMS) * ANGLE_INC
    keep = np.isfinite(ranges) & (ranges >= 0.12)
    return np.stack((ranges[keep] * np.cos(angles[keep]), ranges[keep] * np.sin(angles[keep])), axis=1)


def true_line_distance(x, y) -> float:
    return min(x - INNER[0], INNER[1] - x, y - INNER[0], INNER[1] - y)


@dataclass
class Result:
    scenario: str
    avoid: bool
    seed: int
    time_s: float = 0.0
    eliminated: bool = False
    contact_s: float = 0.0
    min_line_m: float = math.inf
    field_valid: float = 0.0
    boundary_err_mean_m: float = 0.0
    boundary_err_max_m: float = 0.0
    wrong_far_frames: int = 0
    avoid_s: float = 0.0
    blocked_s: float = 0.0
    captured_s: Optional[float] = None
    phases: dict = field(default_factory=dict)


def _opponent_targets(scenario, opponents, us, t):
    center = (1.8, 1.8)
    around = [(1.8 + 0.45 * math.cos(i * 2.1), 1.8 + 0.45 * math.sin(i * 2.1)) for i in range(3)]
    if scenario == 'race_center':
        return around, 0.22
    if scenario == 'one_chase':
        return [us, around[1], around[2]], 0.22
    if scenario == 'chase_all':  # 가장 나쁜 경우: 셋이 우리만 쫓는다
        return [us, us, us], 0.22
    if scenario == 'wall_row':
        return [(1.25, 0.75), (1.8, 0.75), (2.35, 0.75)], 0.22
    # crowd_wall: 둘이 가까운 벽 앞을 막고 하나가 쫓는다
    return [(0.75, 1.3), (0.75, 1.85), us], 0.18


def run_episode(scenario: str, avoid: bool = True, seed: int = 0, limit_s: float = 45.0, draw=None,
                start=OUR_START, start_yaw=math.radians(45.0)) -> Result:
    rng = np.random.default_rng(seed)
    cfg = Mission2Config(engage_distance_m=2.0)
    field_cfg = FieldConfig()
    controller = Mission2Controller(cfg)
    x, y, yaw = start[0], start[1], start_yaw
    opponents: List[np.ndarray] = [np.array(p, dtype=float) + rng.normal(0.0, 0.03, 2) for p in OPPONENT_STARTS]
    result = Result(scenario, avoid, seed)
    errors = []
    valid_frames = scans = 0
    estimate = None
    clearances = None
    holding = False
    t = 0.0
    while t < limit_s:
        step = int(round(t / DT))
        if step % SCAN_EVERY == 0:
            lidar_x = x - AXLE_AHEAD_OF_LIDAR * math.cos(yaw)
            lidar_y = y - AXLE_AHEAD_OF_LIDAR * math.sin(yaw)
            ranges = raycast(lidar_x, lidar_y, yaw, [tuple(o) for o in opponents], rng)
            clearances = sector_clearances(ranges, ANGLE_MIN, ANGLE_INC, 0.12, 8.0, 0.0, 1.0, 0.12)
            estimate = estimate_field(scan_to_points(ranges), field_cfg)
            scans += 1
            if estimate.valid:
                valid_frames += 1
                error = estimate.boundary_distance_m - max(0.0, true_line_distance(x, y))
                errors.append(error)
                result.wrong_far_frames += error > 0.1

        cube_rel = math.atan2(1.8 - y, 1.8 - x) - yaw
        cube_rel = math.atan2(math.sin(cube_rel), math.cos(cube_rel))
        cube_range = math.hypot(1.8 - x, 1.8 - y)
        cube_seen = not holding and abs(cube_rel) < math.radians(28.0) and cube_range < 2.5
        if cube_seen and cube_range <= cfg.capture_distance_m:
            holding = True
            result.captured_s = t
        obs = Mission2Input(
            now_s=t, enabled=True, scan_age_s=0.05, clearances_m=clearances,
            boundary_valid=estimate.valid, boundary_age_s=0.05,
            boundary_distance_m=estimate.boundary_distance_m,
            boundary_bearing_rad=estimate.boundary_bearing_rad,
            boundary_all_round=estimate.valid,
            boundary_lines=estimate.boundary_lines,
            cube_age_s=0.0 if cube_seen else math.inf,
            cube_range_m=cube_range if cube_seen else None,
            cube_bearing_rad=cube_rel if cube_seen else None,
            cube_confidence=0.9 if cube_seen else 0.0,
            possession=holding, pose_xy_m=(x, y), pose_yaw_rad=yaw,
            threats=estimate.threats if avoid else (),
            avoid_suppressed=cube_seen and cube_range <= 0.5,
        )
        command = controller.step(obs)
        result.phases[command.phase] = result.phases.get(command.phase, 0) + 1
        result.avoid_s += DT * (command.phase == 'AVOID_MOVE')
        result.blocked_s += DT * (command.phase == 'AVOID_BLOCKED')
        yaw += command.angular_rps * DT
        x += command.linear_mps * math.cos(yaw) * DT
        y += command.linear_mps * math.sin(yaw) * DT

        targets, speed = _opponent_targets(scenario, opponents, (x, y), t)
        for i, target in enumerate(targets):
            delta = np.array(target, dtype=float) - opponents[i]
            norm = float(np.hypot(*delta))
            if norm > OUR_RADIUS + OPPONENT_RADIUS - 0.01 or target != (x, y):
                opponents[i] = opponents[i] + delta / max(norm, 1e-6) * min(speed * DT, norm)
        touching = False
        for opponent in opponents:
            delta = np.array((x, y)) - opponent
            norm = float(np.hypot(*delta))
            overlap = OUR_RADIUS + OPPONENT_RADIUS - norm
            if overlap > 0.0 and norm > 1e-6:
                x += float(delta[0]) / norm * overlap
                y += float(delta[1]) / norm * overlap
                touching = True
        x = min(max(x, OUR_RADIUS), ARENA - OUR_RADIUS)
        y = min(max(y, OUR_RADIUS), ARENA - OUR_RADIUS)
        result.contact_s += DT * touching
        line = true_line_distance(x, y)
        result.min_line_m = min(result.min_line_m, line)
        t += DT
        if draw is not None and not draw(x, y, yaw, opponents, estimate, command, t, result):
            break
        if line < 0.0:  # axle over the line: half of the robot is out
            result.eliminated = True
            break
    result.time_s = t
    result.field_valid = valid_frames / max(scans, 1)
    if errors:
        result.boundary_err_mean_m = float(np.mean(np.abs(errors)))
        result.boundary_err_max_m = float(np.max(np.abs(errors)))
    return result


def make_window(title, speed):
    import cv2

    scale, margin = 170, 20
    size = int(ARENA * scale) + 2 * margin

    def pix(px, py):
        return int(margin + px * scale), int(size - margin - py * scale)

    frame_ms = max(1, int(DT * 1000 / speed))

    def draw(x, y, yaw, opponents, estimate, command, t, result):
        img = np.full((size, size, 3), 150, np.uint8)
        cv2.rectangle(img, pix(0, ARENA), pix(ARENA, 0), (60, 60, 60), 3)
        cv2.rectangle(img, pix(INNER[0], INNER[1]), pix(INNER[1], INNER[0]), (0, 220, 255), 2)
        cv2.circle(img, pix(1.8, 1.8), 5, (0, 0, 220), -1)
        for ox, oy in opponents:
            cv2.circle(img, pix(ox, oy), int(OPPONENT_RADIUS * scale), (40, 40, 200), 2)
        color = (0, 0, 255) if command.phase.startswith('AVOID') else (220, 90, 20)
        cv2.circle(img, pix(x, y), int(OUR_RADIUS * scale), color, 2)
        cv2.line(img, pix(x, y), pix(x + 0.2 * math.cos(yaw), y + 0.2 * math.sin(yaw)), color, 2)
        cv2.circle(img, pix(x, y), int(0.6 * scale), (120, 120, 120), 1)
        for rng_m, bearing in estimate.threats:
            px, py = x + rng_m * math.cos(yaw + bearing), y + rng_m * math.sin(yaw + bearing)
            cv2.drawMarker(img, pix(px, py), (0, 255, 255), cv2.MARKER_TILTED_CROSS, 10, 2)
        lines = (f"{title}  t={t:4.1f}s  {command.phase}",
                 f"line est={estimate.boundary_distance_m if estimate.valid else -1:.2f}  "
                 f"true={true_line_distance(x, y):.2f}  walls={'ok' if estimate.valid else 'NONE'}",
                 f"contact {result.contact_s:.1f}s  avoid {result.avoid_s:.1f}s  blocked {result.blocked_s:.1f}s")
        for i, line in enumerate(lines):
            cv2.putText(img, line, (24, 42 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
        cv2.imshow('mission2 avoid sim', img)
        return cv2.waitKey(frame_ms) & 0xFF not in (ord('q'), 27)

    return draw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', choices=SCENARIOS, default=None)
    parser.add_argument('--runs', type=int, default=1)
    parser.add_argument('--speed', type=float, default=4.0)
    parser.add_argument('--no-avoid', action='store_true')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    for scenario in ((args.scenario,) if args.scenario else SCENARIOS):
        for run in range(args.runs):
            seed = args.seed + run
            title = f"{scenario} {'no-avoid' if args.no_avoid else 'avoid'} seed {seed}"
            result = run_episode(scenario, not args.no_avoid, seed, draw=make_window(title, args.speed))
            print(json.dumps(result.__dict__, default=float), flush=True)


if __name__ == '__main__':
    main()
