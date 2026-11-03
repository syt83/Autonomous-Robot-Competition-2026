import math

import numpy as np
import pytest

from mission2.field import estimate_field
from mission2.tracker import Opponent, OpponentTracker, TrackerConfig, approaching

DT = 1.0 / 11.5   # YDLIDAR X4 Pro 스캔 주기


def run(tracker, paths, seconds, noise=0.0, seed=0, drop=()):
    """paths: 시각 → (x, y) 함수 목록. drop: 측정을 빼먹을 (시작, 끝) 구간."""
    rng = np.random.default_rng(seed)
    out = ()
    t = 0.0
    while t < seconds:
        zs = []
        for path in paths:
            if any(a <= t < b for a, b in drop):
                continue
            x, y = path(t)
            zs.append((x + rng.normal(0, noise), y + rng.normal(0, noise)))
        out = tracker.update(t, zs)
        t += DT
    return out, t - DT


def test_constant_velocity_target_converges():
    tracker = OpponentTracker()
    tracks, _ = run(tracker, [lambda t: (0.5 + 0.3 * t, 1.0)], 3.0, noise=0.03)
    (track,) = tracks
    assert track.confirmed
    # acceleration_sigma 1.0, 위치 잡음 3 cm에서 속도 오차 95%가 약 0.09 m/s (30회 측정)
    assert track.vx == pytest.approx(0.3, abs=0.1)
    assert track.vy == pytest.approx(0.0, abs=0.1)


def test_single_blip_is_not_confirmed_and_disappears():
    tracker = OpponentTracker()
    tracks = tracker.update(0.0, [(1.0, 1.0)])
    assert len(tracks) == 1 and not tracks[0].confirmed
    tracker.update(0.1, [])
    tracker.update(0.2, [])
    assert tracker.update(0.4, []) == ()
    assert tracker.confirmed() == ()


def test_confirms_after_three_of_five():
    tracker = OpponentTracker(TrackerConfig(confirm_hits=3, confirm_window=5))
    seen = [tracker.update(i * DT, [(1.0, 1.0)])[0].confirmed for i in range(3)]
    assert seen == [False, False, True]


def test_coasts_through_short_occlusion_with_same_id():
    tracker = OpponentTracker(TrackerConfig(coast_s=1.0))
    tracks, _ = run(tracker, [lambda t: (0.3 * t, 0.0)], 4.0, drop=[(2.0, 2.7)])
    (track,) = tracks
    assert track.track_id == 1 and track.confirmed
    assert track.x == pytest.approx(0.3 * 4.0 - 0.3 * DT, abs=0.05)


def test_long_occlusion_drops_track():
    tracker = OpponentTracker(TrackerConfig(coast_s=1.0))
    run(tracker, [lambda t: (1.0, 1.0)], 1.0)
    tracker.update(1.0, [])
    assert tracker.update(2.2, []) == ()


def test_two_robots_crossing_keep_their_ids():
    tracker = OpponentTracker()
    a = lambda t: (0.0 + 0.3 * t, 0.15)     # noqa: E731  왼쪽에서 오른쪽
    b = lambda t: (3.0 - 0.3 * t, -0.15)    # noqa: E731  반대 방향, 0.3 m 옆
    tracks, _ = run(tracker, [a, b], 9.0, noise=0.02)
    by_id = {o.track_id: o for o in tracks}
    assert set(by_id) == {1, 2}
    assert by_id[1].vx > 0.2 and by_id[2].vx < -0.2


def test_far_jump_starts_a_new_track():
    tracker = OpponentTracker(TrackerConfig(gate_m=0.5))
    for i in range(5):
        tracker.update(i * DT, [(1.0, 1.0)])
    tracks = tracker.update(5 * DT, [(2.0, 1.0)])
    assert {o.track_id for o in tracks} == {1, 2}


def test_speed_is_capped():
    tracker = OpponentTracker(TrackerConfig(max_speed_mps=1.0, gate_m=0.5))
    run(tracker, [lambda t: (3.0 * t, 0.0)], 0.6)
    assert all(o.speed <= 1.0 + 1e-9 for o in tracker.confirmed())


def test_confirmed_predicts_to_query_time():
    tracker = OpponentTracker()
    _, last = run(tracker, [lambda t: (0.3 * t, 0.0)], 3.0)
    (now,) = tracker.confirmed()
    (later,) = tracker.confirmed(last + 1.0)
    assert later.x - now.x == pytest.approx(0.3, abs=0.05)


def test_closing_speed_and_approaching_filter():
    toward = Opponent(1, 1.0, 0.0, -0.3, 0.0, True, 0.0, 10)
    away = Opponent(2, -1.0, 0.0, -0.3, 0.0, True, 0.0, 10)
    still = Opponent(3, 0.0, 1.0, 0.0, 0.0, True, 0.0, 10)
    assert toward.closing_speed((0.0, 0.0)) == pytest.approx(0.3)
    assert away.closing_speed((0.0, 0.0)) == pytest.approx(-0.3)
    assert approaching([toward, away, still], (0.0, 0.0), 0.1) == (toward,)


def test_rejects_time_going_backwards():
    tracker = OpponentTracker()
    tracker.update(1.0, [])
    with pytest.raises(ValueError):
        tracker.update(0.5, [])


def test_field_reports_object_centres_in_threat_order():
    # 반지름 0.15 m 원통의 앞면: 점은 앞쪽 면에만 있다
    angles = np.linspace(math.radians(120), math.radians(240), 15)
    points = np.column_stack([1.0 + 0.15 * np.cos(angles), 0.15 * np.sin(angles)])
    field = estimate_field(points)
    assert len(field.threats) == len(field.threat_centers) == 1
    (rng, _), (cx, cy) = field.threats[0], field.threat_centers[0]
    assert rng == pytest.approx(0.85, abs=0.01)          # 가장 가까운 점
    assert 0.85 < cx < 1.0 and cy == pytest.approx(0.0, abs=0.01)


def test_closest_approach_of_passing_and_incoming_robots():
    passing = Opponent(1, 1.0, 0.6, -0.35, 0.0, True, 0.0, 10)
    incoming = Opponent(2, 1.0, 0.0, -0.5, 0.0, True, 0.0, 10)
    still = Opponent(3, 0.7, 0.0, 0.0, 0.0, True, 0.0, 10)
    d, t = passing.closest_approach((0.0, 0.0), 5.0)
    assert d == pytest.approx(0.6) and t == pytest.approx(1.0 / 0.35)
    assert incoming.closest_approach((0.0, 0.0), 1.0) == (pytest.approx(0.5), pytest.approx(1.0))  # 시간 한도
    assert still.closest_approach((0.0, 0.0), 2.5) == (pytest.approx(0.7), 0.0)
