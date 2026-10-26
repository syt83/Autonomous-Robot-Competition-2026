import math

from robot_navigation.gap_follower import GapConfig
from robot_navigation.local_planner import plan

N = 430
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N
RANGE_MIN = 0.1
ROOM = [((-3, -3), (3, -3)), ((3, -3), (3, 3)), ((3, 3), (-3, 3)), ((-3, 3), (-3, -3))]


def raycast(segments=(), circles=(), max_range=12.0):
    """로봇(원점, 정면 +x)에서 N개 광선을 쏴서 합성 스캔을 만든다. segments: ((x1,y1),(x2,y2)),
    circles: ((cx,cy), r)."""
    ranges = []
    for i in range(N):
        a = ANGLE_MIN + i * INC
        dx, dy = math.cos(a), math.sin(a)
        best = max_range
        for (x1, y1), (x2, y2) in segments:
            ex, ey = x2 - x1, y2 - y1
            den = dx * ey - dy * ex
            if abs(den) < 1e-12:
                continue
            t = (x1 * ey - y1 * ex) / den
            u = (x1 * dy - y1 * dx) / den
            if t > 0 and 0 <= u <= 1:
                best = min(best, t)
        for (cx, cy), r in circles:
            b = dx * cx + dy * cy
            c = cx * cx + cy * cy - r * r
            disc = b * b - c
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        ranges.append(best)
    return ranges


def run(ranges, cfg=None, **kw):
    return plan(ranges, ANGLE_MIN, INC, RANGE_MIN, cfg or GapConfig(), **kw)


def test_open_room_drives_forward():
    cmd = run(raycast(ROOM))
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.target_angle) < math.radians(10)


def test_passes_400mm_corridor():
    walls = [((-1, 0.2), (2, 0.2)), ((-1, -0.2), (2, -0.2))]
    cmd = run(raycast(ROOM + walls))
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.target_angle) < math.radians(10)


def test_head_on_wall_inside_stop_distance_stops():
    cfg = GapConfig()
    wall = [((cfg.stop_distance - 0.02, -2), (cfg.stop_distance - 0.02, 2))]
    cmd = run(raycast(ROOM + wall), cfg)
    assert cmd.blocked
    assert cmd.linear == 0.0


def test_corridor_exit_with_pole_goes_out_not_back():
    # 2026-10-26 녹화 재현: 폭 약 40 cm 통로, 뒤는 막힘, 앞 0.4 m에서 통로가 끝나고
    # 출구 가운데(0.66 m)에 기둥이 있다. 출구 너머는 트인 방이다.
    # gap 방식은 여기서 돌아서서 통로 안을 왔다 갔다 했다. 출구 쪽으로 나가야 한다.
    walls = [((-0.9, 0.24), (0.45, 0.24)), ((-0.9, -0.18), (0.42, -0.18)),
             ((-0.9, -0.18), (-0.9, 0.24))]
    pole = [((0.66, 0.0), 0.03)]
    cmd = run(raycast(ROOM + walls, pole))
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.goal_angle) < math.radians(90)      # 목표가 출구 쪽 (뒤로 돌아서지 않음)


def test_turns_into_side_exit_instead_of_dead_end_pocket():
    # 폭 40 cm 통로가 정면 0.8 m에서 막혀 있고(주머니), 진짜 출구는 0.1~0.5 m 앞 오른쪽 옆길이다.
    # 경기장 격자 미로에서 흔한 모양이다. gap 방식은 직선으로 가장 깊은 정면(주머니)으로 가서
    # 끝에서 돌아서게 된다. grid 방식은 옆길을 거쳐 더 먼 곳까지 갈 수 있음을 알고 오른쪽으로 꺾는다.
    from robot_navigation.gap_follower import compute
    sx = 0.2
    shift = lambda p: (p[0] - sx, p[1])  # noqa: E731
    walls = [((-1.0, 0.2), (1.0, 0.2)), ((1.0, 0.2), (1.0, -0.2)), ((-1.0, -0.2), (0.3, -0.2)),
             ((0.7, -0.2), (1.0, -0.2)), ((0.3, -0.2), (0.3, -2.5)), ((0.7, -0.2), (0.7, -2.5)),
             ((-1.0, 0.2), (-1.0, -0.2))]
    ranges = raycast([(shift(a), shift(b)) for a, b in ROOM + walls])
    assert abs(compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig()).target_angle) < math.radians(5)
    cmd = run(ranges)
    assert not cmd.blocked
    assert cmd.target_angle < math.radians(-30)


def test_dead_end_turns_around():
    # 앞이 막힌 통로, 뒤가 트임: 목표는 뒤쪽이고 전진하지 않고 돌아선다.
    walls = [((-2, 0.2), (0.5, 0.2)), ((-2, -0.2), (0.5, -0.2)), ((0.5, -0.2), (0.5, 0.2))]
    cmd = run(raycast(ROOM + walls))
    assert abs(cmd.goal_angle) > math.radians(90)
    assert cmd.linear < 0.02
    assert abs(cmd.angular) > 0.5


def test_keeps_previous_goal_between_equal_exits():
    # 앞이 막혔고 좌우로 같은 통로가 열린 T자: 직전 목표 쪽을 계속 고른다.
    walls = [((0.5, -3), (0.5, 3)), ((-3, 0.25), (0.25, 0.25)), ((-3, -0.25), (0.25, -0.25)),
             ((0.25, 0.25), (0.25, 3)), ((0.25, -0.25), (0.25, -3))]
    ranges = raycast(ROOM + walls)
    for prev in (math.radians(80), math.radians(-80)):
        cmd = run(ranges, prev_target=prev)
        assert math.copysign(1, cmd.goal_angle) == math.copysign(1, prev)


def test_no_scan_points_does_not_move():
    cmd = run([0.0] * N)
    assert cmd.linear == 0.0


def test_driving_along_wall_keeps_full_speed():
    # 2026-10-26: 벽 옆을 나란히 갈 때 정면 ±20도 부채꼴에 옆벽이 들어와 감속하고 멈춰 돌아섰다.
    # 정면 거리는 로봇 폭 직사각형으로 재므로 옆벽(로봇 중심에서 0.12 m)은 막지 않아야 한다.
    from robot_navigation.gap_follower import compute
    wall = [((-2, 0.12), (2.5, 0.12))]
    ranges = raycast(ROOM + wall)
    for cmd in (compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig()), run(ranges)):
        assert not cmd.blocked
        assert cmd.linear > 0.9 * GapConfig().max_linear


def test_front_corner_obstacle_stops():
    # 정면 25도, 0.21 m 기둥: 부채꼴(±20도) 밖이지만 로봇 앞 모서리(y 0.09) 경로 안이다. 멈춰야 한다.
    from robot_navigation.gap_follower import compute
    a = math.radians(25)
    pole = [((0.21 * math.cos(a), 0.21 * math.sin(a)), 0.01)]
    ranges = raycast(ROOM, pole)
    cmd = compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig())
    assert cmd.front_clearance < GapConfig().stop_distance
    assert cmd.linear == 0.0
