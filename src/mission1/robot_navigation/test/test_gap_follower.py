import math

from robot_navigation.gap_follower import GapConfig, compute, confirm_near

N = 360
ANGLE_MIN = -math.pi
INC = 2 * math.pi / N
RANGE_MIN = 0.1


def scan(default=3.0, obstacles=()):
    """360점 합성 스캔. obstacles는 (시작 deg, 끝 deg, 거리) 목록, 라이다 기준 각도."""
    ranges = [default] * N
    for i in range(N):
        deg = math.degrees(ANGLE_MIN + i * INC)
        for lo, hi, d in obstacles:
            if lo <= deg <= hi:
                ranges[i] = d
    return ranges


def run(ranges, cfg=None):
    return compute(ranges, ANGLE_MIN, INC, RANGE_MIN, cfg or GapConfig())


def test_open_space_drives_forward():
    cmd = run(scan())
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.target_angle) < math.radians(5)


def test_wall_ahead_stops_and_turns():
    cmd = run(scan(obstacles=[(-30, 30, 0.13)]))
    assert cmd.blocked
    assert cmd.linear == 0.0
    assert cmd.angular != 0.0


def test_obstacle_on_left_turns_right():
    cmd = run(scan(obstacles=[(5, 60, 0.5)]))
    assert cmd.angular < 0


def test_obstacle_on_right_turns_left():
    cmd = run(scan(obstacles=[(-60, -5, 0.5)]))
    assert cmd.angular > 0


def test_corridor_stays_centered():
    # 좌우 0.5 m에 벽이 있는 통로
    cmd = run(scan(obstacles=[(60, 120, 0.5), (-120, -60, 0.5)]))
    assert not cmd.blocked
    assert abs(cmd.target_angle) < math.radians(10)


def test_slows_down_near_front_obstacle():
    far = run(scan(obstacles=[(-5, 5, 1.0)]))
    near = run(scan(obstacles=[(-5, 5, 0.4)]))
    assert near.linear < far.linear


def test_scan_yaw_offset():
    # 라이다가 뒤를 보도록 180도 돌아가 장착된 경우, 라이다 180도 방향이 로봇 정면이다.
    cfg = GapConfig(scan_yaw_deg=180.0)
    cmd = run(scan(obstacles=[(150, 180, 0.13), (-180, -150, 0.13)]), cfg)
    assert cmd.blocked


def test_clockwise_scan_is_mirrored():
    # 스캔 각도가 시계 방향이면 라이다 기준 +각도가 로봇 오른쪽이다 (2026-10-26 실측).
    # 뒤로 돌아간 라이다의 120~170도: 반시계면 로봇 기준 -60~-10도(오른쪽 앞), 시계면 10~60도(왼쪽 앞).
    obstacles = [(120, 170, 0.5)]
    ccw = run(scan(obstacles=obstacles), GapConfig(scan_yaw_deg=180.0))
    cw = run(scan(obstacles=obstacles), GapConfig(scan_yaw_deg=180.0, scan_direction=-1.0))
    assert ccw.angular > 0     # 오른쪽 앞 장애물 → 왼쪽으로
    assert cw.angular < 0      # 왼쪽 앞 장애물 → 오른쪽으로


def test_outputs_within_limits():
    cfg = GapConfig()
    for obstacles in ([], [(5, 80, 0.3)], [(-80, -5, 0.3)], [(-90, 90, 0.15)]):
        cmd = run(scan(obstacles=obstacles), cfg)
        assert 0.0 <= cmd.linear <= cfg.max_linear
        assert abs(cmd.angular) <= max(cfg.max_angular, cfg.turn_in_place)


def test_blocked_keeps_turn_direction():
    # 사방이 막혀 좌우 판단이 애매해도 직전 회전 방향을 유지한다 (도리도리 방지).
    boxed = scan(default=0.2)
    left = run(boxed)
    assert left.blocked
    for prev in (0.6, -0.6):
        cmd = compute(boxed, ANGLE_MIN, INC, RANGE_MIN, GapConfig(), prev_turn=prev)
        assert cmd.blocked
        assert math.copysign(1, cmd.angular) == math.copysign(1, prev)


def test_front_blocked_keeps_turn_direction():
    # 정면이 막혔고 빈 구간이 오른쪽에 있어도, 이미 왼쪽으로 돌던 중이면 계속 왼쪽으로 돈다.
    ranges = scan(obstacles=[(-30, 30, 0.13), (30, 90, 0.18)])
    assert run(ranges).angular < 0
    cmd = compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig(), prev_turn=0.6)
    assert cmd.blocked and cmd.angular > 0


def test_close_point_does_not_block_whole_view():
    # 옆 0.15 m의 점 하나가 시야 전체를 막지 않아야 한다.
    cmd = run(scan(obstacles=[(-90, -85, 0.15)]))
    assert not cmd.blocked
    assert cmd.linear > 0


def test_front_all_invalid_does_not_drive_forward():
    # 정면이 전부 0(무효값)이면 뚫린 곳으로 보지 않고 전진하지 않는다.
    cmd = run(scan(obstacles=[(-20, 20, 0.0)]))
    assert math.isinf(cmd.front_clearance)
    assert cmd.blocked
    assert cmd.linear == 0.0


def test_long_invalid_run_is_not_a_gap():
    # 2026-10-25 실측과 비슷한 경우: 라이다 일부가 넓게 무효값이고 나머지는 벽이 가깝다.
    # 무효 구간을 빈 공간으로 보고 그쪽으로 가면 안 된다.
    cmd = run(scan(default=0.3, obstacles=[(-90, 0, 0.0)]))
    assert cmd.linear == 0.0


def test_self_body_points_are_ignored():
    # self_filter_range(0.12 m)보다 가까운 점은 로봇 몸체로 보고 무시한다.
    cmd = run(scan(obstacles=[(-16, -12, 0.11), (2, 6, 0.105)]))
    assert not cmd.blocked
    assert cmd.linear > 0


def test_flickering_near_points_are_dropped():
    # 2026-10-25 실측: 정면 0.13~0.14 m 점이 스캔마다 다른 자리에 나타남. 무시하고 전진해야 한다.
    prev = scan(obstacles=[(-16, -12, 0.13)])
    cur = scan(obstacles=[(2, 6, 0.14)])
    cmd = run(confirm_near(cur, prev, GapConfig().near_confirm_range))
    assert not cmd.blocked
    assert cmd.linear > 0


def test_persistent_near_wall_stops():
    # 정지 거리 안쪽(0.13 m)의 벽이 두 스캔 연속 보이면 정지한다.
    wall = scan(obstacles=[(-40, 40, 0.13)])
    cmd = run(confirm_near(wall, wall, GapConfig().near_confirm_range))
    assert cmd.blocked
    assert cmd.linear == 0.0


def test_first_scan_near_points_need_confirmation():
    # 직전 스캔이 없으면 가까운 점을 아직 인정하지 않는다 (다음 스캔에서 확인).
    out = confirm_near([0.13, 2.0, 0.5], None, 0.25)
    assert out == [0.0, 2.0, 0.5]


def test_passes_400mm_corridor():
    # 경기장 격자 통로 400 mm (좌우 벽 0.2 m)를 지나갈 수 있어야 한다.
    ranges = []
    for i in range(N):
        a = ANGLE_MIN + i * INC
        r = 5.0
        if math.sin(a) > 1e-6:
            r = min(r, 0.2 / math.sin(a))
        if math.sin(a) < -1e-6:
            r = min(r, -0.2 / math.sin(a))
        ranges.append(r)
    cmd = run(ranges)
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.target_angle) < math.radians(5)


def test_stops_at_stop_distance():
    cfg = GapConfig()
    assert run(scan(obstacles=[(-30, 30, cfg.stop_distance - 0.01)]), cfg).linear == 0.0
    assert run(scan(obstacles=[(-30, 30, cfg.stop_distance + 0.05)]), cfg).linear > 0.0


def test_head_on_wall_stops_at_stop_distance():
    # 정면에 수직인 평평한 벽: stop_distance 바로 앞까지 전진하고, 그 안에서 멈춘다.
    # (카메라 앞면 5 cm 목표. bubble·gap 설정이 정지 거리보다 먼저 멈추게 하지 않는지 확인)
    cfg = GapConfig()

    def wall(d):
        return [d / math.cos(ANGLE_MIN + i * INC) if math.cos(ANGLE_MIN + i * INC) > 1e-6 else 5.0
                for i in range(N)]

    assert run(wall(cfg.stop_distance + 0.02), cfg).linear > 0.0
    assert run(wall(cfg.stop_distance - 0.01), cfg).linear == 0.0


def test_keeps_previous_target_between_similar_openings():
    # 2026-10-25 녹화: 정면이 막히고 좌우에 비슷한 빈 곳이 있으면 스캔마다 목표가 좌우로 뒤집혔다.
    # 직전 목표 쪽을 계속 골라야 한다.
    ranges = scan(default=0.4, obstacles=[(-85, -60, 1.5), (60, 85, 1.5)])
    for prev in (math.radians(70), math.radians(-70)):
        cmd = compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig(), prev_target=prev)
        assert math.copysign(1, cmd.target_angle) == math.copysign(1, prev)


def test_obstacle_within_range_does_not_block_its_direction():
    # 1 m 앞 벽은 그 방향을 1 m까지 갈 수 있는 곳으로 봐야 한다 (예전에는 통째로 막혔다).
    cmd = run(scan(default=1.0))
    assert not cmd.blocked
    assert cmd.linear > 0
    assert abs(cmd.target_angle) < math.radians(10)


def test_invalid_holes_in_wall_are_not_openings():
    # 2026-10-25 녹화: 벽 앞에서 무효값(0) 몇 개가 "1.5 m 뚫림"으로 계산돼 목표가 그 구멍으로 튀었다.
    # 짧은 무효 구간은 양옆 거리로 채워서, 벽 정면의 구멍을 목표로 고르지 않아야 한다.
    # 정면은 0.3 m 벽, 오른쪽에 로봇이 지나갈 만큼 넓게 트인 곳(-110~-40도).
    ranges = scan(default=0.3, obstacles=[(-110, -40, 1.5)])
    for i in range(N):
        deg = math.degrees(ANGLE_MIN + i * INC)
        if -3 <= deg <= 3:
            ranges[i] = 0.0                                      # 벽 정면에 무효값 구멍
    cmd = run(ranges)
    assert cmd.target_angle < math.radians(-30)


def test_ignores_narrow_slit_outside_robot_width():
    # 0.35 m 벽 사이 30도 틈(폭 약 18 cm)은 로봇(반폭 0.12 m)이 못 지나간다.
    # 시야(±90도) 밖 벽도 팽창에 넣어야 이 틈을 갈 곳으로 착각하지 않는다.
    cmd = run(scan(default=0.35, obstacles=[(-90, -60, 1.5)]))
    assert cmd.target_angle > math.radians(-55)


def test_blocked_turns_toward_opening_behind():
    # 2026-10-26 녹화: 갈 곳이 뒤쪽에만 있을 때 아무 쪽으로나 돌다가 170도 가까이 돌았다.
    # 360도에서 가장 적게 돌아도 되는 쪽(여기서는 오른쪽 뒤 -130도)으로 돌아야 한다.
    # 정면은 막혔고, 왼쪽은 기둥 사이 틈이 많아 거리 합은 크지만 로봇이 지나갈 곳이 없다.
    # 갈 곳은 오른쪽 뒤에만 있다. 거리 합으로 고르면 왼쪽으로 돌아 거의 한 바퀴를 돈다.
    ranges = []
    for i in range(N):
        deg = math.degrees(ANGLE_MIN + i * INC)
        if -20 <= deg <= 20:
            ranges.append(0.18)
        elif 20 < deg <= 179:
            ranges.append(1.5 if int(deg) % 15 < 8 else 0.3)
        elif -160 <= deg <= -100:
            ranges.append(1.5)
        else:
            ranges.append(0.3)
    left = sum(r for i, r in enumerate(ranges) if math.sin(ANGLE_MIN + i * INC) > 0)
    right = sum(r for i, r in enumerate(ranges) if math.sin(ANGLE_MIN + i * INC) < 0)
    assert left > right                                         # 시험 조건: 거리 합은 왼쪽이 큼
    cmd = run(ranges)
    assert cmd.blocked
    assert cmd.angular < 0


def test_near_wall_keeps_side_even_if_that_side_is_closed():
    # 벽 앞(slow_distance 안)에서 오른쪽으로 돌던 중이면, 오른쪽이 막혀도 왼쪽으로 넘어가지 않고
    # 오른쪽으로 계속 돈다.
    ranges = scan(default=0.3, obstacles=[(30, 90, 1.5)])       # 왼쪽만 트임
    cmd = compute(ranges, ANGLE_MIN, INC, RANGE_MIN, GapConfig(), prev_target=math.radians(-80))
    assert cmd.angular < 0
    # 직전 목표가 없으면 트인 왼쪽을 고른다.
    assert run(ranges).angular > 0


def test_scattered_invalid_points_are_ignored():
    # 흩어진 무효 점 몇 개는 무시하고 정상 주행한다.
    ranges = scan()
    for i in range(0, N, 15):
        ranges[i] = 0.0
    cmd = run(ranges)
    assert not cmd.blocked
    assert cmd.linear > 0
