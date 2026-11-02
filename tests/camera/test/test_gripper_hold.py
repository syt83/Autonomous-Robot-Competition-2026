import pytest

from cube_perception.gripper_hold import HoldConfig, HoldWatch, possession_of, probe

CONTACT = 2105   # 50 mm 큐브를 잡고 멈춘 위치 (gripper.yaml)
CLOSE = 1770
DIRECTION = -1   # 닫을수록 숫자가 준다


class FakeServo:
    """큐브가 있으면 contact보다 더 닫히지 않고, 없으면 목표(최대 CLOSE)까지 간다."""

    def __init__(self, cube=True, torque_on=True, compliance=8):
        self.cube, self.torque_on, self.compliance = cube, torque_on, compliance
        self.pos, self.goal = CONTACT, CONTACT

    def torque(self, on):
        self.torque_on = on

    def set_goal(self, position):
        self.goal = position

    def position(self):
        if self.torque_on:
            target = max(self.goal, CLOSE)
            if self.cube:
                target = max(target, CONTACT - self.compliance)
            self.pos = target
        return self.pos


def no_sleep(_):
    pass


def test_watch_ignores_small_jitter_around_contact():
    watch = HoldWatch(HoldConfig(), CONTACT)
    for offset in (0, 5, -12, 30, -40, 0):
        assert watch.update(CONTACT + offset) is None


def test_watch_needs_consecutive_suspect_samples():
    watch = HoldWatch(HoldConfig(suspect_samples=3), CONTACT)
    assert watch.update(CONTACT + 100) is None
    assert watch.update(CONTACT + 100) is None
    assert watch.update(CONTACT) is None          # 한 번 돌아오면 처음부터
    assert watch.update(CONTACT + 100) is None
    assert watch.update(CONTACT + 100) is None
    assert 'jaw moved +100' in watch.update(CONTACT + 100)


def test_watch_counts_read_failures():
    watch = HoldWatch(HoldConfig(suspect_samples=2), CONTACT)
    assert watch.update(None) is None
    assert watch.update(None) == 'servo read failed'


def test_probe_blocked_when_cube_is_still_held():
    free, position = probe(FakeServo(cube=True), CONTACT, DIRECTION, HoldConfig(), sleep=no_sleep)
    assert not free
    assert position == CONTACT - 8


def test_probe_free_when_cube_was_taken():
    free, position = probe(FakeServo(cube=False), CONTACT, DIRECTION, HoldConfig(), sleep=no_sleep)
    assert free
    assert position == CONTACT - 60


def test_probe_turns_torque_on_first():
    # 토크가 풀린 채 확인하면 집게가 안 움직여 "막힘(잡고 있음)"으로 잘못 본다
    servo = FakeServo(cube=False, torque_on=False)
    free, _ = probe(servo, CONTACT, DIRECTION, HoldConfig(), sleep=no_sleep)
    assert servo.torque_on
    assert free


def test_probe_near_close_limit_is_free_even_if_capped():
    # 잡은 자리가 닫힘 끝 근처면 목표가 CLOSE에 막힌다. 그래도 tolerance 안이면 빈손으로 본다
    servo = FakeServo(cube=False)
    contact = CLOSE + 50
    free, _ = probe(servo, contact, DIRECTION, HoldConfig(probe_steps=60, probe_free_tolerance=15), sleep=no_sleep)
    assert (servo.pos - contact) * DIRECTION == 50
    assert free   # 50단계 갔고 기준은 60 - 15 = 45


@pytest.mark.parametrize('state, expected', [
    ('HOLDING', True), ('OPEN', False), ('EMPTY', False), ('LOST', False),
    ('MOVING', None), ('UNKNOWN', None), ('UNCONFIGURED', None), ('garbage', None),
])
def test_possession_of_state(state, expected):
    assert possession_of(state) is expected
