"""잡은 큐브를 아직 들고 있는지 판단하는 로직. ROS에 의존하지 않는다 (gripper_node가 쓴다).

잡은 뒤에는 목표 위치가 "멈춘 자리(contact)"라서(grip_squeeze 0) 큐브가 빠져도 집게가 움직이지 않을 수 있다.
그래서 두 단계로 본다.
  1. 수동 감시(HoldWatch): 위치를 계속 읽어 contact에서 suspect_move 넘게 벗어나거나 읽기 실패가
     suspect_samples번 이어지면 확인을 요청한다. 상대가 큐브를 잡아당기면 집게가 끌려가는 경우다.
  2. 확인(probe): 목표를 닫는 쪽으로 probe_steps만큼 옮겨 본다. 큐브가 있으면 막혀서 덜 가고,
     없으면 목표까지 간다. 막혔으면 들고 있는 것이다. 다 갔으면 gripper_node가 끝까지 닫아 한 번 더 확인한다
     (잘못 "놓침"으로 보면 임무 노드가 집게를 열어 큐브를 떨어뜨리므로 두 번 확인한다).
"""
import time
from dataclasses import dataclass
from typing import Optional


@dataclass(frozen=True)
class HoldConfig:
    suspect_move: int = 40        # contact에서 이만큼(단계) 넘게 벗어나면 의심
    suspect_samples: int = 3      # 의심이 이만큼 연속이어야 확인한다
    probe_steps: int = 60         # 확인할 때 닫는 쪽으로 옮기는 목표 거리(단계)
    probe_time_s: float = 0.25    # 목표를 옮긴 뒤 위치를 읽기까지 기다리는 시간
    probe_free_tolerance: int = 15  # 목표까지 이만큼 안쪽으로 가면 "막히지 않음"으로 본다


class HoldWatch:
    """잡은 동안의 수동 감시. update()가 이유 문자열을 돌려주면 확인(probe)할 때다."""

    def __init__(self, cfg: HoldConfig, contact: int):
        self.cfg, self.contact = cfg, int(contact)
        self.count = 0

    def update(self, position: Optional[int]) -> Optional[str]:
        """position이 None이면 읽기 실패다."""
        if position is None:
            reason = 'servo read failed'
        elif abs(int(position) - self.contact) > self.cfg.suspect_move:
            reason = f'jaw moved {int(position) - self.contact:+d} from contact {self.contact}'
        else:
            self.count = 0
            return None
        self.count += 1
        if self.count < self.cfg.suspect_samples:
            return None
        self.count = 0
        return reason


def probe(servo, contact: int, direction: int, cfg: HoldConfig, sleep=time.sleep):
    """닫는 쪽으로 probe_steps만큼 목표를 옮겨 보고 (막히지 않음, 위치)를 돌려준다.

    servo는 torque(on), set_goal(position), position()이 있으면 된다. 과부하 보호로 토크가 풀려 있으면
    집게가 안 움직여 "막힘"으로 잘못 보므로 먼저 토크를 켠다. 목표는 그대로 두므로 호출한 쪽이 되돌린다.
    """
    servo.torque(True)
    servo.set_goal(int(contact) + direction * cfg.probe_steps)
    sleep(cfg.probe_time_s)
    position = servo.position()
    advance = (position - int(contact)) * direction
    return advance >= cfg.probe_steps - cfg.probe_free_tolerance, position


def possession_of(state: str) -> Optional[bool]:
    """gripper_node ~/state 값을 임무 노드의 possession(True/False/None)으로 바꾼다."""
    if state == 'HOLDING':
        return True
    if state in ('OPEN', 'EMPTY', 'LOST'):
        return False
    return None
