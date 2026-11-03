"""Feetech STS 시리즈 버스 서보(STS3215) 최소 드라이버. ROS에 의존하지 않는다.

SO-ARM 팔로워 집게와 같은 구성: STS3215 + USB 버스 서보 어댑터(CH343, /dev/ttyACM*), 1 Mbps.
패킷: FF FF ID LEN INSTR PARAM... CHECKSUM, CHECKSUM = ~(ID + LEN + INSTR + PARAM 합) & 0xFF.
2바이트 값은 리틀 엔디언이다. 부호 있는 값은 Feetech SCServo 라이브러리(SMS_STS)와 같이 읽는다:
속도·전류는 15번 비트, 부하는 10번 비트가 방향이다.
"""
import time

import serial

PING, READ, WRITE = 0x01, 0x02, 0x03

# STS 메모리 주소
MODEL = 3
ID = 5
TORQUE_ENABLE = 40
ACCELERATION = 41
GOAL_POSITION = 42
GOAL_SPEED = 46
TORQUE_LIMIT = 48
PRESENT_POSITION = 56
PRESENT_SPEED = 58
PRESENT_LOAD = 60
PRESENT_VOLTAGE = 62
PRESENT_TEMPERATURE = 63
MOVING = 66
PRESENT_CURRENT = 69


class ServoError(RuntimeError):
    pass


def _signed(value, bit=15):
    """bit번 비트를 방향(부호)으로 쓰는 값을 정수로 바꾼다.

    부하(PRESENT_LOAD)는 bit=10이다. 15번 비트로 읽으면 반대 방향 부하 -32가 1056으로 읽힌다
    (2026-10-29 로그의 "부하 1056", "1048").
    """
    flag = 1 << bit
    return -(value & ~flag & 0xFFFF) if value & flag else value


class StsBus:
    def __init__(self, port, baud=1_000_000, timeout=0.02):
        self.serial = serial.Serial(port, baud, timeout=timeout)

    def close(self):
        self.serial.close()

    def _transfer(self, servo_id, instr, params, reply_params):
        body = [servo_id, len(params) + 2, instr, *params]
        packet = bytes([0xFF, 0xFF, *body, (~sum(body)) & 0xFF])
        s = self.serial
        s.reset_input_buffer()
        s.write(packet)
        s.flush()
        want = 6 + reply_params
        data = s.read(want + len(packet))
        # 어댑터에 따라 보낸 패킷이 그대로 돌아오기도 해서 건너뛴다
        if data[:len(packet)] == packet:
            data = data[len(packet):]
        start = data.find(b'\xff\xff')
        if start < 0 or len(data) - start < want:
            raise ServoError(f'ID {servo_id} 응답 없음')
        reply = data[start:start + want]
        if reply[2] != servo_id or ((~sum(reply[2:-1])) & 0xFF) != reply[-1]:
            raise ServoError(f'ID {servo_id} 응답 오류')
        if reply[4] & 0x7F:
            # 오류 비트(과부하, 과열, 전압 등)
            raise ServoError(f'ID {servo_id} 상태 오류 0x{reply[4]:02x}')
        return reply[5:-1]

    def ping(self, servo_id):
        try:
            self._transfer(servo_id, PING, (), 0)
            return True
        except ServoError:
            return False

    def read(self, servo_id, addr, size):
        data = self._transfer(servo_id, READ, (addr, size), size)
        return data[0] if size == 1 else data[0] | data[1] << 8

    def write(self, servo_id, addr, value, size):
        params = (addr, value & 0xFF) if size == 1 else (addr, value & 0xFF, (value >> 8) & 0xFF)
        self._transfer(servo_id, WRITE, params, 0)


class StsServo:
    """서보 하나. 위치는 0~4095(한 바퀴), 속도는 단계/초."""

    def __init__(self, bus, servo_id):
        self.bus, self.id = bus, servo_id

    def torque(self, on):
        self.bus.write(self.id, TORQUE_ENABLE, 1 if on else 0, 1)

    def set_torque_limit(self, limit):
        """최대 토크(0~1000, 1000이 100%). 잡을 때 큐브와 기구를 누르는 힘을 줄인다."""
        self.bus.write(self.id, TORQUE_LIMIT, int(limit), 2)

    def move(self, position, speed=0, acceleration=0):
        """목표 위치로 보낸다. speed, acceleration이 0이면 최대."""
        self.bus.write(self.id, ACCELERATION, int(acceleration), 1)
        self.bus.write(self.id, GOAL_SPEED, int(speed), 2)
        self.bus.write(self.id, GOAL_POSITION, int(position), 2)

    def set_goal(self, position):
        """속도·가속은 그대로 두고 목표 위치만 바꾼다."""
        self.bus.write(self.id, GOAL_POSITION, int(position), 2)

    def position(self):
        return self.bus.read(self.id, PRESENT_POSITION, 2)

    def load(self):
        """현재 부하(-1000~1000, 0.1% 단위). 부호는 방향이다."""
        return _signed(self.bus.read(self.id, PRESENT_LOAD, 2), bit=10)

    def current(self):
        """현재 전류(단계). STS3215는 1단계가 약 6.5 mA다."""
        return _signed(self.bus.read(self.id, PRESENT_CURRENT, 2))

    def moving(self):
        return bool(self.bus.read(self.id, MOVING, 1))

    def status(self):
        return {
            'model': self.bus.read(self.id, MODEL, 2),
            'position': self.position(),
            'load': self.load(),
            'voltage_v': self.bus.read(self.id, PRESENT_VOLTAGE, 1) / 10.0,
            'temperature_c': self.bus.read(self.id, PRESENT_TEMPERATURE, 1),
            'torque_on': bool(self.bus.read(self.id, TORQUE_ENABLE, 1)),
        }

    def move_and_wait(self, position, speed, acceleration, timeout_s, settle_s=0.15):
        """목표 위치로 보내고, 멈출 때까지(또는 timeout_s) 기다린 뒤 최종 위치를 돌려준다.

        큐브를 잡으면 목표에 못 가고 멈춘다. 멈춤은 위치가 settle_s 동안 변하지 않는 것으로 판단한다.
        """
        # 과부하 보호로 토크가 풀렸을 수 있어서 움직일 때마다 다시 켠다
        self.torque(True)
        self.move(position, speed, acceleration)
        end = time.monotonic() + timeout_s
        last, still_since = None, None
        time.sleep(0.05)
        while time.monotonic() < end:
            pos = self.position()
            if last is not None and abs(pos - last) <= 2:
                still_since = still_since or time.monotonic()
                if time.monotonic() - still_since >= settle_s:
                    return pos
            else:
                still_since = None
            last = pos
            time.sleep(0.02)
        return self.position()

    def hold(self, contact, direction, squeeze, load_max):
        """잡은 자리(contact)에서 squeeze 단계만 더 누르는 위치를 목표로 바꿔, 부하가 load_max 이하가 되게 한다.

        STS3215는 부하가 과부하 기준(2026-10-27 이 서보: 25%)을 보호 시간 넘게 넘으면 토크를 풀어 버린다.
        큐브를 잡은 채 닫힘 위치를 목표로 두면 토크 제한까지 계속 밀어서 곧 풀리고 다시 열리지 않는다.
        direction은 닫는 방향(위치가 늘면 +1, 줄면 -1). 실제로 쓴 squeeze와 부하를 돌려준다.
        """
        while True:
            self.bus.write(self.id, GOAL_POSITION, int(contact + direction * squeeze), 2)
            time.sleep(0.3)
            load = abs(self.load())
            if load <= load_max or squeeze <= 0:
                return squeeze, load
            squeeze = max(0, squeeze - 5)
