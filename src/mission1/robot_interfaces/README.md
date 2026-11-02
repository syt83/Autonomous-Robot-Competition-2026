# robot_interfaces

팀 공용 메시지 정의입니다. 인지(A)와 내비게이션(B)이 같이 씁니다.

| 메시지 | 토픽 | 발행 | 구독 |
|---|---|---|---|
| `robot_interfaces/msg/Cube` | `/perception/cube` | `cube_perception/cube_node` (A) | 주행 노드 (B) |

필드와 상태 값은 [`msg/Cube.msg`](msg/Cube.msg)에 있습니다. 좌표는 `base_link` 기준 X 전방, Y 좌측(m), 방위각은 왼쪽이 +입니다. `header.stamp`는 카메라 캡처 시각입니다.

접근·확보 액션(`/approach_cube`)은 `grasp_sequencer`를 만들 때 이 패키지에 추가합니다.

**아직 `tests/`에 둡니다.** 실기 확인이 끝나면 `src/robot_interfaces`로 옮깁니다.
