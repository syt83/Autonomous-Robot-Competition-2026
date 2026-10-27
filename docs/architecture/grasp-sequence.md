# 접근·확보 상태 머신

`grasp_sequencer` 노드의 동작을 설명한다. 입력은 [cube_detector](perception.md)가 발행하는 `/perception/cube`이며, 제어권 이전 방식은 [인터페이스 정의](perception.md#인터페이스-정의)를 따른다.

![접근·확보 상태 천이 다이어그램](../images/grasp-state-machine.png)

*그림 3. 접근·확보 상태 천이*

<details>
<summary>한글 다이어그램 (mermaid 텍스트 소스)</summary>

```mermaid
stateDiagram-v2
    direction LR

    Align: ALIGN 방향 정렬
    Approach: APPROACH 카메라 접근
    BlindCreep: BLIND_CREEP ToF 서행
    Close: CLOSE 서보 닫기
    Verify: VERIFY 스위치 확인
    Secured: 확보 완료
    Failed: 실패 보고

    [*] --> Align
    Align --> Approach: 정렬 완료
    Approach --> BlindCreep: 사각지대 진입
    Approach --> Align: 1초 미검출
    BlindCreep --> Close: ToF 40mm 이하
    Close --> Verify
    Verify --> Secured: 스위치 ON
    Verify --> Align: 재시도
    Verify --> Failed: 3회 초과
    Secured --> Failed: 운반 중 이탈
    Secured --> [*]
    Failed --> [*]
```

</details>

| 상태 | 동작 | 주 센서 |
|---|---|---|
| `ALIGN` | 제자리 회전, 방위각 5° 이내 정렬 | 카메라 |
| `APPROACH` | 0.08 m/s 전진, 방위각 P 제어 | 카메라 |
| `BLIND_CREEP` | 0.05 m/s 서행 | ToF |
| `CLOSE` | 서보 닫기 | ToF |
| `VERIFY` | 0.5초 내 스위치 확인 | 마이크로스위치 |

`APPROACH`의 속도를 0.08 m/s로 제한한 이유는 카메라 지연이다. 1초 이상 큐브를 놓치면 중단하고 주행 노드에 제어권을 반환한다.

`BLIND_CREEP`은 이 설계에서 가장 취약한 구간이다. 큐브가 집게 내부로 진입하면 카메라 시야에서 벗어나고, 깊이 센서도 근거리에서는 값을 산출하지 못한다. ToF 단독 의존 구간이므로 사선·정면 진입과 다양한 조명 조건에서 반복 시험하여 성공률을 정량적으로 측정해야 한다. 이 구간에서 실패하면 큐브를 밀어내는 결과가 된다.

그리퍼 서보는 Feetech STS3215(위치·부하 피드백 있음)로 바뀌었다(이전 설계는 피드백이 없는 MG90S). 닫을 때 큐브가 끼면 닫힘 위치에 못 가고 멈추므로, 멈춘 위치로 파지 여부를 1차 판정할 수 있다(`gripper_node`의 `grasp_margin`). 마이크로스위치는 운반 중 이탈 감지와 이중 확인용으로 둔다.

재시도는 최대 3회로 제한한다. 초과 시 주행 노드에 실패를 보고하여 다른 접근 각도로 재시도하게 한다. 무한 재시도는 제한 시간 10분을 소진한다.

확보 이후 운반 중 스위치가 해제되면 즉시 `LOST`를 발행한다. 임무 1에서 복귀 중 큐브를 유실한 사실을 인지하지 못하는 것이 최악의 실패 시나리오다.
