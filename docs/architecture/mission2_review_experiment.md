# 임무 2 규정 검토 후 별도 실험

기존 파일을 교체하지 않는 ROS 비의존 실험이다. 모터·그리퍼 서비스를 호출하지 않는다.
규정안 기준이며 확정 규정 준수나 실물 안전성을 보장하지 않는다.

## 파일과 실행

- `tests/Lidar/robot_navigation/robot_navigation/mission2_review_experiment.py`: 이전 BT/Kalman/MPPI를 감싸는 새 제어기
- `tests/Lidar/robot_navigation/config/mission2_review_experiment.yaml`: 제출 전 확정할 새 설정
- `tests/Lidar/robot_navigation/test/test_mission2_review_experiment.py`: 합성 회귀 시험

저장소 루트에서:

```bash
python3 -m pytest -q tests/Lidar/robot_navigation/test/test_mission2_review_experiment.py
```

Python 호출 예시(패키지 설치 또는 PYTHONPATH 설정 필요):

```python
from robot_navigation.mission2_review_experiment import (
    Mission2ReviewExperiment, ReviewInput, load_review_config,
)

config = load_review_config("tests/Lidar/robot_navigation/config/mission2_review_experiment.yaml")
controller = Mission2ReviewExperiment(config)
# observation은 기존 ExperimentObservation 형식의 실제 센서 스냅샷이다.
# 신뢰할 수 없는 값을 안전 입력으로 꾸며 넣지 않는다.
decision = controller.step(ReviewInput(observation=observation))
# 기본 입력만으로는 WAIT_START 또는 정지가 반환된다. 모터 연결은 하지 않는다.
```

## 보완한 행동

1. enabled만으로 출발하지 않고 승인된 온보드 시작 이벤트를 기다린다. 이벤트를 감지하는 하드웨어/ROS 어댑터는 구현하지 않았다. 경기 중 PC에서 서비스 호출을 보내는 의미가 아니다.
2. 경기 타이머는 시작 이벤트 시점 기준이다. 센서 누락으로 정지해도 초기화하지 않는다. 종료와 시계 역행은 새 인스턴스 생성 전까지 유지한다. 300초 본 경기와 180초 재경기, 3팀/4팀을 사전 설정할 수 있다.
3. 그리퍼 close 성공 래치 대신 신선한 지속 파지 증거를 요구한다. 미확정·stale이면 정지하고, 유실 보고가 들어오면 방어를 해제한다. 실제 파지 센서/유실 검출기는 추가하지 않았다.
4. 경계 미검출을 안전으로 간주하지 않는다. 같은 좌표계에서 검증된 내부 탈락선 사각형과 신선한 위치가 있어야 지도 기반 판단을 허용한다. 차체 반경·위치 오차·경계 여유를 네 변에 적용한다. 보이는 가까운 경계도 추가 제약으로 사용한다.
5. 원래 MPPI 결과를 출력하기 전에 해당 최종 명령을 다시 전개해 내부 경계, 8방향 장애물, 알 수 없는 섹터, 접근하는 상대를 검사한다. 상대 위치 불확실성은 관측 나이와 설정된 가속도 상한에 따라 늘린다. 후보 평균이 안전하다고 가정하지 않는다.
6. 상대 보유 증거 수용 기준을 별도 설정으로 제공한다. 기본 0.75는 기존 detector의 0.80 증거를 통과시키지만, 이 수치는 실제 정확도를 의미하지 않는다. 실제 측정에 따라 제출 전에 결정해야 한다.

## 입력 계약

- `start_signal`: 사전 승인된 로컬 시작 이벤트. 심판 시작 절차는 주최측 확인 필요.
- `grasp_confirmed`, `grasp_age_s`: 지속 파지 검증 결과와 관측 나이. 서보 걸림만으로 규정의 수직 들어올리기 판정을 증명할 수 없다.
- `inner_bounds`: `(xmin, xmax, ymin, ymax)` 내부 탈락선. 외벽 좌표가 아니며 로봇 pose와 같은 좌표계를 쓴다. 테스트의 `(0.4, 3.2, 0.4, 3.2)`는 합성 경기장 좌표로 런타임 기본값이 아니다.
- `bounds_trusted`, `bounds_age_s`, `pose_age_s`: 실제 온보드 추정기의 품질과 관측 나이. 단순 누적 오도메트리를 검증 없이 trusted로 지정하지 않는다.
- 필수 입력이 복구되면 새 원격 승인 없이 자율 판단을 재개한다. 이는 합성 실험 정책이며 실물에서는 안정적인 복구 판정과 충분한 장애 주입 검증이 필요하다.

## 남은 문제

통합 검토 브랜치에서는 기존 실험 ROS 노드의 중복 `capture_retry_limit` 선언을 제거하고, YAML 중복 키 및 보유 신뢰도 설정 불일치를 수정했다. 기존 Mission2 노드의 도달 불가능했던 오도메트리·그리퍼 타임아웃 검사를 복구했다. 기존 launch는 여전히 새 Review 제어기를 사용하지 않는다.

실제 위치 추정, 파지 유지 센서, 온보드 시작 검출, 밀림/미끄러짐 물리, 모터 watchdog과 제동거리, 지연 및 Pi 처리시간을 검증하지 않았다. 8방향 거리 요약과 상수 명령 전개는 실제 모든 장애물 형상을 포괄하지 않는다. 설정된 가속도·위치 오차 상한이 실제보다 작으면 예측이 낙관적이다. 자동 접촉·밀어내기·탈환 정책 및 연속 확보 시간 판정은 추가하지 않았다.

## 검증 범위

새 합성 테스트 36개와 런타임 메서드 회귀 테스트 6개를 추가했다. 합성 테스트는 시작 대기, 경기/재경기 시간, 센서 누락 복구, 조 편성, 파지 유실, 신선도, 네 방향 경계, 시계 역행, 최종 명령 거절, 상대 접근, 신뢰도 파이프라인을 검사한다. ROS 통합·Gazebo·실물 시험을 대체하지 않는다.


## 2026-11-01 통합 검토

최신 main을 기준으로 기존 임무 2 전략 코어·ROS 어댑터, 오늘 추가된 LiDAR/BT 실험, 미커밋 경계 탈출 pivot 후보와 8개 시나리오, 새 Review 실험을 함께 정리했다. 원래 작업 트리와 개인 VS Code 설정은 보존하고 별도 작업 브랜치에서 검토했다. 공용 cube_node에 노란 경계 검출을 추가하므로 임무 1 인지 처리 지연에 대한 실물 회귀 검증도 필요하다.

기존 테스트의 `predicted_cost` 참조를 실제 `Decision.mppi_cost` 필드로 수정했다. 런타임 회귀 테스트는 실제 노드 메서드 본문과 파라미터 선언을 추출해 가짜 입출력으로 실행한다. ROS 메시지 직렬화, 실행기, 서비스 통신 및 모터 동작은 검증하지 않는다.

시작/정지 서비스와 오류 후 수동 재활성화는 개발 시험용이다. 기존 launch는 경기 중 외부 통신 없는 시작·복구 절차가 확정된 경기용 실행 경로가 아니다. Review 실험의 온보드 시작·지속 파지·신뢰 위치 입력 역시 실제 센서 연결 전까지 정지 조건으로 유지해야 한다.
