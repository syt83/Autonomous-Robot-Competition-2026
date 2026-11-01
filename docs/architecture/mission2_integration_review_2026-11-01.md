# 2026-11-01 임무 2 통합 검토 결과

기준 main: `f0e18c8`. 기존 `61f93c3` 임무 2 전략/ROS 연결, 오늘 `4f18710` LiDAR/BT 런타임, 이후 미커밋 실험 변경 및 Review 실험을 최신 main 기반 별도 브랜치에 모았다. 원래 작업 트리는 보존했다. 개인 PC 경로가 포함된 `.vscode/settings.json`은 제외했다.

## 검토 후 수정

- 실험 노드의 `capture_retry_limit` 중복 선언과 YAML 중복 키 제거.
- 기존 Mission2 ROS 노드에서 return 뒤로 들어가 실행되지 않던 odometry 및 그리퍼 타임아웃 검사를 복구.
- 중지 이후 도착한 초기 그리퍼 open 응답을 무시하는 검사 추가. 실험 노드의 초기 open 대기에도 타임아웃 추가.
- 실험 설정의 상대 보유 증거 임계값을 0.75로 변경해 detector의 0.80 증거가 반복 확인 후 전달되도록 정합성 수정. 실물 정확도가 검증된 수치라는 의미는 아님.
- 기존 경계 탈출 테스트를 실제 반환 필드 `mppi_cost`에 맞춤.
- ROS String 메시지에 필요한 std_msgs 의존성 명시.
- 별도 Review 제어기/설정/테스트 및 런타임 메서드 회귀 시험 추가.

## 직접 실행한 검증

| 검증 | 결과 |
|---|---|
| 임무 2 관련 7개 테스트 파일 | 113 passed |
| 카메라 `python3 -m pytest -q test` | 50 passed |
| navigation 전체 `python3 -m pytest -q test` | 206 passed, 5 failed, 1 xfailed |
| main 원본의 `test_map_return.py` 별도 비교 | 12 passed, 동일한 5개 failed 재현 |
| `python3 test/mission2_scenarios.py` | 10개 시나리오 통과 |
| `python3 test/mission2_bt_scenarios.py` | 8개 시나리오 통과 |
| 두 패키지 Python 68개 파일 AST 문법 검사 | 통과 |
| `git diff --cached --check` | 통과 |

전체 테스트 실패는 `test_drives_to_center_and_returns_home` 4개 파라미터 사례와 `test_search_spins_once_then_waits`다. 최신 main에서도 GOTO 상태가 유지되어 동일하게 실패했다. 임무 1 제어기/시뮬레이션을 이번 임무 2 PR에서 변경하지 않는다.

ROS 그래프, 실제 메시지·서비스, Gazebo 물리, Pi 지연/발열, 모터·그리퍼·차체 치수/무게 검증은 실행하지 않았다. 런타임 회귀 시험은 실제 메서드 본문을 가짜 I/O로 실행하는 수준이다.

## 사람 검토가 필요한 제한

규정 PDF는 규정안이다. 기존 ROS launch는 시험용 수동 enable 및 오류 후 재활성화 경로를 가지므로 경기 중 외부 통신 없는 운영 절차가 확정된 상태가 아니다. Review 실험은 ROS/모터와 분리되어 있으며 실제 시작 신호·지속 파지·신뢰 위치 추정 입력은 미구현이다. 기존 실험의 경계 미검출 정지, 단발 파지 래치, 최종 MPPI 평균 명령 검증 한계도 Review 실험과 구분해야 한다. 공용 cube_node의 추가 경계 처리에 대한 임무 1 처리 지연은 실물 확인이 필요하다.
