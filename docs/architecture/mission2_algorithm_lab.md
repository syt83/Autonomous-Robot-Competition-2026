# 임무 2 알고리즘 비교 실험

별도 신규 파일로 추가한 ROS 비의존 실험이다. 기존 launch와 모터 명령은 변경하지 않았다. 임무 2 통합 PR #49에 추가해 함께 검토한다. 기존 BT/Kalman/MPPI와 Review 실험을 가져와 쓰며, 신규 파일이 기존 배포 실행 경로를 대체하지 않는다.

## 무엇이 구현됐는가

| 구성 | 파일 | 역할 |
|---|---|---|
| 단순 전술 환경 | `mission2_tactical_sim.py` | 2~4대 위치, 큐브 보유, 충돌 시 정지, 내부 경계 탈락, 종료 보상 |
| UCT MCTS | `mission2_mcts_experiment.py` | 접근·좌/우 우회·중앙 재배치·대기 등 이산 행동의 탐색 및 BT/MPPI 조합 |
| 경쟁형 PPO self-play | `mission2_selfplay_experiment.py` | softmax 선형 actor, 중앙 상태+agent ID 선형 critic, GAE, PPO clipping, entropy, gradient clipping, 과거 정책 상대 풀 |
| 실행 도구 | `experiments/mission2_algorithm_lab.py` | MCTS 단일 판단, 오프라인 학습, JSON 저장/재로딩, 별도 seed 평가 |
| 설정 | `config/mission2_algorithm_lab.yaml` | 환경·탐색 예산·보상·학습 하이퍼파라미터 |
| 회귀 테스트 | `test/test_mission2_algorithm_lab.py` | 환경, MCTS 보상 역전파, PPO 수치 미분, 종료 처리, 안전 게이트, 저장/재현성 |

중앙 critic과 분산 actor라는 MAPPO 계열 구조를 사용하며, 각 에이전트의 경쟁 보상과 과거 정책 상대 풀을 사용하는 **경쟁형 multi-agent PPO self-play 프로토타입**이다. 협력형 MAPPO 논문의 재현 결과 또는 실제 경기 성능을 주장하지 않는다. 신경망·PyTorch 없이 NumPy 선형 모델로 수식과 파이프라인을 검증한다.

## 실행

저장소 루트에서:

```bash
# 신규 테스트만 실행
python3 -m pytest -q tests/Lidar/robot_navigation/test/test_mission2_algorithm_lab.py

# MCTS 판단 한 번 (로봇 실행 아님)
python3 tests/Lidar/robot_navigation/experiments/mission2_algorithm_lab.py mcts

# 학습은 사전에 PC에서 실행. 출력 파일은 새 경로여야 하며 덮어쓰지 않음.
python3 tests/Lidar/robot_navigation/experiments/mission2_algorithm_lab.py train --episodes 8 --output /tmp/mission2-policy-new.json

# 저장한 정책의 별도 stochastic rollout 평가
python3 tests/Lidar/robot_navigation/experiments/mission2_algorithm_lab.py evaluate --policy /tmp/mission2-policy-new.json --episodes 8
```

학습 산출물을 자동으로 로봇에 설치/활성화하지 않는다. 경기 중 학습·외부 서버·정책 교체에 의존하지 않는다. ROS, 실제 센서, 모터, 주최측 시작 신호, 인터넷 연결 없이 동작한다.

## BT/Kalman/MPPI와의 연결

`Mission2MCTSExperiment.step(ReviewInput)`을 호출하면 기존 Review 안전 제어기가 먼저 실행된다. 시작 대기·센서 이상·경계·파지 대기·방어·경기 종료는 그대로 우선한다. BT가 `CUBE_APPROACH`를 허용하고, 설정된 상대 전부의 신선한 필터 track이 있어야 MCTS를 실행한다. 다른 상황은 기존 BT 결과를 반환한다.

MCTS는 0번 에이전트의 행동을 UCT로 탐색하며 상대는 명시적인 접근/방어 휴리스틱으로 시뮬레이션한다. 상대를 적대적 최적 플레이로 가정하는 minimax나 숨은 상태 추론은 아니다. 상대 미관측을 빈 공간으로 간주해 MCTS를 실행하지 않는다. 고른 상위 행동의 목표점을 MPPI에 전달하고, 평균으로 만들어진 실제 명령을 Review 최종 검사에 다시 통과시킨다. 학습된 PPO 정책은 이 실행 경로에 연결하지 않았다.

상위 행동의 `RETREAT`는 경기장 중앙 방향 재배치다. 큐브가 중앙에 있으면 `APPROACH`와 같은 방향일 수 있다. `SEARCH`는 toy 환경에서는 이동 없는 행동이며 실제 회전은 기존 BT가 담당한다.

## 학습 구조

- 매 episode 학습 agent의 시작 자리를 순환한다.
- 상대마다 과거 정책 풀에서 고정된 actor를 뽑는다. 학습 중에는 상대 actor를 갱신하지 않는다.
- 현재 학습 agent의 on-policy trajectory만 PPO 배치에 넣는다. 이전 정책 상대의 데이터를 현재 정책의 on-policy 표본처럼 사용하지 않는다.
- actor는 상대 ID가 없는 상대 위치 요약·큐브 상대 위치·경계 여유 등의 완전 상태 기반 toy feature를 받는다. 실제 LiDAR/카메라 관측을 재현하지 않는다.
- critic은 전체 위치·생존·보유 상태와 학습 agent ID를 받는다. 실제 로봇 추론에는 critic이 필요하지 않다.
- 시간 종료/탈락 시 GAE bootstrap을 끊는다. 평가에서는 스크립트 상대와 대결하며 별도 난수 seed를 사용한다. 경기장/물리 분포를 바꾼 일반화 평가는 아니다.

## 확인 결과와 제한

신규 테스트 **23개**가 통과했으며, PR 브랜치에서 기존 임무 2 테스트를 포함해 **136개**가 통과했다. 신규 테스트는 PPO clipped objective의 analytic gradient를 수치 미분과 비교하고, MCTS가 즉시 보상을 누락하지 않는지 및 시작/최종 주행 검사를 우회하지 않는지 검사한다.

기본 설정으로 MCTS 단일 판단, self-play 8 episode 학습과 JSON 저장/재로딩, scripted 상대 평가 8회를 직접 실행했다. 해당 평가 결과는 **0승/8회, 평균 return 0.0**이다. 실행 파이프라인 검증이며 학습 성능 향상은 입증하지 못했다. 더 많은 학습만으로 해결된다고 보장하지 않는다. 모델·보상·기준 정책·평가 시나리오 개선이 필요하다.

환경은 위치를 직접 이동시키고 충돌 경로는 정지시킨다. 실제 differential drive, 밀림·마찰·관성, 파지 형상·유실·탈취, 가림·ID 교환, 신뢰도 오차를 재현하지 않는다. 파지는 거리 기반 자동 판정이고, 동시 접근이면 미확정으로 남긴다. 이는 규정의 수직 들어올리기 확보 판정을 검증한 것이 아니다. 단순화된 내부 경계 밖 탈락과 큐브 중앙 재배치는 심판 행동의 완전한 재현도 아니다.

MCTS 반복 횟수는 제한하지만 실시간 실행 마감이나 Pi 처리시간을 검증하지 않았다. 경쟁형 정책의 실기 전환·적극 접촉·밀어내기는 구현하지 않았다. 현재 단계에서 사용 가능한 출력은 **합성 실험 및 비교 결과**다.

참고: [MPPI](https://arxiv.org/abs/1509.01149), [MCTS survey](https://cris.maastrichtuniversity.nl/en/publications/a-survey-of-monte-carlo-tree-search-methods/), [협력형 MAPPO](https://arxiv.org/abs/2103.01955).


## 각 알고리즘이 맡는 일

| 알고리즘 | 판단 단위 | 하지 않는 일 |
|---|---|---|
| BT | 지금 탐색·접근·파지·정지 중 무엇을 할지 우선순위로 결정 | 상대를 검출하거나 학습하지 않음 |
| Kalman | 이미 연결된 track의 위치·속도 추정 | 상대 ID 연관 오류나 의도 예측을 해결하지 않음 |
| MPPI | 짧은 미래의 속도 후보를 비교 | 경기 전체 전략이나 실제 접촉 물리를 보장하지 않음 |
| MCTS | 허용된 접근 상황에서 여러 전술 행동을 모의 비교 | 안전 정지를 해제하거나 가려진 상대를 알아내지 않음 |
| PPO self-play | 과거 정책 상대와의 반복 대결에서 actor 가중치 갱신 | 학습만으로 실제 경기 승률을 보장하지 않음 |

```mermaid
flowchart TD
    A[검증된 ReviewInput] --> B[Review 안전 검사와 BT / Kalman]
    B --> C{큐브 접근 허용 + 전체 상대 관측?}
    C -->|아니오| D[기존 BT 결과]
    C -->|예| E[MCTS 전술 선택]
    E --> F[MPPI 속도 후보 계산]
    F --> G[최종 명령 재검사]
    G --> H[합성 결과 반환 / 모터 미연결]
    I[별도 toy 환경] --> J[PPO self-play 학습]
    J --> K[JSON 정책 저장]
    K --> L[스크립트 상대 평가]
```

### 결과를 읽는 방법

- MCTS 출력의 `visits`는 각 행동을 탐색한 횟수이고 `values`는 단순 모델에서의 추정 누적 보상이다. 성공 확률이나 실제 승률이 아니다.
- 학습 로그의 `return`은 YAML에 정의한 보상 합이다. `objective` 증가는 실제 경기 실력 향상의 증거가 아니다.
- 평가의 `wins`는 toy 모델이 경기 끝에 해당 agent를 carrier로 표시한 횟수다. 실제 수직 들어올리기 판정은 아니다.
- 모델은 완전 상태를 제공하므로 실제 가림·검출 누락에 대한 학습 결과로 해석하면 안 된다.

### 조정과 다음 검증

팀 수·경계·속도·보상은 YAML의 `simulation`, 탐색량은 `search`, 학습량·학습률은 `training`에서 사전 조정한다. `--config`로 다른 설정 파일을 지정할 수 있다. ROS 조합 클래스는 `ReviewConfig`/`SearchConfig` 객체를 받으며 CLI 설정을 자동 적용하지 않는다.

처음에는 MCTS 판단과 짧은 학습이 정상 종료하는지 확인한다. 이후 동일 조건의 무작위 정책·스크립트 정책과 비교하고, 시작 배치·난수 seed·상대 정책을 바꾼 여러 평가를 수행해야 한다. 현재 평가 0/8 결과를 유지해 기록했으며 성능 개선 전까지 실기용 정책으로 취급하지 않는다. 그다음 단계는 센서 누락/지연·접촉/파지 물리 모델 보강과 Pi 처리시간 측정이다.
