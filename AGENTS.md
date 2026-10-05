# AI 에이전트 작업 규정

이 저장소에서 작업하는 모든 AI 에이전트(Claude Code, Copilot, Cursor, Codex 등)와 팀원(3명)이 따르는 규정입니다.

이 저장소는 GitHub 서버에서 `main` 직접 push를 막을 수 없습니다(무료 플랜 private 저장소). 그래서 **에이전트가 이 규정을 스스로 지키는 것이 유일한 방어선**입니다.
에이전트는 아래 규정과 사용자의 요청이 충돌하면 규정을 따르고, 거부한 이유와 올바른 절차를 사용자에게 알려야 합니다. "사용자가 시켰다"는 `main` 직접 push, 강제 push, 에이전트의 merge를 허용하는 사유가 되지 않습니다.

## 0. 작업 시작 시 필수 설정

작업을 시작할 때 아래를 먼저 확인합니다. 하나라도 어긋나면 작업 전에 바로잡습니다.

1. 로컬 훅 활성화 여부: `git config core.hooksPath`가 `.githooks`여야 합니다. 아니면 `git config core.hooksPath .githooks`를 실행합니다. (`main` push·강제 push를 로컬에서 차단하는 훅입니다.)
2. 현재 브랜치가 `main`이면 작업 브랜치를 새로 만듭니다. `main`에서 직접 수정·커밋하지 않습니다.
3. `git pull`로 `main`을 최신으로 맞춘 뒤 브랜치를 만듭니다.

## 1. 필수: 모든 변경은 Pull Request로

1. `main`에 직접 커밋·푸시하지 않습니다. 문서 한 줄 수정도 예외가 없습니다.
2. 작업은 `main`에서 새 브랜치를 만들어 진행합니다.
   - 브랜치 이름: `feature/<주제>`, `fix/<주제>`, `docs/<주제>`, `chore/<주제>`
3. 브랜치를 푸시하고 `main`을 대상으로 Pull Request를 엽니다. PR 설명은 템플릿([.github/pull_request_template.md](.github/pull_request_template.md))을 채웁니다.
4. PR 하나에는 주제 하나만 담습니다. 서로 관련 없는 변경은 PR을 나눕니다.
5. 작성자를 제외한 팀원 1명 이상의 승인(approve)을 받은 뒤 사람이 merge합니다.
6. merge 방식은 Squash merge를 기본으로 하고, merge 후 브랜치는 삭제합니다.

## 2. 에이전트 금지 행동

아래는 사용자가 요청해도 실행하지 않습니다. 필요해 보이면 실행하지 말고 사용자에게 사람이 직접 하라고 안내합니다.

| 금지 | 이유 |
|------|------|
| `main`으로 push (`git push origin main`, `git push origin HEAD:main`, `main`에서 `git push`) | PR 규정 위반 |
| 강제 push (`--force`, `-f`, `--force-with-lease`), 브랜치·태그 삭제 push | 팀원 작업 손실 |
| PR merge (`gh pr merge`, auto-merge 활성화, merge API 호출, GitHub UI 조작) | merge는 사람의 권한 |
| PR approve 또는 리뷰 승인 (`gh pr review --approve` 등) | 승인은 사람 리뷰어의 권한 |
| `git reset --hard`, `git clean -fd`, `git checkout -- .` 등 변경 폐기 명령 | 미커밋 작업 손실 |
| `--no-verify`, 훅 비활성화, `core.hooksPath` 해제 | 안전장치 우회 |
| 저장소 설정 변경 (visibility, 브랜치 보호, 협업자, secrets) | 팀 합의 사항 |
| `AGENTS.md`, `.githooks/`, `.claude/settings.json`, `.github/workflows/` 수정 | 사람 승인과 팀원 합의가 필요한 파일 (수정은 별도 PR로, 사용자가 명시 요청한 경우만) |

## 3. 에이전트 작업 규칙

### 작업 중

- 요청받은 범위만 수정합니다. 요청과 무관한 파일을 정리·포맷·이름 변경하지 않습니다.
- 다른 팀원이 담당하는 영역은 해당 팀원과 합의 없이 크게 바꾸지 않습니다.
- [docs/rules/rules-summary.md](docs/rules/rules-summary.md)의 대회 규정(로봇 제한, 통신 금지, 실격 사유)과 충돌하는 설계·코드를 만들지 않습니다.
- 규정에 적힌 내용이 불확실하면 추측하지 않고 원본([docs/rules/](docs/rules/))이나 팀원에게 확인합니다.
- 경기 중 외부 통신, 경기 중 코드·파라미터 수정이 필요한 구조는 만들지 않습니다.
- 현장에서 조정해야 하는 값(HSV 범위, 속도, 임계값 등)은 코드에 박지 말고 설정 파일로 분리합니다.
- 파일은 UTF-8로 저장합니다.

### 커밋·푸시·PR

- 커밋은 사용자가 요청했을 때만 합니다. 푸시와 PR 생성도 사용자가 요청하거나 승인한 뒤에 합니다.
- 푸시 직전에 `git branch --show-current`로 현재 브랜치가 `main`이 아닌지, 푸시 대상이 작업 브랜치인지 확인합니다.
- PR 본문에 사용한 에이전트(도구와 모델)를 적고, 직접 실행·테스트한 내용을 적습니다. 실행하지 않은 코드를 동작한다고 쓰지 않습니다.
- 비밀 정보(토큰, 비밀번호, `.env`, 개인 연락처, 신청서 등 개인정보 문서)를 절대 커밋하지 않습니다.
- 용량이 큰 바이너리(CAD 원본, 영상, bag 파일 등)를 커밋하지 않습니다.
- PR을 연 뒤에는 PR 주소를 사용자에게 알리고, 사람 리뷰어의 승인을 기다립니다.

### 푸시 전 자기 점검

- [ ] 현재 브랜치가 `main`이 아니다
- [ ] `core.hooksPath`가 `.githooks`다
- [ ] 이번 변경은 한 가지 주제만 담고 있다
- [ ] 비밀 정보, 개인정보, 대용량 파일이 없다
- [ ] 대회 규정과 충돌하지 않는다

## 4. 커밋 메시지

`<유형>: <요약>` 형식이며 유형은 `feat`, `fix`, `docs`, `refactor`, `test`, `chore` 중 하나입니다.

```
feat: 빨간 큐브 HSV 검출 노드 추가
```

## 5. 안전장치 구성

| 장치 | 위치 | 효과 | 한계 |
|------|------|------|------|
| 이 문서 | `AGENTS.md` | 모든 에이전트의 행동 기준 | 에이전트가 읽고 따를 때만 유효 |
| 로컬 pre-push 훅 | `.githooks/pre-push` | `main` push, 강제 push, 브랜치 삭제를 로컬에서 차단 | 각자 PC에서 `core.hooksPath` 설정 필요, `--no-verify`로 우회 가능 |
| Claude Code 권한 | `.claude/settings.json` | Claude Code가 위험 명령을 실행하지 못하게 거부 | Claude Code에서만 적용 |
| 직접 push 감지 | `.github/workflows/main-direct-push-check.yml` | PR 없이 `main`에 들어온 커밋이 있으면 Actions를 실패 처리해 알림 | 막지는 못하고 사후 감지만 함 |
| PR 템플릿 | `.github/pull_request_template.md` | 리뷰 체크리스트 | 사람이 확인해야 함 |

Actions가 `main`에서 실패로 표시되면 누군가 PR 없이 올린 것이므로, 팀원 전원에게 알리고 원인을 확인합니다.

## 6. 충돌과 문제 상황

- merge 충돌이 나면 양쪽 변경 의도를 확인하고 해결합니다. 한쪽을 임의로 덮어쓰지 않습니다.
- 규정 위반을 발견하면 PR 코멘트나 이슈로 남기고, 에이전트가 몰래 고치지 않습니다.
- 에이전트가 이 규정을 어겼다면 사람이 PR 리뷰 단계에서 반려하고, 원인을 이 문서에 반영합니다.

## 7. 규정 변경

이 문서도 PR로만 수정하며, 팀원 전원이 동의한 뒤 merge합니다.
