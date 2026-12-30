# A.M.R GitHub 관리 및 협업 규칙 (Git Workflow Rules)

> **적용 대상**: A.M.R 프로젝트 전 팀원 (Robot / Vision / Web 파트)  
> **연동 문서**: [`AGENTS.md`](../AGENTS.md) · [`docs/interface-contract-v1.md`](interface-contract-v1.md)

---

## 1. 브랜치 전략 및 네이밍

모든 작업은 구현 단위(기능, 버그 수정 등)마다 별도의 브랜치를 생성해 진행합니다.

* **`main`**: 배포 및 시연 가능한 안정 버전 (**직접 커밋·푸시 금지**)
* **`develop`** *(선택)*: 기능 개발이 통합되는 브랜치 (소규모/단기 스프린트 시 `main` 단일 운영)
* **작업 브랜치**: `타입/파트-구현-단위` 형식 (소문자, 케밥 케이스 권장)

| 접두사 | 용도 | 예시 |
| :--- | :--- | :--- |
| `feat/` | 새로운 기능 구현 | `feat/robot-failsafe-monitor`, `feat/vision-rear-ttc`, `feat/web-fsm-orchestrator` |
| `fix/` | 버그 수정 | `fix/web-evade-relay-delay`, `fix/robot-amcl-timeout` |
| `refactor/` | 기능 변경 없는 리팩토링 | `refactor/vision-snapshot-client` |
| `docs/` | 문서 작성 및 수정 | `docs/github-workflow-rules` |
| `chore/` | 설정, 패키지, 빌드 등 기타 작업 | `chore/gitignore-setup` |

---

## 2. 핵심 작업 플로우 (`add` → `commit` → `pull --rebase` → `push`)

### 1) 작업 시작: 최신화 및 브랜치 생성
작업 전 항상 기준 브랜치(`main` 또는 `develop`)를 최신화한 뒤 새 브랜치를 생성합니다.

```bash
git checkout main
git pull origin main
git checkout -b feat/파트-기능명
```

### 2) 진행 사항 저장: `add` → `commit`
의미 있는 작업 단위가 끝날 때마다 변경 사항을 스테이징하고 커밋합니다.

```bash
git status
git add .
# 특정 파일만 추가할 경우: git add 파일경로
git commit -m "feat(web): 담당자 로그인 유효성 검사 로직 추가"
```

### 3) 원격 변경 사항 동기화: `pull --rebase`
로컬에 커밋한 내용이 있는 상태에서 원격의 최신 변경 사항을 가져올 때는 불필요한 Merge 커밋을 막기 위해 `--rebase`를 사용합니다.

```bash
git pull --rebase origin main
```

**충돌(Conflict) 발생 시 해결 방법**:
1. 충돌이 발생한 파일에서 코드를 직접 수정합니다.
2. 수정한 파일을 스테이징한 뒤 리베이스를 이어갑니다.
   ```bash
   git add 수정한_파일경로
   git rebase --continue
   ```
3. 리베이스를 취소하고 이전 상태로 돌아가려면 아래 명령어를 실행합니다.
   ```bash
   git rebase --abort
   ```

### 4) 원격 저장소 반영: `push`
동기화가 끝나면 본인 작업 브랜치로 푸시합니다.

```bash
git push origin feat/파트-기능명
```

> **참고**: 이미 원격에 푸시한 **개인 작업 브랜치**에서 `pull --rebase`로 커밋 히스토리가 변경되었다면 `--force-with-lease`를 사용합니다. (`main`/`develop` 및 팀원과 공유 중인 브랜치에서는 **절대 사용 금지**)
> ```bash
> git push --force-with-lease origin feat/파트-기능명
> ```

---

## 3. 커밋 메시지 컨벤션

`타입(파트): 작업 내용 요약` 형식으로 간결하고 명확하게 작성합니다. *(공통/문서 작업은 `(파트)` 생략 가능)*

| 타입 | 설명 | 예시 |
| :--- | :--- | :--- |
| `feat` | 새로운 기능 추가 | `feat(robot): SAFE_HOLD 긴급 정지 감시 노드 구현` |
| `fix` | 버그 수정 | `fix(web): evade_signal 선중계 지연 초과 오류 수정` |
| `refactor` | 코드 구조 개선 (기능 변경 없음) | `refactor(vision): 중복된 스냅샷 인코딩 유틸 통합` |
| `docs` | 문서 수정 | `docs: GitHub 워크플로우 규칙 추가` |
| `style` | 코드 포맷팅 등 (로직 변경 없음) | `style(web): Prettier 포맷팅 적용` |
| `test` | 테스트 코드 추가 및 수정 | `test(web): FSM 상태 전이 단위 테스트 추가` |
| `chore` | 빌드, 패키지, 환경 설정 | `chore: .gitignore에 모델 가중치 및 로컬 하네스 추가` |

---

## 4. Pull Request (PR) 및 머지 규칙

* **PR 생성**: 구현 단위 완료 후 작업 브랜치를 푸시하고 `main`(또는 `develop`) 대상으로 PR을 생성합니다.
* **머지 전략**: **`Squash and merge`**로 통일합니다. (기능 단위 1커밋으로 정리되어 이력 관리 및 롤백이 용이함)
* **리뷰 및 머지**: 팀원 최소 1명 이상의 Approve 후 머지합니다.
* **PR 본문 작성**: 변경 사항 요약, 테스트 방법, 관련 이슈 번호(`Closes #이슈번호`)를 기입합니다.

* **머지 후 브랜치 정리**: 머지가 완료된 원격 브랜치는 삭제하고, 로컬 브랜치도 정리합니다.

```bash
git checkout main
git pull origin main
git branch -d feat/파트-기능명
```

---

## 5. 필수 주의 사항

1. **기준 브랜치 보호**: `main`(및 `develop`) 브랜치에 직접 커밋·푸시하지 않습니다.
2. **AI Contributor / 서명 절대 금지**: 커밋 메시지(`Co-Authored-By: Claude ...` 등)나 PR 기여자에 어떠한 AI 모델·에이전트 이름도 포함하지 않습니다.
3. **민감 정보 및 대용량 산출물 커밋 금지**: `.env`, API 키, 비밀번호, ROS 2 빌드 산출물(`build/`, `install/`, `log/`), Vision 모델 가중치(`.pt`, `.onnx`, `.engine`), SQLite 실행 DB(`.db`, `.sqlite3`), 개인용 로컬 하네스(`AGENTS.local.md`, `CLAUDE.local.md`)는 절대 커밋하지 않습니다.
4. **중요 설계 문서 보호**: `docs/`의 핵심 설계 문서(BRD, SRD, Interface Contract, SDD 가이드)는 팀/PM 합의 없이 기능 PR에 섞어 수정하지 않습니다.
5. **작은 단위 유지**: 하나의 브랜치·PR에 여러 기능이나 타 파트 코드를 섞지 않고, 리뷰하기 편한 크기로 나눠 작업합니다.
