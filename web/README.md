# Web 파트 (PC 3 중앙 관제 서버 · DB · 관제 UI · 모의 119)

> **실행 환경**: PC 3 (**ROS 2 미연결 구역** · FastAPI/WebSocket `:8000` + SQLite `STRICT`/`WAL` + 관제 Web UI)  
> **기준 문서**: [인터페이스 계약서 V1.1](../docs/interface-contract-v1.md) · [SDD 가이드](../docs/sdd-and-diagram-guide.md) · [공통 하네스](../AGENTS.md)

---

## 디렉토리 구조

```text
web/
├── backend/              # FastAPI 중앙 서버, FSM 오케스트레이터, SQLite DB, 모의 119
│   ├── app/
│   │   ├── api/          # REST API (auth, events, operator, snapshots, downtime, stream)
│   │   ├── ws/           # WebSocket (/ws/robot/{robot_id}, /ws/dashboard)
│   │   ├── core/         # 설정, 인증/세션 보안, 로깅
│   │   ├── fsm/          # 중앙 FSM 오케스트레이터 (evade 선중계 ≤ 0.5s)
│   │   ├── db/           # SQLite STRICT/WAL 연결, schema.sql, Repository
│   │   └── mock_119/     # [2단계] 모의 119 (로컬 격리, 실제 외부 송신 0건)
│   └── tests/            # API/WS/FSM 단위·통합 테스트
└── frontend/             # 관제 대시보드 웹 UI (React + TypeScript + Vite)
    └── src/
        ├── components/   # 인증 바, 상단 상태바, SLAM 지도 뷰, 실시간 영상/스냅샷, 통제 패널, 이력 탭
        ├── hooks/        # WebSocket/인증 커스텀 훅
        ├── services/     # REST/WS 클라이언트
        ├── stores/       # 전역 상태
        └── types/        # 인터페이스 계약 기반 TypeScript 타입
```

## 핵심 설계 제약 (LOCKED)

1. **선(先)중계 우선**: `evade_signal`(R2) → `evade_command`(R1) 경로는 DB 로깅을 기다리지 않고 **`≤ 0.5s` 내 즉시 포워딩**합니다.
2. **DB 무결성**: SQLite `STRICT`, `WAL`, `PRAGMA foreign_keys = ON` 필수 적용. 1단계 5테이블(`operators`, `events`, `event_history`, `event_snapshots`, `downtime_logs`) + `events_with_evidence` VIEW 준수.
3. **Human-in-the-Loop 인증**: 미인증 요청은 `401/403`으로 차단하고, 자동 철수 금지(담당자 수동 승인 후 `return_dock` 발행).
4. **코드 주석 규칙**: 모든 Python/TS/TSX 파일 최상단에 `AGENTS.md`의 요약 주석과 꼼꼼한 리뷰용 주석을 작성하세요.

## 로컬 1단계 관제 실행

저장소 루트에서 다음 명령을 실행합니다. 기본 계정은 `operator`이며, 최초 실행 시 12자 이상 비밀번호를 입력합니다.

```bash
cd web/frontend
npm ci
npm run build
cd ../backend
# Python 3.11 이상으로 가상환경을 생성합니다.
python3.11 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
read -rsp '최초 운영자 비밀번호: ' AMR_OPERATOR_PASSWORD
AMR_OPERATOR_PASSWORD="$AMR_OPERATOR_PASSWORD" .venv/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

브라우저에서 `http://127.0.0.1:8000`을 엽니다. Python 3.12 이상을 사용 중이면 위 `python3.11`을 설치된 버전 명령으로 바꿉니다. React 빌드는 TypeScript 타입 검사를 실행합니다. Node.js 20.19 이상 또는 22.12 이상을 사용합니다. 기본 DB 경로는 `web/backend/data/pc3.db`입니다. `AMR_DB`로 기존 DB의 절대 경로를 지정할 수 있으며, 기존 계정은 `.venv/bin/python -m app.core.reset_password operator`로 비밀번호를 재설정합니다.

빈 DB에서는 사건 목록이 비어 있습니다. 로봇 브릿지 연동 전에는 순찰 시작 요청을 거절합니다. 기존 사건의 수동 조작은 SQLite에 기록하며 로봇 실행 결과는 미확인으로 표시합니다.


기존 DB를 처음 열 때 서버가 `events.operator_id` 외래키를 적용합니다. 존재하지 않는 운영자를 가리키는 사건이 있으면 변경을 롤백하고 시작을 중단합니다. 수동 `SAFE_HOLD`는 PC 3 관제 기준으로 R1·R2 감시 공백을 시작하며, 마지막 수동 정지를 해제할 때 종료 시각을 기록합니다.

## 더미 로봇 통신 테스트

위 실행 안내대로 프론트엔드를 빌드한 뒤 `web/backend`에서 다음을 실행합니다.

```bash
.venv/bin/python -m unittest discover -s tests -p 'test_dummy_robot.py' -v
```

테스트는 임시 SQLite DB와 별도 루프백 포트를 사용합니다. 수동 데모 실행 시 `AMR_DEMO=1`을 지정하면 모의 사건이 추가되며 로컬 4자리 PIN도 허용됩니다. 로봇 WebSocket과 증빙 업로드에는 추가로 `AMR_ROBOT_TEST=1`, 16자 이상 `AMR_ROBOT_TEST_TOKEN`과 동일한 `X-AMR-Test-Token` 요청 헤더가 필요합니다. 관제 WebSocket에는 로그인 쿠키가 필요합니다.

복구 요청은 더미 R1·R2 모두 `PRECHECK`를 보고한 뒤 조작 이력과 감시 공백 종료를 기록합니다. 타임아웃 시 관제 잠금을 유지합니다. 더미 배치 좌표와 루프백 지연은 실장비의 안전 경로나 응답 시간 검증에 사용할 수 없습니다.
