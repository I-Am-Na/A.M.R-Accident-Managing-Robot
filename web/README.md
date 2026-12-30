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
└── frontend/             # 관제 대시보드 웹 UI (React + Vite)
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

저장소 루트에서 실행합니다. 첫 실행에 운영자 비밀번호를 설정합니다. 로컬 데모에서는 숫자 4자리 PIN 또는 12자 이상의 비밀번호를 사용할 수 있습니다. 기본 계정은 `operator`입니다.

```bash
cd web/frontend
npm ci
npm run build
cd ../backend
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
read -rsp '최초 운영자 비밀번호: ' AMR_OPERATOR_PASSWORD
AMR_OPERATOR_PASSWORD="$AMR_OPERATOR_PASSWORD" AMR_DEMO=1   .venv/bin/python -m uvicorn app.main:app --host 127.0.0.1 --port 8000
```

브라우저에서 `http://127.0.0.1:8000`을 엽니다. 서버가 `web/frontend/dist/`의 React 빌드를 제공합니다. Vite 7을 빌드하려면 Node.js 20.19 이상 또는 22.12 이상이 필요합니다. 기본 DB는 `web/backend/data/pc3.db`이며, 기존 DB를 이어 쓰려면 `AMR_DB`에 해당 파일의 절대 경로를 지정합니다.

데모 모드는 빈 DB에 모의 사건과 JPEG를 추가합니다. 승인과 정지 요청은 SQLite에 기록되며 로봇 실행 결과는 미확인으로 표시됩니다.

기존 운영자의 데모 PIN은 `AMR_DEMO=1 .venv/bin/python -m app.core.reset_password operator`로 변경할 수 있습니다. 숫자 4자리 PIN으로 로그인하려면 서버도 데모 모드로 실행합니다.


## 더미 로봇 통신 테스트

`web/backend`에서 의존성을 설치한 뒤 실행합니다.

```bash
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python -m unittest discover -s tests -p 'test_dummy_robot.py' -v
```

더미 페이로드는 `tests/dummy_robot.py`에 있습니다. 통신 테스트 실행 전에도 위의 프론트엔드 빌드가 필요합니다. 테스트는 임시 SQLite DB와 별도 루프백 포트를 쓰며 종료 시 닫습니다. 더미 로봇 WebSocket 및 증빙 업로드는 서버에 `AMR_DEMO=1`, `AMR_ROBOT_TEST=1`, 16자 이상의 `AMR_ROBOT_TEST_TOKEN`을 지정하고 루프백 요청에 `X-AMR-Test-Token`을 보내야 열립니다. 관제 WebSocket에는 운영자 로그인 쿠키가 필요합니다.

배치 좌표는 테스트용입니다. 루프백 회피 중계 시간을 검증하지만 실장비 지연, heartbeat 타임아웃, MJPEG 스트림 및 ROS 2 제어는 이 테스트 범위에 포함되지 않습니다.
