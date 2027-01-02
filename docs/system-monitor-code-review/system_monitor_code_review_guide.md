# 🖥️ 시스템 모니터(PC 3) 코드리뷰 완벽 가이드 (A to Z)

> **작성 기준**: 슈퍼스레드 [`📋 코드 리뷰 참관 내용`](https://app.superthread.com/workspace-kq-9cvy1/page-93-----) 사전 점검 체크리스트 + [`시스템 모니터링 파트`](https://app.superthread.com/workspace-kq-9cvy1/page-88-------119) + 현재 저장소 `web/` 실제 코드 전수 분석  
> **핵심 목표**: 강사님의 3대 질문 — **"왜 이렇게 짰는지(Why)"**, **"코드 어디서 어떻게 도는지(Code)"**, **"실제로 검증됐는지(Proof)"** — 에 1초 만에 즉답하고 코드와 테스트로 증명하기

---

## 0. 시스템 모니터 기능 상세 아키텍처 다이어그램 (초안)

전체 시스템 설계도(`docs/diagrams/amr_lifecycle_architecture.drawio`)와 동일한 모노크롬 규격·기하 검증(분기 누락 0건 · 노드 관통 0건 · 선 겹침 0건)으로 작성한 **PC 3 시스템 모니터 전용 상세 다이어그램 초안**입니다.

![A.M.R 시스템 모니터(PC 3) 기능 상세 아키텍처 초안](./system_monitor_architecture_draft.png)

> [!TIP]
> **파일 구성 (`docs/system-monitor-code-review/`)**:
> - draw.io 원본 초안: [system_monitor_architecture_draft.drawio](./system_monitor_architecture_draft.drawio)
> - PNG 미리보기: [system_monitor_architecture_draft.png](./system_monitor_architecture_draft.png)
> - 생성 스크립트: [build_system_monitor_drawio.py](./build_system_monitor_drawio.py)

---

## 1. 다이어그램 & 설계 설명 (Why & How)

강사님이 가장 먼저 파고드는 영역입니다. 아래 **5가지 설계 원칙**만 잡으면 어떤 꼬리 질문도 방어할 수 있습니다.

### ① 왜 PC 3(시스템 모니터)는 ROS 2에 연결하지 않았는가?
- **도메인 격리 및 장애 전파 차단**: R1(`ROS_DOMAIN_ID=3`)과 R2(`ROS_DOMAIN_ID=4`)가 서로 다른 DDS 도메인에서 동작합니다. PC 3에 ROS 2를 직접 붙이면 다중 도메인 충돌·DDS Discovery 지연이 관제 서버와 DB까지 전파될 수 있습니다.
- **책임 경계**: PC 3는 **WebSocket(`/ws/robot/{id}`, `/ws/dashboard`) + REST(`/api/*`) + HTTP MJPEG**만 다루는 순수 중앙 관제·기록 서버(FastAPI + SQLite)로 분리했습니다.

### ② 왜 FastAPI가 React 빌드(`dist/`)를 직접 서빙하는가? (동일 출처 + CSRF 방어)
- [main.py](../../web/backend/app/main.py#L36-L56)에서 `/assets`와 `/`(`index.html`)를 API와 **같은 출처(Same-Origin)**로 제공합니다.
- 덕분에 브라우저 쿠키에 `HttpOnly`, `SameSite=Strict`를 걸고 CORS를 아예 열지 않아도 되며, 미들웨어 `prevent_api_cache()`가 **교차 출처 `POST`(Origin 불일치)를 403으로 즉시 차단**하고 모든 `/api/*` 응답에 `Cache-Control: no-store`를 붙여 민감한 관제 데이터가 브라우저 캐시에 남지 않도록 합니다.

### ③ 통신 스펙 & 사전 검증 (통신 낭비·위조 방지)
- **수신 경계 즉시 검증**:
  - [robot_test.py](../../web/backend/app/ws/robot_test.py#L96-L99)의 Pydantic `MESSAGE` Discriminated Union이 5종(`telemetry`, `incident_detected`, `mission_ack`, `evade_signal`, `person_count`)의 필수 필드·범위(`confidence 0~1`, `person_count 0~5`, `NaN/Inf` 금지)를 파싱 단계에서 차단합니다.
  - **경로-본문 ID 위조 차단**: `/ws/robot/R1`로 접속해 `robot_id: "R2"`를 보내면 즉시 `WS 1008`로 연결을 끊습니다.
  - **의미 모순 사전 검증**: `PersonCount`에서 `is_unknown == True`인데 `person_count`가 숫자로 오거나, `evac_path_safe == False`인데 `evac_guidance_issued == True`인 모순 패킷을 DB 저장 전에 거절합니다.
  - **지도 버전 불일치 차단**: `Incident` 수신 시 R1과 R2의 `map_version`이 다르면 배치 명령을 발행하지 않습니다.
- **발신(프론트엔드) 측 중복 요청 차단**: [main.tsx](../../web/frontend/src/main.tsx#L73-L86)의 `pending` Ref(`run()`)로 버튼 연타를 막고, [Dashboard.tsx](../../web/frontend/src/components/Dashboard.tsx#L91-L97)에서 현재 `evacuation_status`와 맞지 않는 버튼은 UI 단계에서부터 `disabled` 처리합니다(서버에서도 이중 검증).

### ④ 현장 예외 처리 고도화 (미니 프로젝트 수준을 넘어선 포인트 4가지)
강사님이 **"단순 정상 동작 말고 현장 예외 처리가 코드에 반영돼 있나?"**라고 물으면 아래 4개를 바로 보여주세요!

1. **R2 → R1 회피 신호 DB 저장 전 최우선 선중계 (`≤ 0.5s`)**
   - [robot_test.py](../../web/backend/app/ws/robot_test.py#L223-L234): R2가 `evade_signal`을 보내면 **SQLite I/O를 기다리지 않고 먼저 R1에게 `evade_command`를 WebSocket으로 송신**한 뒤 DB에 기록합니다. (수동 정지 `movement_paused`와 겹치면 송신 차단)
2. **전역 `SAFE_HOLD` 잠금 & 중첩 사건 정지 보호**
   - [database.py](../../web/backend/app/db/database.py#L49-L64) `active_holds()`: SQLite 윈도우 함수 `ROW_NUMBER() OVER (PARTITION BY event_id ORDER BY history_id DESC)`로 모든 사건 중 아직 정지가 풀리지 않은 사건 집합을 계산합니다.
   - 사건 A와 B가 둘 다 정지된 상태에서 A만 해제해도 **B의 정지가 남아 있으면 전역 `recover_safe_hold` 명령을 보내지 않으며**, 순찰 시작(`start-patrol`)·종료 복귀(`close`)·사고 자동 배치(`dispatch_emergency`)를 모두 차단합니다.
3. **부분 복구 실패 시 재시도(Idempotent Partial Recovery)**
   - [routes.py](../../web/backend/app/api/routes.py#L334-L386) `recover_dummy()`: R1만 `PRECHECK`로 복귀하고 R2가 실패/타임아웃(1초)되면 `recovery_sent` 집합에 R1 완료 상태를 유지한 채 `409`를 반환합니다. 운영자가 다시 복구를 누르면 **이미 복구된 R1은 건너뛰고 R2에만 `recover_safe_hold`를 재전송**합니다.
4. **세션 폐기 시 기존 WebSocket 탭 즉시 강제 종료**
   - [robot_test.py](../../web/backend/app/ws/robot_test.py#L121-L137) `push()`: 대시보드에 푸시할 때마다 `operator(socket)`으로 쿠키 만료와 DB `session_token` 해시를 재검증합니다. 로그아웃이나 재로그인으로 세션이 바뀌면 기존 탭의 WebSocket을 즉시 `1008`로 끊습니다.

### ⑤ DB 설계 (SQLite `STRICT` + `WAL` + `FK ON` + 무손실 마이그레이션)
- [schema.sql](../../web/backend/app/db/schema.sql):
  - **5개 테이블 + 1개 VIEW + 5개 인덱스**: `operators`, `events`, `event_history`, `event_snapshots`, `downtime_logs` + `events_with_evidence` VIEW
  - **`STRICT` 테이블**: SQLite의 느슨한 동적 타입을 막아 잘못된 타입 삽입을 DB 레벨에서 원천 차단.
  - **무결성 `CHECK` 제약**: `map_x/y/yaw` 동시 존재 또는 동시 NULL, `person_count BETWEEN 0 AND 5` (`NULL = UNKNOWN`), `approval_time` 존재 시 `operator_id` 필수, `payload_json` 유효 JSON 객체 검사, `(event_id, history_id)` 복합 FK로 다른 사건의 이력에 스냅샷이 붙는 사고 방지.
  - **부분 유니크 인덱스 (`downtime_open_reason`)**: `UNIQUE(robot_id, reason) WHERE end_time IS NULL` — 동일 로봇·동일 사유로 열린 감시 공백이 중복 생성되지 않도록 DB 레벨에서 보장.
  - **무손실 마이그레이션**: [database.py](../../web/backend/app/db/database.py#L67-L98) `migrate_event_operator_fk()`가 기존 DB에 `events.operator_id` FK가 없을 때 데이터를 보존하며 테이블 교체 + `PRAGMA foreign_key_check` 수행.

---

## 2. 라이브 코드 리뷰 (기능 ↔ 파일 양방향 매핑)

### A. 기능 → 파일/함수 역추적 표 ("이 기능 코드 어디 있어요?")

| 질문 주제 (기능) | 바로 열 파일 & 라인 | 핵심 함수 / 심볼 |
| :--- | :--- | :--- |
| 서버 기동 · DB 초기화 · CSRF/캐시 차단 | [main.py](../../web/backend/app/main.py#L25-L56) | `lifespan()`, `prevent_api_cache()`, `home()` |
| 로그인 · 비밀번호 해시 · 세션 쿠키 검증 | [auth.py](../../web/backend/app/core/auth.py#L22-L44), [routes.py](../../web/backend/app/api/routes.py#L51-L97) | `password_hash()`(`scrypt`), `digest()`(`sha256`), `operator()`, `login()`, `logout()` |
| 로컬 비밀번호 재설정 CLI | [reset_password.py](../../web/backend/app/core/reset_password.py#L22-L55) | `reset_password()` (해시 교체 + `session_token = NULL`) |
| 사건 목록/상세 · 감시 공백 조회 | [routes.py](../../web/backend/app/api/routes.py#L100-L217) | `events()`, `event_detail()`, `downtime()` |
| 스냅샷 JPEG 업로드(2MiB/매직바이트) & 조회 | [routes.py](../../web/backend/app/api/routes.py#L139-L210) | `SnapshotMetadata`, `save_snapshot()`, `upload_snapshot()`, `snapshot()` |
| 순찰 시작 (`IDLE` + 센서 + 정지 잠금 검사) | [routes.py](../../web/backend/app/api/routes.py#L303-L321) | `start_patrol()` (`movement_lock`) |
| 수동 승인 순서 검증 (`대피→인계→종료`) | [routes.py](../../web/backend/app/api/routes.py#L227-L293) | `ACTIONS`, `record_action()` (`BEGIN IMMEDIATE`) |
| 긴급 정지 & 감시 공백 자동 시작/종료 | [routes.py](../../web/backend/app/api/routes.py#L234-L263), [database.py](../../web/backend/app/db/database.py#L49-L64) | `safe_hold_active()`, `record_hold_downtime()`, `active_holds()` |
| 중첩 정지 유지 & 부분 복구 재시도 | [routes.py](../../web/backend/app/api/routes.py#L324-L416) | `recovery_holds()`, `recover_dummy()`, `recovery_lock`, `recovery_sent` |
| 로봇 WS 수신 · 계약 검증 · R2→R1 선중계 | [robot_test.py](../../web/backend/app/ws/robot_test.py#L36-L272) | `MESSAGE`, `handle_report()`, `store_report()`, `robot_socket()` |
| 대시보드 WS 푸시 · 구 세션 강제 차단 | [robot_test.py](../../web/backend/app/ws/robot_test.py#L121-L157) | `push()`, `dashboard_socket()`, `dashboard_push_lock` |
| SQLite 스키마 · 제약 · VIEW · 인덱스 | [schema.sql](../../web/backend/app/db/schema.sql#L1-L106) | 5테이블, `events_with_evidence`, `downtime_open_reason` |
| 프론트엔드 로그인 · 직렬화 · 알림 병합 | [main.tsx](../../web/frontend/src/main.tsx#L26-L189) | `LoginForm`, `App()`, `run()`, `updateVersion`, `loadDetail()` |
| 프론트엔드 대시보드 · WS 재연결 · 버튼 잠금 | [Dashboard.tsx](../../web/frontend/src/components/Dashboard.tsx#L25-L200) | `Dashboard`, `CasePanels`, `Timeline`, `VideoPanel` |
| 프론트엔드 HTTP 클라이언트 · 타입 계약 | [api.ts](../../web/frontend/src/services/api.ts#L1-L33), [operator.ts](../../web/frontend/src/types/operator.ts#L1-L51) | `api()`, `ApiError`, `EventDetail`, `OperatorAction` |
| 자동화 계약/통합 테스트 (7개 케이스) | [test_dummy_robot.py](../../web/backend/tests/test_dummy_robot.py#L1-L354), [dummy_robot.py](../../web/backend/tests/dummy_robot.py#L1-L68) | `FixtureTest`, `DummyRobotTest`, `RecoverySendTest` |

---

### B. 꼭 외워둘 핵심 파라미터 & 상수 이름 (LLM 코드 숙지 점검 대비)

| 분류 | 정확한 변수/파라미터명 | 값 / 의미 | 위치 |
| :--- | :--- | :--- | :--- |
| 해시 알고리즘 | `hashlib.scrypt(..., n=16384, r=8, p=1)` | 계정별 16바이트 랜덤 `salt` 적용 | [auth.py](../../web/backend/app/core/auth.py#L22-L24) |
| 세션 쿠키 | `COOKIE = "amr_session"`, `SESSION_SECONDS = 8 * 60 * 60` | `httponly=True`, `samesite="strict"`, DB엔 `sha256` 해시 저장 | [settings.py](../../web/backend/app/core/settings.py#L22-L23), [routes.py](../../web/backend/app/api/routes.py#L72-L73) |
| 환경 변수 | `AMR_DB`, `AMR_DEMO`, `AMR_ROBOT_TEST`, `AMR_ROBOT_TEST_TOKEN` | 데모/테스트 모드 격리 (루프백 `127.0.0.1`/`::1` 전용) | [settings.py](../../web/backend/app/core/settings.py#L20-L21), [robot_test.py](../../web/backend/app/ws/robot_test.py#L28-L29) |
| 동시성 락 3종 | `movement_lock`, `recovery_lock`, `dashboard_push_lock` | 이동/배치/정지 경쟁 방지 · 복구 직렬화 · 푸시 중 세션 검사 직렬화 | [robot_test.py](../../web/backend/app/ws/robot_test.py#L104-L106), [routes.py](../../web/backend/app/api/routes.py#L34) |
| 비상 배치 오프셋 | `R1: +0.5m (FRONT_SUPERVISOR)`, `R2: -2.0m (REAR_GUARD)` | 사고 좌표 `map_position.x` 기준 목표점 생성 | [robot_test.py](../../web/backend/app/ws/robot_test.py#L214-L219) |
| 스냅샷 검증 | `limit = 2 * 1024 * 1024`, `b"\xff\xd8"` .. `b"\xff\xd9"` | 최대 2 MiB + `image/jpeg` + JPEG SOI/EOI 매직바이트 | [routes.py](../../web/backend/app/api/routes.py#L179-L185) |
| DB 트랜잭션 | `BEGIN IMMEDIATE`, `PRAGMA foreign_keys = ON`, `WAL`, `timeout=1` | 쓰기 경합 시 즉시 락 확보, 외래키 매 연결 강제 | [database.py](../../web/backend/app/db/database.py#L29-L35), [routes.py](../../web/backend/app/api/routes.py#L268) |

---

## 3. 현재 구현 완료 vs 잔여/미구현 항목 (솔직·명확 브리핑)

강사님이 *"지금 어디까지 됐고, 아직 안 된 건 뭐예요?"*라고 물으시면 아래 표대로 정확히 구분해서 답하시면 신뢰도가 크게 올라갑니다.

| 구분 | 항목 | 현재 상태 |
| :--- | :--- | :--- |
| **구현·검증 완료 (1단계 핵심)** | 인증·세션(`scrypt`, `HttpOnly/SameSite=Strict`, CSRF 403, CLI 비밀번호 재설정) | ✅ 완료 |
| **구현·검증 완료 (1단계 핵심)** | SQLite 5테이블 + VIEW + 5인덱스 + FK 무손실 마이그레이션 | ✅ 완료 |
| **구현·검증 완료 (1단계 핵심)** | 수동 승인 체인(`대피→인계→종료`), `start-patrol`, `safe-hold`, 중첩 정지 보호, 부분 복구 재시도(`recover`) | ✅ 완료 |
| **구현·검증 완료 (1단계 핵심)** | WS `/ws/robot/{id}`, `/ws/dashboard`, Pydantic 5종 검증, **R2→R1 회피 선중계(≤0.5s)**, 스냅샷 업로드/조회 | ✅ 완료 (현재 `ROBOT_TEST=1` 더미 연동 모드) |
| **구현·검증 완료 (1단계 핵심)** | React + **TypeScript** 관제 콘솔 (로그인, 사건/타임라인/증빙/공백, WS 구독·재연결) | ✅ 완료 (12/31 지적된 JS→TS 전환 완료됨!) |
| **1단계 잔여 (실장비 연동 전)** | 실장비 브릿지 연동 (`ROBOT_TEST` 해제, Heartbeat `>0.5s` 서버 감시 → `COMM_LOSS` 자동 기록, `app/fsm/` 11개 상태 전이 분리) | ⬜ 예정 (`app/fsm/` 빈 디렉토리) |
| **1단계 잔여 (실장비 연동 전)** | `POST /api/operator/manual-emergency` (시연용 수동 비상발령) | ⬜ 예정 |
| **1단계 잔여 (실장비 연동 전)** | `GET /stream/{robot_id}` MJPEG 프록시(10fps) & 공통 지도 `map.pgm` 캔버스 마커 오버레이 | ⬜ 예정 (현재 UI는 슬롯/좌표 텍스트 표시) |
| **2단계 확장** | `app/mock_119/` 모의 119 서버(선호출·후추가), `events.event_type` 5종 확장(`POTHOLE`/`LANE_DAMAGE`/`SUSPECTED_DUI`), `road_defects`, 운영 KPI 대시보드 | ⬜ 2단계 예정 |

---

## 4. 검증 기록 & 증명 자료 (Record & Proof)

강사님은 *"돌려보니 잘 됐다"*가 아니라 **실제 테스트 실행 로그와 정량 수치**를 원합니다. 리뷰 직전 아래 명령을 터미널에 준비해 두세요.

```powershell
# 1) 백엔드 계약·통합 자동화 테스트 7종 실행 (임시 SQLite + 실제 Uvicorn + 실제 WS/HTTP 왕복)
cd c:\rokey\A.M.R-Accident-Managing-Robot\web\backend
python -m unittest discover -s tests -v
```

### 이 테스트가 증명하는 7가지 (경계값 포함)
1. `FixtureTest.test_valid_messages` — 5종 로봇 보고 + `person_count=None(UNKNOWN)` 스키마 통과
2. `FixtureTest.test_invalid_messages` — 필수 필드 누락, 잘못된 FSM 상태(`UNKNOWN_STATE`), 인원수 범위 초과(`6`) 거절
3. `DummyRobotTest.test_full_exchange` — 로그인 → 미연결 `start-patrol` 409 거절 → R1/R2 연결 → 순찰 → 사고 배치(`R2 x=3.1`) → **R2→PC 3→R1 회피 선중계 지연 실측 (`≤ 0.5s`, 콘솔에 `ms` 출력)** → `UNKNOWN`→`2명` 인원 보고 → JPEG 스냅샷 업로드(미인증 403 / 인증 201) & 조회 → 순서 위반 `close` 409 거절 → `evacuation-confirm`→`handover`→`close`→`return_dock`→`DOCK` → `safe-hold`→`downtime_logs` 오픈→`recover`→`PRECHECK` 확인 후 `end_time` 마감까지 **전 주기 E2E 검증**
4. `DummyRobotTest.test_overlapping_holds_and_retry` — 사건 2건 동시 정지 시 1건 해제해도 전역 복구 미발행 + `start-patrol`/`close` 409 차단 + 1초 타임아웃 부분 복구 후 R2만 재전송 성공
5. `DummyRobotTest.test_disconnect_and_revoked_dashboard` — R1 단절 시 `connected: false` 푸시 + 로그아웃/재로그인 후 **구(舊) 대시보드 소켓 `1008` 강제 종료**
6. `DummyRobotTest.test_reject_invalid_connections` — 미인증 WS 거부 + `/ws/robot/R1`에서 `R2` 페이로드 위조 시 `1008` 종료
7. `RecoverySendTest.test_partial_send_preserves_progress` — R1 송신 성공·R2 송신 실패 후 재시도 시 `['R1', 'R2', 'R2']` 순서로 R2만 재송신 검증

---

## 5. 강사님 예상 압박 질문 TOP 8 & 즉답 스크립트

1. **Q. "로봇이 보낸 데이터가 잘못됐으면 로봇 쪽에서 거르면 되지, 왜 PC 3에서도 검증해요?"**
   - **A.** "로봇 브릿지(발신 측)에서도 1차 검증해 통신 낭비를 막고, PC 3(수신 측)에서도 Pydantic `MESSAGE`와 `robot_id` 경로 일치, `PersonCount` 안전경로 모순 검사를 2차 방어선으로 둬서 손상된 패킷이 DB나 다른 로봇 명령으로 전파되지 않게 했습니다."
2. **Q. "R2가 위험 차량을 감지했을 때 PC 3를 거치면 느리지 않나요?"**
   - **A.** "`robot_test.py`의 `handle_report()`에서 `EvadeSignal`은 SQLite `store_report()`를 기다리지 않고 **DB 저장 전에 즉시 `send_robot('R1', evade_command)`로 선중계**합니다. `test_full_exchange`에서 실제 WebSocket 왕복 시간을 측정해 0.5초 이내(로컬 수 ms)를 자동 검증하고 있습니다."
3. **Q. "왜 SQLite를 썼고, 동시 요청이 들어오면 깨지지 않나요?"**
   - **A.** "PC 3 단일 관제 서버 환경에서 별도 DB 서버 장애점을 없애고 경량·안정성을 확보하기 위해 SQLite 3.37+ `STRICT` + `WAL` 모드를 썼습니다. 쓰기 조작(`record_action`)은 `BEGIN IMMEDIATE` 트랜잭션으로 직렬화하고, 비동기 명령 경합은 `movement_lock`과 `recovery_lock`으로 보호합니다."
4. **Q. "실제 로봇이 안 붙어 있는데 `close`나 `safe-hold` 누르면 그냥 성공했다고 뜨나요?"**
   - **A.** "아닙니다. `routes.py`에서 로봇 미연결 시 임의로 완료 처리하지 않고 `'정지 요청 기록 · 로봇 미연결 / 정지 미확인'`, `'종료 승인 기록 · 로봇 미연결'`처럼 미확인 상태를 명시하며, `start-patrol`은 R1·R2가 모두 `IDLE` + `localization_ok` + `sensor_ok`가 아니면 `409`로 출동을 거절합니다."
5. **Q. "사건이 2개 동시에 열려 있고 둘 다 긴급 정지했는데, 하나만 풀면 로봇이 움직이나요?"**
   - **A.** "움직이지 않습니다. `database.py`의 `active_holds()`가 윈도우 함수로 전체 사건의 최신 정지 상태를 조회하고, `recover_dummy()`에서 `len(held) > 1`이면 해당 사건의 정지만 풀고 전역 `recover_safe_hold` 명령은 보내지 않습니다. 이 시나리오는 `test_overlapping_holds_and_retry`로 검증돼 있습니다."
6. **Q. "복구 명령 보냈는데 R1만 되고 R2는 통신이 튀어서 실패하면 어떡하나요?"**
   - **A.** "`recovery_sent` 집합에 이미 `PRECHECK`로 전환된 로봇을 기록해 두고 `409`를 반환합니다. 운영자가 다시 복구를 누르면 R1은 건너뛰고 실패한 R2에만 `recover_safe_hold`를 재전송하며, 둘 다 `PRECHECK`가 확인돼야만 `downtime_logs.end_time`을 닫습니다."
7. **Q. "지금 `ws/robot_test.py`가 더미 테스트용인데, 실장비 연동할 때는 어떻게 바꾸실 건가요?"**
   - **A.** "메시지 계약(`MESSAGE` 5종과 명령 JSON)은 이미 `docs/interface-contract-v1.md` §3.1–3.2와 동일하게 맞춰 두었습니다. 실장비 연동 시에는 루프백 전용 `allow_dummy()` 대신 PC 1/PC 2 브릿지 인증으로 교체하고, `app/fsm/`에 Heartbeat `>0.5s` 감시(`COMM_LOSS` 자동 기록)와 11개 FSM 전이 관리를 분리해 붙일 예정입니다."
8. **Q. "프론트엔드에서 버튼 두 번 누르거나, 조작 중에 WS 알림이 여러 개 쏟아지면 상태가 꼬이지 않나요?"**
   - **A.** "`main.tsx`에서 `pending` Ref(`run()`)로 중복 요청을 직렬 차단하고, 조작 중 들어온 `fsm_transition`·`alert_snapshot` 알림은 `updateVersion` 카운터만 올려두었다가 현재 요청이 끝난 뒤 `useEffect`에서 최신 상태로 한 번에 병합 재조회합니다."

---

## 6. 파일별 전수 라인 인덱싱 (라이브 코드리뷰 화면 공유용 치트시트)

강사님이 **"그 코드 열어보세요"** 하실 때 아래 링크를 클릭하면 **해당 파일의 정확한 줄**로 바로 이동합니다. 각 줄 옆의 **"강사님께 짚어줄 포인트"**를 그대로 읽으시면 됩니다.

---

### A. 백엔드 — 진입점 · 설정 · 인증 (`web/backend/app/`)

#### 1) [main.py](../../web/backend/app/main.py) (56줄) — FastAPI 진입점 · 보안 미들웨어
| 라인 | 심볼 / 블록 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L25–L29](../../web/backend/app/main.py#L25-L29) | `lifespan()` | 서버 기동 전 `init_database()`로 SQLite 스키마·FK 마이그레이션·초기 계정 준비 |
| [L32–L35](../../web/backend/app/main.py#L32-L35) | `FastAPI(...)`, `include_router`, `mount` | Swagger/OpenAPI 노출 비활성화(`None`), REST·WS 라우터 연결, 프론트 빌드(`/assets`) 동일 출처 서빙 |
| [L38–L47](../../web/backend/app/main.py#L38-L47) | `prevent_api_cache()` | 교차 출처 `POST`(Origin 불일치) → **403 CSRF 차단**, `/api/*` 응답에 `Cache-Control: no-store` 강제 |
| [L50–L56](../../web/backend/app/main.py#L50-L56) | `GET /` → `home()` | `web/frontend/dist/index.html` 서빙 (미빌드 시 `503` 안내) |

#### 2) [core/settings.py](../../web/backend/app/core/settings.py) (29줄) — 실행 환경 · 세션 정책
| 라인 | 심볼 / 블록 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L16–L23](../../web/backend/app/core/settings.py#L16-L23) | 경로/환경 상수 | `AMR_DB`, `AMR_DEMO`, 쿠키명 `amr_session`, 세션 유효시간 `SESSION_SECONDS = 8시간` |
| [L25–L29](../../web/backend/app/core/settings.py#L25-L29) | `valid_operator_password()` | 운영 비밀번호 12~256자 강제 (로컬 데모 모드만 숫자 4자리 PIN 허용) |

#### 3) [core/auth.py](../../web/backend/app/core/auth.py) (44줄) — 해시 · 세션 검증
| 라인 | 심볼 / 블록 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L22–L24](../../web/backend/app/core/auth.py#L22-L24) | `password_hash()` | 계정별 랜덤 `salt` + `hashlib.scrypt(n=16384, r=8, p=1)` 해싱 |
| [L27–L29](../../web/backend/app/core/auth.py#L27-L29) | `digest()` | 쿠키 원문 대신 `sha256` 해시만 DB에 저장 (DB 유출 시 세션 탈취 방지) |
| [L32–L44](../../web/backend/app/core/auth.py#L32-L44) | `operator()` (`Depends`) | 쿠키 만료시각 파싱·검사 → DB `session_token` 해시 대조 → 불일치 시 `401` |

#### 4) [core/reset_password.py](../../web/backend/app/core/reset_password.py) (55줄) — 로컬 비밀번호 재설정 CLI
| 라인 | 심볼 / 블록 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L22–L34](../../web/backend/app/core/reset_password.py#L22-L34) | `reset_password()` | 새 `salt`+`scrypt` 해시 교체와 동시에 `session_token = NULL`로 기존 세션 즉시 폐기 |
| [L37–L55](../../web/backend/app/core/reset_password.py#L37-L55) | `main()` | `getpass`로 화면 비노출 2회 확인 입력 CLI |

---

### B. 백엔드 — 관제 REST API · 승인 · 정지/복구 ([api/routes.py](../../web/backend/app/api/routes.py), 416줄)

| 라인 | 심볼 / 엔드포인트 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L32–L46](../../web/backend/app/api/routes.py#L32-L46) | `recovery_lock`, `recovery_sent`, `Login`, `Action` | 복구 직렬화 락, 부분 복구 추적 집합, 요청 Pydantic 모델 |
| [L49–L73](../../web/backend/app/api/routes.py#L49-L73) | `POST /api/auth/login` → `login()` | `hmac.compare_digest` 상수시간 비교, `WHERE password_hash = ?`로 재설정 경합 차단, `HttpOnly + SameSite=Strict` 쿠키 발급 |
| [L76–L94](../../web/backend/app/api/routes.py#L76-L94) | `GET /api/auth/session`, `POST /api/auth/logout` | 세션 확인 및 로그아웃 시 DB `session_token = NULL` + 쿠키 삭제 |
| [L97–L132](../../web/backend/app/api/routes.py#L97-L132) | `GET /api/events`, `GET /api/events/{event_id}` | `events_with_evidence` VIEW 목록 조회 + 시간순 `event_history`·`snapshots`·`safe_hold_active` 반환 |
| [L135–L182](../../web/backend/app/api/routes.py#L135-L182) | `POST /api/events/snapshot` → `upload_snapshot()`, `save_snapshot()` | `allow_dummy` 토큰 검사 → JSON 검증(422) → 2 MiB 초과(413) → `image/jpeg` + `FFD8..FFD9` 매직바이트(415) → 커밋 후 `alert_snapshot` 푸시 |
| [L185–L205](../../web/backend/app/api/routes.py#L185-L205) | `GET /api/snapshots/{id}`, `jpeg_response()` | DB BLOB JPEG 바이너리 반환 (없는 ID → 404) |
| [L208–L221](../../web/backend/app/api/routes.py#L208-L221) | `GET /api/downtime`, `POST /api/demo/events` | 감시 공백 역순 조회, 데모 모드 전용 모의 사건 생성 |
| [L224–L240](../../web/backend/app/api/routes.py#L224-L240) | `ACTIONS`, `safe_hold_active()` | `PENDING→CONFIRMED→HANDED_OVER` 순차 전이 테이블, 이력 기준 현재 정지 여부 판별 |
| [L243–L263](../../web/backend/app/api/routes.py#L243-L263) | `record_hold_downtime()` | `safe-hold` 시 R1·R2 `downtime_logs` 오픈(`ON CONFLICT DO NOTHING`), 마지막 `recover` 시에만 `end_time` 마감 |
| [L266–L299](../../web/backend/app/api/routes.py#L266-L299) | `record_action()` | `BEGIN IMMEDIATE` 트랜잭션 안에서 종료 여부·정지 잠금·타 사건 정지(`close`)·승인 순서 일괄 검증 후 DB 기록 |
| [L309–L327](../../web/backend/app/api/routes.py#L309-L327) | `POST /api/operator/start-patrol` → `start_patrol()` | `movement_lock` 획득 → 전역 정지 없음 & R1·R2 모두 `IDLE` + `localization_ok` + `sensor_ok`일 때만 `start_patrol` 전송 |
| [L330–L389](../../web/backend/app/api/routes.py#L330-L389) | `recovery_holds()`, `recover_dummy()` | **★ 핵심 예외 처리**: 타 사건 정지 남으면 전역 복구 미전송 / 마지막 정지면 미완료 로봇만 `recover_safe_hold` 전송 후 1초 내 양쪽 `PRECHECK` 대기(실패 시 재시도 가능) |
| [L392–L416](../../web/backend/app/api/routes.py#L392-L416) | `POST /api/operator/{action}` → `action()` | `user.operator_id != data.operator_id` 403 차단 → `record_action` → 더미 모드에서 `safe_hold`/`return_dock` WS 발행 |

---

### C. 백엔드 — WebSocket 오케스트레이터 ([ws/robot_test.py](../../web/backend/app/ws/robot_test.py), 272줄)

| 라인 | 심볼 / 엔드포인트 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [L28–L34](../../web/backend/app/ws/robot_test.py#L28-L34) | `ROBOT_TEST`, `TEST_TOKEN`, `State` | 11개 고정 FSM 상태 `Literal` 계약 선언 |
| [L36–L104](../../web/backend/app/ws/robot_test.py#L36-L104) | `Pose`, `Telemetry`, `Incident`, `MissionAck`, `EvadeSignal`, `PersonCount`, `MESSAGE` | 계약서 §3.1 5종 보고 스키마 + `allow_inf_nan=False`, 범위(`0~1`, `0~5`) 엄격 검증 |
| [L105–L121](../../web/backend/app/ws/robot_test.py#L105-L121) | 전역 상태·락 & `allow_dummy()` | `movement_lock`, `movement_paused`, `dashboard_push_lock`, 루프백+16자 이상 토큰 `hmac.compare_digest` 검증 |
| [L124–L133](../../web/backend/app/ws/robot_test.py#L124-L133) | `send_robot()` | 소켓 송신 예외 시 `False` 반환 (단절된 로봇을 성공으로 오판하지 않음) |
| [L136–L171](../../web/backend/app/ws/robot_test.py#L136-L171) | `push()`, `WS /ws/dashboard` → `dashboard_socket()` | **★ 보안 포인트**: 매 푸시마다 `operator(socket)` 재검증 → 로그아웃·재로그인된 구(舊) 탭 즉시 `1008` 강제 종료 |
| [L174–L198](../../web/backend/app/ws/robot_test.py#L174-L198) | `store_report()` | `Incident` 신규 `events` INSERT, `PersonCount` 인원수 UPDATE, 모든 보고 `event_history` 기록 |
| [L201–L246](../../web/backend/app/ws/robot_test.py#L201-L246) | `handle_report()` | • **L203–L206**: `Telemetry` → 즉시 UI 푸시<br>• **L207–L227**: `Incident` → `map_version` 일치 검사 → 정지 중 아니면 R1(`+0.5m`)/R2(`-2.0m`) `dispatch_emergency`<br>• **L228–L237**: **★ `EvadeSignal` → DB 저장 전 `evade_command` R1 최우선 선중계 (`≤0.5s`)**<br>• **L238–L244**: `PersonCount` → `is_unknown`/`evac_path_safe` 모순 패킷 차단 |
| [L249–L272](../../web/backend/app/ws/robot_test.py#L249-L272) | `WS /ws/robot/{robot_id}` → `robot_socket()` | 중복 접속 차단, 경로 `robot_id != data.robot_id` 위조 시 `1008` 종료, `finally`에서 `connected: False` UI 푸시 |

---

### D. 백엔드 — SQLite DB ([db/database.py](../../web/backend/app/db/database.py), 147줄 & [db/schema.sql](../../web/backend/app/db/schema.sql), 106줄)

| 파일 & 라인 | 심볼 / 테이블 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [database.py L29–L34](../../web/backend/app/db/database.py#L29-L34) | `connect()` | 매 연결마다 `PRAGMA foreign_keys = ON` + `timeout=1` + 컨텍스트 자동 커밋/롤백 |
| [database.py L48–L64](../../web/backend/app/db/database.py#L48-L64) | `active_holds()`, `movement_blocked()` | `ROW_NUMBER() OVER (PARTITION BY event_id ORDER BY history_id DESC)`로 전역 정지 사건 판별 |
| [database.py L67–L99](../../web/backend/app/db/database.py#L67-L99) | `migrate_event_operator_fk()` | 기존 데이터 보존하며 `events.operator_id` FK 무손실 추가 + `PRAGMA foreign_key_check` |
| [database.py L102–L147](../../web/backend/app/db/database.py#L102-L147) | `seed_demo()`, `init_database()` | 스키마 적용, 초기 `op_01` 생성, 데모 모드 초기 사건·증빙 시딩 |
| [schema.sql L12–L48](../../web/backend/app/db/schema.sql#L12-L48) | `WAL`, `operators`, `events` | `STRICT` 테이블, `map_x/y/yaw` 동시 NULL/존재 `CHECK`, `person_count BETWEEN 0 AND 5` |
| [schema.sql L50–L81](../../web/backend/app/db/schema.sql#L50-L81) | `event_history`, `event_snapshots` | `payload_json` JSON 객체 검사, `(event_id, history_id)` **복합 FK**로 타 사건 스냅샷 혼입 차단 |
| [schema.sql L83–L105](../../web/backend/app/db/schema.sql#L83-L105) | `downtime_logs`, 인덱스, `events_with_evidence` VIEW | 부분 유니크 인덱스 `downtime_open_reason(WHERE end_time IS NULL)` + 최신 증빙 서브쿼리 VIEW |

---

### E. 프론트엔드 (`web/frontend/src/`)

| 파일 & 라인 | 심볼 / 컴포넌트 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [main.tsx L24–L45](../../web/frontend/src/main.tsx#L24-L45) | `LoginForm` | `FormData`로 제출 후 즉시 `form.reset()` (비밀번호 React state·스토리지 미보관) |
| [main.tsx L73–L86](../../web/frontend/src/main.tsx#L73-L86) | `run()` | `pending` Ref로 중복 클릭(연타) 직렬 차단 + `401` 수신 시 `clearSession()` 자동 로그아웃 |
| [main.tsx L114–L143](../../web/frontend/src/main.tsx#L114-L143) | `loadDetail()`, `updateVersion` `useEffect` | `Promise.all`로 사건·공백 동시 갱신 + 조작 중 들어온 WS 알림은 버전 카운터로 누적해 종료 후 1회 병합 재조회 |
| [main.tsx L145–L158](../../web/frontend/src/main.tsx#L145-L158) | `sendAction()` | `409` 충돌 시에도 최신 사건 상태를 재조회해 UI와 DB 동기화 유지 |
| [Dashboard.tsx L25–L42](../../web/frontend/src/components/Dashboard.tsx#L25-L42) | `Timeline` | `Asia/Seoul` 시각 포맷 + `event_history` 시간순 목록 + 증빙 보기 링크 |
| [Dashboard.tsx L69–L106](../../web/frontend/src/components/Dashboard.tsx#L69-L106) | `CasePanels` | `PENDING→CONFIRMED→HANDED_OVER` 버튼 순차 활성, `safe_hold_active` 시 일반 버튼 잠금 + `[관제 정지 해제]` 노출 |
| [Dashboard.tsx L119–L156](../../web/frontend/src/components/Dashboard.tsx#L119-L156) | `/ws/dashboard` `useEffect` | `robot_state_update` 반영, `fsm_transition`/`alert_snapshot` 시 `onEventUpdate()`, 재연결 시 누락 데이터 REST 보충 |
| [api.ts L12–L33](../../web/frontend/src/services/api.ts#L12-L33) | `ApiError`, `api()` | HTTP 상태코드를 유지한 오류 객체로 401(인증)·409(순서/잠금) 분기 처리 |
| [operator.ts L11–L51](../../web/frontend/src/types/operator.ts#L11-L51) | 계약 TypeScript 타입 | `OperatorAction`, `EventDetail`, `EventHistory`, `Downtime` 계약 타입 정의 |

---

### F. 자동화 테스트 (`web/backend/tests/`)

| 파일 & 라인 | 테스트 클래스 / 메서드 | 강사님께 짚어줄 포인트 |
| :--- | :--- | :--- |
| [dummy_robot.py L20–L68](../../web/backend/tests/dummy_robot.py#L20-L68) | `telemetry`, `incident`, `ack`, `approach`, `people`, `snapshot` | 계약서 §3.1·§3.3 재사용 픽스처 & JPEG multipart 생성기 |
| [test_dummy_robot.py L44–L60](../../web/backend/tests/test_dummy_robot.py#L44-L60) | `FixtureTest` (2종) | 유효 5종 통과 + 필수값 누락·잘못된 상태·인원 `6` 거절 |
| [test_dummy_robot.py L120–L211](../../web/backend/tests/test_dummy_robot.py#L120-L211) | `test_full_exchange` | 전 주기 E2E 왕복 + **L152–L156: `R2 → PC 3 → R1` 회피 선중계 지연 `≤0.5s` 실측 출력** |
| [test_dummy_robot.py L213–L275](../../web/backend/tests/test_dummy_robot.py#L213-L275) | `test_overlapping_holds_and_retry` | 중첩 정지 시 전역 복구 차단 + 부분 복구 타임아웃 후 R2만 재전송 검증 |
| [test_dummy_robot.py L277–L317](../../web/backend/tests/test_dummy_robot.py#L277-L317) | `test_disconnect_and_revoked_dashboard`, `test_reject_invalid_connections` | 로봇 단절 푸시 + 세션 폐기 시 구 WS `1008` 강제 종료 + ID 위조 차단 |
| [test_dummy_robot.py L320–L354](../../web/backend/tests/test_dummy_robot.py#L320-L354) | `RecoverySendTest.test_partial_send_preserves_progress` | 부분 송신 실패 시 `['R1', 'R2', 'R2']`로 실패 로봇만 재시도 검증 |

---

## 7. 리뷰 직전 3분 준비 체크리스트

- [ ] VS Code 탭 미리 열어두기: `routes.py`, `robot_test.py`, `database.py`, `schema.sql`, `Dashboard.tsx`, `main.tsx`, `test_dummy_robot.py`
- [ ] 터미널 창에 `python -m unittest discover -s tests -v` 준비 (실행 시 7개 PASS + `Loopback R2 -> PC 3 -> R1: XX.X ms` 즉시 시연 가능)
- [ ] 다이어그램 초안(`system_monitor_architecture_draft.png`) 화면에 띄워두고 **"프론트엔드 → FastAPI 보안/REST → WS 선중계/DB → 외부 경계"** 순서로 2분 브리핑 리허설
