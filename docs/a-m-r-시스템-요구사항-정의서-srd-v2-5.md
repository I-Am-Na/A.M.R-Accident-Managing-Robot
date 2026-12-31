# A.M.R (Accident Managing Robot) 시스템 요구사항 정의서 (SRD)

| 항목 | 내용 |
| :--- | :--- |
| **문서 버전** | **V2.5 (BRD V2.5 정합 · PC 3대 분산 아키텍처 및 인터페이스 명세 반영)** |
| **작성일** | 2026-12-29 |
| **기준 문서** | [A.M.R 비즈니스 요구사항 정의서 (BRD V2.5)](a-m-r-비즈니스-요구사항-정의서-brd-v2-5.md) (`BR-C01~C08`, `BR-T01~T20`, `SC-01A~SC-16`) |
| **핵심 운용 목적** | 안전순찰원의 현장 노출 경감 및 **사고 당사자가 간이 교통 통제 키트(안전삼각대·불꽃신호기 등)를 직접 설치·통제할 때 발생하는 2차 사고 위험을 AMR(R2)이 대신 수행** |

---

## 1. 시스템 아키텍처 및 분산 배치 (PC 3대 구성)

실내 5~10m 축소 도로에서 **TurtleBot4 Standard 2대(R1·R2)**를 GPS 없이 운용하며, 멀티로봇 TF·네임스페이스 혼선을 원천 차단하기 위해 **ROS 2 도메인을 1:1로 격리한 PC 3대 분산 구조**를 적용합니다.

![A.M.R 시스템 통신 구조도](images/amr_network_architecture.png)

### 1.1 노드별 역할 및 네트워크 배치

| 기기 | 네트워크 / ROS 2 설정 | 담당 역할 |
| :--- | :--- | :--- |
| **AMR 1 (`R1` · `robot3`)** | `192.168.107.103` · `ROS_DOMAIN_ID=3` / Fast DDS **Client** (`PC1:11811`) | 전방 감독 · 인원 확인 · 대피 안내 / 센서 발행(`compressed` 640×480, 10~15fps), Create3 구동·Dock *(내부 Discovery Server Off)* |
| **AMR 2 (`R2` · `robot11`)** | `192.168.107.111` · `ROS_DOMAIN_ID=4` / Fast DDS **Client** (`PC2:11812`) | 후방 `2.00±0.10m` 경계 · 경고 / 센서 발행(`compressed` 640×480, 10~15fps), Create3 구동·경고·Dock *(내부 Discovery Server Off)* |
| **PC 1** (`i7 + RTX 4070`) | `ROS_DOMAIN_ID=3` / Discovery **Server** (`:11811`) + 중앙 서버 **Client** | R1 AMCL·Nav2, R1 GPU Vision(`RT-DETRv2-S` + `ByteTrack` + `OpenCV`, 세그멘테이션/2단계: `SegFormer-B0` · 성능 미달 시 차선책 `YOLOv11`), 스냅샷 캡처, R1 MJPEG 송출, PC 3 브릿지 |
| **PC 2** (서브 PC) | `ROS_DOMAIN_ID=4` / Discovery **Server** (`:11812`) + 중앙 서버 **Client** | R2 AMCL·Nav2, R2 경량 Vision(후속 접근 차량 TTC/TTE 추적), 스냅샷 캡처, R2 MJPEG(토글 시), PC 3 브릿지 |
| **PC 3** (중앙통제·관제) | **ROS 2 미연결** / FastAPI·WebSocket **Server** | **중앙통제 오케스트레이터(2대 협업 상태 머신)**, 관제 모니터링 웹 UI(1대 선택 10fps 영상·수동 승인), 사건/스냅샷 DB, 모의 119 API 서버 |

### 1.2 공통 운영 기준
* **공통 지도 동기화**: R1(PC 1)으로 생성·검수 승인한 `map.pgm + map.yaml` 및 의미 지도 YAML/JSON을 PC 1·PC 2에 동일 버전(`map_version`)으로 배포합니다.
* **시간 동기화**: PC 1·PC 2·PC 3·R1·R2 모두 NTP(`chrony`)로 동기화해 통신 지연(`>0.5s`) 판정과 DB 타임스탬프 정합성을 보장합니다.
* **비상 시 GPU 우선순위**: `EMERGENCY` 전환 즉시 PC 1의 2단계 평시 추론(`SegFormer-B0` / 차선책 `YOLOv11`)을 중단하고 1단계 비상 인지(인원 확인 `≤1.5s`)에 GPU를 집중합니다.

---

## 2. 기능 요구사항 (`SR-F01 ~ SR-F22`)

| ID | 단계 | 요구사항 명 | 상세 명세 (Shall) | 연결 BR |
| :--- | :---: | :--- | :--- | :--- |
| **SR-F01~F05** | 1단계 | SLAM 매핑·순찰·IDLE | GPS 없이 LiDAR SLAM 정적 지도(`map.pgm/yaml`) 및 분리된 의미 지도(차로·안전지대·금지구역)를 구축하고, 2대 공통 정렬(≤0.15m)·반복 순찰(커버리지 100%, 편도 ≤35초)·IDLE 2차 사고 감시·위치 불확실 시 `SAFE_HOLD` 차단을 수행해야 한다. | BR-T01, T13, T14 |
| **SR-F06~F08** | 1단계 | 사고 감지·협업 배치 | `RT-DETRv2-S` + `ByteTrack`(ID 유지) 기반으로 `(차량 간 접촉 의심 OR 비정상 배치·방향) AND 차로 차단` 연속 프레임 판정(속도≤0.05 m/s·3초 정지·급감속 조건 제외, 정상 정체 오탐 0건, ≤2.0초 전환), ≤20.0초 내 R1 전방·R2 후방(`2.00±0.10m`) 배치(이격 ≥0.30m), 0.2초 주기·≤0.5초 지연 공유를 유지해야 한다. | BR-T04~T06 |
| **SR-F09** | 1단계 | 후방 경고(간이 통제 대체)·회피 신호 | R2는 사고 당사자가 간이 교통 통제 키트를 직접 설치·통제하지 않도록 후방 접근 차량(정밀도 ≥85%, 재현율 ≥90%)에 Create3 부저(`/cmd_audio`) 주의 비프음 경고 및 관제 UI 알림을 출력하고, TTC ≤3.0초 또는 TTE ≤5.5초 비정상 접근 시 0.5초 내 PC 3를 경유해 R1으로 회피 신호를 전달해야 한다. | BR-T07 |
| **SR-F10~F12** | 1단계 | 인원 확인·대피·수동 승인·복귀 | R1은 전방 배치 완료 즉시 인원수(0~5명, ≥90%) 확인 후 안전 경로 확인 시 부저 유도 알림음 출력 및 안전지대 동행 유도 이동을 수행(확인 불가·지연 >0.5초·경로 위험 시 소리·이동 즉시 정지)하고, R2 위험 접근 회피 신호 수신 시 즉시 긴급 사이렌 패턴 격상 후 1.5초 내 잔여 인원 재확인(성공 시 이동 유지, 실패 시 정지)을 수행하며, 종료 승인 전 경고 유지(≤3초 간격), 관제 담당자 수동 승인 후 5초 내(Nav2 최대 5초 대기) 복귀 출발 및 전체 2분 제한(재시도 1회 포함) 내 자동 Dock(≥90%)을 수행해야 한다. 복귀·도킹 실패 또는 시간 초과 시 `SAFE_HOLD`로 잠그지 않고 정지 후 실패 사유(`detail`)를 보고하며 관제 재승인을 대기해야 한다. | BR-T08~T12 |
| **SR-F13~F14** | 2단계 | 모의 119 API 자동 호출 | 사고 확정(수동 포함) 시 PC 3 중앙 서버가 모의 119 API를 자동 호출(인원 확인 전 선호출·후추가)하며, 동일 사건 중복 호출 0건, 실패 시 재시도·담당자 알림, 실제 119 송신 0건을 보장해야 한다. | BR-T15 |
| **SR-F15~F19** | 2단계 | 2차 통합 객체 인식 *(일정 여유도별 택1)* | 1단계 게이트 전수 통과 후, 남은 일정에 따라 아래 중 **택1**하여 통합하고 탐지 스냅샷·메타데이터를 PC 3 UI(≤3.0초 알림) 및 DB로 전송해야 한다.<br>• **Option 1 (빡빡할 때 · 최우선) — 포트홀·차선 손상 탐지 (`SR-F17~F18`)**: 포트홀(≥10)·차선(≥20) 정밀도·재현율 ≥85%, 중복 ≤10%, 위치 오차 ≤0.30m, 승인 지도 자동 변경 0회<br>• **Option 2 (덜 빡빡할 때) — 인원 트래킹 & 지능형 대피 유도 (`SR-F19`)**: 현장 인원 추적 및 대피 경로 가용성 동적 재평가, 위험 방향 안내 차단<br>• **Option 3 (여유로울 때) — 졸음·음주 운전 컨텍스트 탐지 (`SR-F15~F16`)**: 이상 주행 분류(졸음·부주의·고장 병기, 음주 확정·단속 0건, 낙하물 제외) | BR-T02, T03, T16~T18 |
| **SR-F20** | 2단계 | 비상 우선순위 선점 | 평시 탐지 중 사고 감지 시 2.0초 내 평시 추론을 중단하고 비상 대응을 선점하며, 종료 승인 후 5.0초 내 평시 재개 및 중단/재개 이력을 저장해야 한다. | BR-T20 |
| **SR-F21~F22** | 공통 | 중앙 관제·스냅샷·영상·감사 로그 | PC 3에서 동일 `event_id`로 2대 상태·경고·**증빙 스냅샷(`evidence_ref`)**·수동 승인·2단계 이력을 1.0초 내 DB 저장/조회하고, **1대 선택 실시간 영상(`[R1 / R2]`, 10fps MJPEG)** 및 충전·장애 공백 이력을 제공해야 한다. | BR-T12, T19, C01~C08 |

---

## 3. 비기능 요구사항 (`SR-N01 ~ SR-N06`)

* **SR-N01 (실시간성)**: 상태 공유 ≤0.5초(주기 0.2초), 비상 전환 ≤2.0초, 회피 신호 ≤0.5초, 인원 확인 ≤1.5초, 장애 정지/대체 ≤1.0초, DB 저장 ≤1.0초, UI 알림 ≤3.0초.
* **SR-N02 (안전성)**: 통신(>0.5초)·센서·위치(`UNKNOWN`)·저전압·부저 장애 시 1.0초 내 `SAFE_HOLD` 또는 PC 3 관제 UI 긴급 알림 대체 *(로봇 OLED/LED 1단계 제외)*, 충돌·금지구역 침입 0건.
* **SR-N03 (가용성)**: 실내 시연 가용성 ≥95%, 충전·장애로 인한 비가용 공백 자동 기록.
* **SR-N04 (법적·보안 격리)**: 실제 119/경찰 망 송신 0건, 음주 단속 확정 0건, 무단 외부 전송 0건.
* **SR-N05 (원가 통제)**: 실내 PoC 추가 장비 구매비 0원.
* **SR-N06 (회귀 안전성)**: 2단계 확장 시 1단계 게이트(`SC-01A, SC-02~11`) 100% 회귀 통과 필수(저해 시 2단계 비활성화).

---

## 4. 모듈 간 인터페이스 명세

### 4.1 ROS 2 내부 인터페이스 (PC 1 ↔ R1 `DOMAIN 3` / PC 2 ↔ R2 `DOMAIN 4`)

| 방향 | 토픽 / 액션명 | 메시지 / 액션 타입 | 주기 / 지연 기준 | 용도 |
| :--- | :--- | :--- | :--- | :--- |
| AMR → PC | `/scan`, `/odom`, `/battery_state`, `/dock_status` | `LaserScan`, `Odometry`, `BatteryState`, `DockStatus` | 1~20 Hz (BEST_EFFORT) | AMCL 위치 추정 및 저전압·도킹 감시 (`rplidar_node`, `create3`) |
| AMR → PC | `/oakd/rgb/image_raw/compressed` | `sensor_msgs/CompressedImage` | 10~15 Hz (640×480) | Vision 추론 · 스냅샷 캡처 · MJPEG (`oakd_camera`) |
| PC 내부 | `/initialpose`, `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | 초기 1회 / ≤0.2초 주기 | 초기 정렬 및 공통 `map` 기준 실시간 좌표 (`amcl`) |
| PC → AMR | `/navigate_to_pose` *(Action)* | `nav2_msgs/action/NavigateToPose` | 이벤트 (≤20.0초 배치) | Nav2 9노드(`lifecycle_manager`·`map_server`·`amcl`·`bt_navigator`·`planner_server`·`controller_server`·`behavior_server`·`velocity_smoother`·`collision_monitor`) 주행 |
| PC → AMR | `/dock`, `/undock` *(Action)* | `irobot_create_msgs/action/Dock`, `Undock` | 이벤트 (완료율 ≥90%) | 자동 출동 및 복귀 도킹 (`create3`) |
| PC → AMR | `/cmd_vel`, `/cmd_audio`<br>*(1단계 제외·선택: `/hmi/display/message`, `/hmi/led`)* | `Twist`, `AudioNoteVector` | 즉시 (≤1.0초) / ≤3.0초 | `SAFE_HOLD` 긴급 정지(`0.0`), Create3 부저 패턴 구분 출력(`WARN` R1 유도 알림음·R2 주의 비프 / `EVAC` 긴급 사이렌 패턴) |

### 4.2 중앙통제 연동 인터페이스 (PC 1·PC 2 ↔ PC 3)

| 프로토콜 | 엔드포인트 / 채널 | 방향 | 핵심 페이로드 및 지연 기준 |
| :--- | :--- | :--- | :--- |
| **WebSocket** | `ws://<PC3_IP>:8000/ws/robot/{robot_id}` | PC 1·2 → PC 3 | `telemetry` (0.2s 주기: `map_position`, `state`, `battery`, `latency_ms`), `incident_detected`, `evade_signal` (R2→R1 중계 **≤0.5s**), `person_count` (`0~5` / `UNKNOWN`) |
| **WebSocket** | `ws://<PC3_IP>:8000/ws/robot/{robot_id}` | PC 3 → PC 1·2 | `start_patrol` (관제 순찰 시작), `dispatch_emergency` (배치 목표 좌표), `evade_command` (R1 회피 지시), `safe_hold` (즉시 정지), `return_dock` (종료 승인 후 복귀) |
| **REST** | `POST /api/auth/login`<br>`POST /api/auth/logout` | PC 3 UI → PC 3 | 담당자 로그인(`{username, password}` → 세션/Bearer 토큰) · 로그아웃 (미인증 요청 `401/403` 차단) |
| **REST** | `POST /api/events/snapshot`<br>`GET /api/snapshots/{id}` | PC 1·2 → PC 3<br>PC 3 UI → PC 3 | `multipart/form-data`: JPEG(`event_snapshots.jpeg` BLOB 저장) + JSON 메타 → DB **≤1.0s**, UI **≤3.0s** / 증빙 JPEG 조회 |
| **REST** | `POST /api/operator/{action}` | PC 3 UI → PC 3 | 관제 담당자 수동 통제 (`start-patrol`, `evacuation-confirm`, `handover`, `close`, `safe-hold`, `map-candidate-approve`) |
| **HTTP Stream** | `GET /stream/{robot_id}` | PC 1·2 → PC 3 UI | `multipart/x-mixed-replace` MJPEG 실시간 영상 (1대 선택 토글 `[R1 / R2]`, 10fps 제한) |
| **REST (2단계)** | `POST /mock-119/dispatch`<br>`PATCH /mock-119/dispatch/{event_id}` | PC 3 → 모의 119 | 사고 확정 즉시 선호출 → R1 인원 확인 후 추가 전달 (중복 0건, 실패 시 재시도·알림, 실제 119 송신 0건) |

---

## 5. 사건 · 증빙 DB 핵심 스키마 (PC 3 · SQLite `STRICT` · `WAL` · 외래키 활성화)

* **`operators` (1단계 관제 담당자 인증·세션)**:
  `operator_id` (TEXT PK), `username` (TEXT NN UNIQUE), `password_hash` (TEXT NN), `role` (TEXT NN `'OPERATOR'`), `last_login_at` (TEXT NULL), `session_token` (TEXT NULL) — 로그인(`POST /api/auth/login`)·로그아웃(`POST /api/auth/logout`) 및 수동 조작 권한 검증에 사용
* **`events` (1단계 사건별 최신 상태·조작 결과 · ≤1.0초 저장, `ACCIDENT / NEAR_MISS`)**:
  `event_id` (TEXT PK), `segment_id` (NN `'POC-SEG-01'`), `map_version` (NN), `robot_id` (NULL), `event_type` (NN), `timestamp` (NN), `map_x` / `map_y` / `map_yaw` (REAL NULL — 전부 존재 또는 전부 NULL), `confidence` (REAL NULL), `decision_reason` (NN), `risk_state` (NN `'UNKNOWN'`), `warning_status` (NN `'UNKNOWN'`), `person_count` (INTEGER NULL — `NULL`이 `UNKNOWN`), `evacuation_status` (NN `'PENDING'`), `operator_id` (NULL), `approval_time` (NULL — 존재 시 `operator_id` 필수), `resolution` (NN `'OPEN'`)
* **`event_history` (1단계 사건 타임라인·상태·경고·승인·ACK · `events` 1:0..N)**:
  `history_id` (INTEGER PK), `event_id` (FK → `events.event_id`), `entry_type` (NN), `timestamp` (NN), `received_at` (NN), `robot_id` (NULL), `operator_id` (NULL — `OPERATOR_ACTION` 필수), `payload_json` (NN `'{}'`), `UNIQUE (event_id, history_id)`
* **`event_snapshots` (1단계 증빙 JPEG·촬영 메타데이터 · `event_history` 1:0..1)**:
  `snapshot_id` (INTEGER PK), `event_id` (NN), `history_id` (NN), `robot_id` (NN), `map_x` / `map_y` / `map_yaw` (REAL NN), `confidence` (REAL NN), `decision_reason` (NN), `evidence_ref` (TEXT NN UNIQUE), `jpeg` (BLOB NN — 빈 값 금지), 복합 FK `(event_id, history_id)` → `event_history`
* **`events_with_evidence` (VIEW)**:
  `events` 전체 필드 + 동일 `event_id`의 최신 `snapshot_id` 기준 `evidence_ref` (`NULL` 허용, 사건 상세에서는 `event_snapshots` 전체 목록 조회)
* **`downtime_logs` (1단계 감시 공백 이력)**:
  `log_id` (INTEGER PK), `robot_id` (NN), `event_id` (선택 FK → `events.event_id`), `reason` (`CHARGING` / `COMM_LOSS` / `SENSOR_FAULT` / `SAFE_HOLD`), `start_time` (NN), `end_time` (NULL — 진행 중, `end_time >= start_time`, 열린 공백은 `(robot_id, reason)` 최대 1건 `UNIQUE`)
* **조회 인덱스**: `events_recent (timestamp DESC, event_id)`, `history_timeline (event_id, timestamp, history_id)`, `snapshots_event (event_id, snapshot_id)`, `downtime_recent (start_time DESC, log_id)`, `downtime_open_reason (robot_id, reason) UNIQUE WHERE end_time IS NULL`
* **`mock_119_logs` (2단계 모의 119 연동)**:
  `event_id` (FK → `events.event_id`), `report_status`, `report_payload`, `call_timestamp`, `retry_count`, `mock_receipt`
* **`road_defects` (2단계 결함 및 지도 변경 후보 — 승인 전 주행 지도 자동 변경 0회)**:
  `defect_id`, `event_id` (FK → `events.event_id`), `defect_type`, `map_position`, `evidence_ref`, `review_status` (`PENDING` / `APPROVED` / `REJECTED`), `operator_id`

---

## 6. 시스템 상태 머신 (FSM) 전이 규칙

| 현재 상태 | 진입 조건 / 트리거 | 주요 동작 | 다음 상태 |
| :--- | :--- | :--- | :--- |
| **`PRECHECK`** | 부팅 · 맵 로드 완료 | 공통 `map` 정렬(≤0.15m), 센서·통신·배터리 점검 | 정상 → `IDLE` (출동 대기)<br>불량 → `SAFE_HOLD` |
| **`PATROL` / `IDLE`** | `PRECHECK` 통과(`IDLE`) 후 **관제 `[순찰 시작]` 승인** | `WS start_patrol` 수신 시 `/undock` 후 반복 순찰(편도 ≤35초) · IDLE 2차 사고 감시 *(2단계 택1 평시 탐지 병행)* | 정차/차단 징후 → `ASSESS` |
| **`ASSESS`** | 차량 간 접촉 의심·비정상 배치/방향 또는 차로 차단 관측 | 정상 정체(정렬·비접촉) vs 1차 사고 판별: `(접촉 의심 OR 배치·방향 이상) AND 차로 차단` 연속 프레임 유지 확인 | 정상 정체 → `PATROL/IDLE`<br>사고 확정(≤2.0s) → `EMERGENCY` |
| **`EMERGENCY`** | 사고 확정 (자동 또는 CLI 수동) | 평시 추론 즉시 중단, `event_id` 발급, ≤20.0s 내 R1 전방·R2 후방(2.00m) 배치 *(2단계: 모의 119 선호출)* | 배치 완료 → `WARN` |
| **`WARN`** | R1·R2 배치 완료 | R2 후방 부저 주의 비프음·접근 차량 감시, **R1 배치 즉시 인원 확인(`person_count`) 및 안전 경로 확인 시 부저 유도 알림음 출력·안전지대 동행 유도 이동** *(확인 불가·지연 >0.5s·경로 위험 시 소리·이동 즉시 정지)* | 비정상 접근(≤0.5s) → `EVAC`<br>관제 개입·인계 → `HANDOVER` |
| **`EVAC`** | R2 비정상 접근 감지 (`evade_signal` ≤0.5s) | **즉시 긴급 사이렌 패턴(`/cmd_audio`) 격상**, R1 ≤1.5s 내 잔여 인원·안전 경로 재확인 *(성공 시 안전지대 이동 유지, 실패·지연 시 정지 및 `UNKNOWN`/`FAILED` 보고)* | 관제 개입·인계 → `HANDOVER` |
| **`HANDOVER`** | 현장 통제·유관기관 도착 | 관제 담당자 **수동 대피 확인 · 인계 기록 · 수동 종료 승인** 대기 *(승인 전 경고 유지)* | 종료 승인(≤5.0s) → `RETURN / DOCK` |
| **`RETURN / DOCK`** | 관제 수동 종료 승인 | 승인 검증(`ACCEPTED`) → Nav2 최대 5초 대기 → 전체 2분 제한(재시도 1회 포함) 내 안전 경로 복귀·자동 Dock(≥90%) · 감사 로그 마감 *(2단계: ≤5.0s 평시 재개)*<br>*(실패·2분 초과 시 `SAFE_HOLD` 미잠금, 정지 후 `FAILED(detail)` 보고 및 관제 재승인 대기 · 자동 재출발/순찰 금지)* | 완료(`ARRIVED`) → `PATROL / IDLE`<br>실패(`FAILED`) → 정지·관제 재승인 대기 |
| **`SAFE_HOLD`** | **전 구간 예외**: 통신 >0.5s, 위치/센서 `UNKNOWN`, 저전압, 막힘*(단, `RETURN / DOCK` 복귀 중 길 막힘·도킹 실패는 제외)*, 수동 정지 | **≤1.0s 즉시 안전 정지**, PC 3 관제 UI 긴급 알림 대체, 공백 이력 기록, 신규 자율 주행 0회 | 관제 수동 복구 → `PRECHECK` / `HANDOVER` |
