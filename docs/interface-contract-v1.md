# A.M.R 파트 간 입출력 인터페이스 계약서 (Interface Contract V1.1)

> **기준 문서**: [SRD V2.5](a-m-r-시스템-요구사항-정의서-srd-v2-5.md) · [BRD V2.5](a-m-r-비즈니스-요구사항-정의서-brd-v2-5.md)  
> **작성 목적**: PM이 하드웨어·소프트웨어 경계(ROS 2 토픽·액션, WebSocket, REST, DB 필수 필드, FSM 상태명)를 먼저 고정하고, 각 파트(AMR / Vision / 시스템 모니터링)가 경계 내부 상세 플로우와 구현을 병렬 진행한 뒤 무리 없이 통합하기 위한 기준 계약서입니다.

---

## 1. 공통 규칙 (전 파트 필수 준수)

### 1.1 네트워크 & 도메인 고정값
| 구분 | 식별자 (`robot_id`) | 로봇명 / IP | `ROS_DOMAIN_ID` | Discovery Server | 비고 |
| :--- | :--- | :--- | :---: | :--- | :--- |
| **AMR 1 ↔ PC 1** | `"R1"` | `robot3` (`192.168.107.103`) | `3` | `PC1_IP:11811` | 전방 감독 · 인원 확인 · GPU Vision |
| **AMR 2 ↔ PC 2** | `"R2"` | `robot11` (`192.168.107.111`) | `4` | `PC2_IP:11812` | 후방 `2.00±0.10m` 경계 · 접근 추적 |
| **PC 3 (중앙 서버)** | — | — | **ROS 2 미연결** | — | FastAPI/WebSocket (`:8000`), UI, DB, 모의 119 |

### 1.2 공통 FSM 상태 문자열 (`state` Enum)
모든 파트(AMR 브릿지, Vision, PC 3 오케스트레이터, UI, DB)는 아래 문자열을 **대문자 그대로** 사용합니다.

```text
PRECHECK | PATROL | IDLE | ASSESS | EMERGENCY | WARN | EVAC | HANDOVER | RETURN | DOCK | SAFE_HOLD
```

### 1.3 공통 좌표계 · 시간 · 이벤트 타입 · DB 누락 방지 규칙
* **좌표계**: 공통 정적 지도 `map` 기준 (`x`, `y` 단위 `m`, `yaw` 단위 `rad`). PC 1·PC 2는 동일 `map_version` 사용.
* **타임스탬프**: ISO-8601 KST/UTC 오프셋 포함 (`2026-12-30T11:30:00.123+09:00`), 전 기기 NTP(`chrony`) 동기화.
* **`event_type` Enum**: `ACCIDENT` | `NEAR_MISS` | `POTHOLE` | `LANE_DAMAGE` | `SUSPECTED_DUI` *(낙하물 탐지 제외)*
* **DB 필수 필드 누락 0건 & 1단계 SQLite 정규화 규칙 (`STRICT` · `WAL` · FK 활성화)**:
  * **1단계 5테이블 + 1 VIEW**: `operators`(담당자 로그인·세션 인증), `events`(최신 상태·조작 결과, `map_x/y/yaw`, `person_count NULL=UNKNOWN`), `event_history`(타임라인·상태·경고·승인·ACK, `1:0..N`), `event_snapshots`(증빙 `jpeg BLOB` + 메타데이터, 복합 FK `1:0..1`), `downtime_logs`(감시 공백, `event_id` 선택 FK, 열린 공백 `(robot_id, reason)` 최대 1건 `UNIQUE`), `events_with_evidence` VIEW(`events` + 최신 `evidence_ref`).
  * 로봇 페이로드에 없는 1단계 필수 필드는 **PC 3 서버가 기본값(`segment_id="POC-SEG-01"`, `risk_state="UNKNOWN"`, `evacuation_status="PENDING"`, `resolution="OPEN"`) 및 현재 FSM 상태로 자동 보완**합니다. (`2단계`: `mock_119_logs`, `road_defects`를 `event_id` FK로 확장)
* **배터리 보호 · 충전 분기 기준 (`/battery_state`)**:
  * **`PRECHECK` (출동 전)**: 기준 미만 시 출동 금지(`IDLE`/충전 유지) 및 `downtime_logs(CHARGING)` 기록
  * **평시(`PATROL`) 저전압**: 순찰 중단 → 자동 복귀 및 `/dock` 충전 전환 + `downtime_logs(CHARGING)` 기록
  * **위험 저전압(전 구간)**: 즉시 `SAFE_HOLD`(`/cmd_vel = 0.0`) + 대체 경고 + `downtime_logs(SAFE_HOLD)` 및 관제 알림
* **지연·안전 임계치**:
  * `telemetry` 전송 주기 `≤ 0.2s`, 통신 타임아웃 `> 0.5s` 시 `SAFE_HOLD`
  * R2 → PC 3 → R1 회피 신호 중계 `≤ 0.5s` (DB 로깅보다 선중계 우선)
  * `SAFE_HOLD` 긴급 정지(`/cmd_vel = 0.0`) `≤ 1.0s`

---

## 2. 경계 A — ROS 2 내부 인터페이스 (AMR ↔ PC 1 / PC 2)

> **주관**: AMR 파트 · Vision 파트 (PC 1 `DOMAIN 3`, PC 2 `DOMAIN 4` 동일 토픽명 사용)

| 방향 | 토픽 / 액션명 | ROS 2 메시지 / 액션 타입 | QoS / 주기 | 생산자 → 소비자 |
| :--- | :--- | :--- | :--- | :--- |
| AMR → PC | `/scan` | `sensor_msgs/msg/LaserScan` | `BEST_EFFORT`, 10~20 Hz | TB4 LiDAR → AMCL/Nav2 |
| AMR → PC | `/odom` | `nav_msgs/msg/Odometry` | `BEST_EFFORT`, 20 Hz | Create3 → AMCL/Nav2 |
| AMR → PC | `/battery_state` | `sensor_msgs/msg/BatteryState` | `BEST_EFFORT`, 1~5 Hz | Create3 → 저전압 감시 |
| AMR → PC | `/dock_status` | `irobot_create_msgs/msg/DockStatus` | `BEST_EFFORT`, 1~5 Hz | Create3 → `PRECHECK` 도킹 판별 |
| AMR → PC | `/oakd/rgb/image_raw/compressed` | `sensor_msgs/msg/CompressedImage` | `BEST_EFFORT`, 10~15 Hz (640×480) | OAK-D → Vision · 스냅샷 · MJPEG |
| AMR → PC | `/oakd/stereo/image_raw` *(선택)*<br>`/oakd/camera_info` *(선택)* | `sensor_msgs/msg/Image`<br>`sensor_msgs/msg/CameraInfo` | `BEST_EFFORT`, 10~15 Hz | OAK-D → Vision Depth 거리/TTC 보정 |
| PC 내부 | `/initialpose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | 초기 1회 (`PRECHECK`) | AMR 브릿지 → AMCL 초기 정렬 |
| PC 내부 | `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | `≤ 0.2s` 주기 | AMCL → PC 3 브릿지 |
| PC 1 내부 *(Vision)* | `/robot1/vision/metric_tracks` | 커스텀/Track 메시지 *(팀 합의)* | 실시간 (10~15 Hz) | `RT-DETRv2-S` + `ByteTrack` + TF2 → 사고·인원 판정 |
| PC 1 내부 *(Vision)* | `/robot1/vision/road_observation` | 커스텀/ROI 메시지 *(팀 합의)* | 실시간 | `road_observation_node` (승인 의미지도·차로/갓길 ROI) → 사고 판정 |
| PC 1 내부 *(Vision → AMR)* | `/robot1/vision/evac_assessment` | `std_msgs/msg/String` *(JSON: 3.1 `person_count` 형식)* | 실시간 *(촬영 시각 기준 지연 `≤ 0.5s`)* | PC 1 Vision(인원·안전 경로 판정) → `evac_evade_node` *(※ `timestamp`는 영상 촬영 시각 + 시간대 오프셋 포함 ISO-8601 필수)* |
| PC 2 내부 *(Vision)* | `/robot2/vision/metric_tracks`<br>`/robot2/vision/risk_event` | 커스텀/Track·Risk 메시지 *(팀 합의)* | 실시간 (10~15 Hz) | `RT-DETRv2-S` + `ByteTrack R2` → `rear_risk_node` (TTC/TTE) → PC 2 브릿지 |
| PC → AMR | `/navigate_to_pose` *(Action)* | `nav2_msgs/action/NavigateToPose` | 이벤트 (`≤ 20.0s` 배치) | Nav2 클라이언트 → `bt_navigator` |
| PC → AMR | `/dock` *(Action)* | `irobot_create_msgs/action/Dock` | 이벤트 (완료율 `≥ 90%`) | AMR 브릿지 → Create3 |
| PC → AMR | `/undock` *(Action)* | `irobot_create_msgs/action/Undock` | 이벤트 (`PRECHECK`) | AMR 브릿지 → Create3 |
| PC → AMR | `/cmd_vel` | `geometry_msgs/msg/Twist` | 즉시 (`≤ 1.0s`) | Fail-Safe → Create3 (`0.0` 정지) |
| PC → AMR | `/cmd_audio`<br>*(1단계 제외·선택: `/hmi/display/message`, `/hmi/led`)* | `irobot_create_msgs/msg/AudioNoteVector` | 이벤트 (`≤ 3.0s` 간격) | 경고/안내 노드 → `create3` 부저 (`WARN` R1 유도 알림음·R2 주의 비프 / `EVAC` 긴급 사이렌 패턴; 부저 장애 시 PC 3 관제 UI 알림 대체) |

---

## 3. 경계 B — 중앙통제 연동 인터페이스 (PC 1·PC 2 ↔ PC 3 ↔ 관제 UI)

> **주관**: 시스템 모니터링 파트(PC 3 서버 · UI) ↔ AMR/Vision 브릿지(클라이언트)

### 3.1 로봇 ↔ PC 3 WebSocket (`ws://<PC3_IP>:8000/ws/robot/{robot_id}`)

#### ① PC 1·2 → PC 3 (상태 · 감지 · 완료 보고)

* **`telemetry` (0.2s 주기 Heartbeat 겸용)**
```json
{
  "type": "telemetry",
  "robot_id": "R1",
  "timestamp": "2026-12-30T11:30:00.200+09:00",
  "map_version": "v1.0",
  "state": "PATROL",
  "map_position": { "x": 3.42, "y": 0.85, "yaw": 0.02 },
  "localization_ok": true,
  "is_docked": false,
  "battery_pct": 84.5,
  "sensor_ok": true,
  "warning_status": "OFF",
  "latency_ms": 42
}
```

* **`incident_detected` (사고 감지 확정 시 — PC 1 또는 PC 2 → PC 3)**
```json
{
  "type": "incident_detected",
  "robot_id": "R1",
  "timestamp": "2026-12-30T11:31:10.150+09:00",
  "segment_id": "POC-SEG-01",
  "event_type": "ACCIDENT",
  "map_position": { "x": 5.10, "y": 1.20, "yaw": 0.0 },
  "confidence": 0.93,
  "decision_reason": "vehicle_contact_and_lane_blocked"
}
```

* **`mission_ack` (배치·회피·복귀·도킹 완료/실패 보고 — PC 1·2 → PC 3)**
```json
{
  "type": "mission_ack",
  "event_id": "EVT-20261230-001",
  "robot_id": "R2",
  "mission": "DISPATCH_EMERGENCY",
  "status": "ARRIVED",
  "timestamp": "2026-12-30T11:31:24.800+09:00",
  "detail": "rear_guard_2.00m_positioned"
}
```
> *`mission` ∈ `DISPATCH_EMERGENCY`, `EVADE`, `RETURN_DOCK`, `SAFE_HOLD` / `status` ∈ `ACCEPTED`, `ARRIVED`, `FAILED`*

* **`RETURN_DOCK` 복귀·도킹 운영 규칙 및 `FAILED` `detail` 표준 코드**
  * **시간 제한 및 재시도**: 종료 승인(`return_dock`) 수신 시 사건 번호·충전독 좌표·현재 위치 검증 후 `ACCEPTED` 송신 → Nav2 미연결·초기화 거절 시 **최대 5초(`nav_wait_sec=5`, 0.5초 주기 재요청)** 대기 → 승인 시점부터 도킹 완료까지 **전체 2분(`return_timeout_sec=120`, 재시도 1회 `max_retries=1` 포함)** 제한.
  * **실패 처리 원칙**: 재시도 실패 또는 2분 초과 시 그 자리에 정지하고 `mission_ack(mission="RETURN_DOCK", status="FAILED", detail=...)`를 송신합니다. **복귀·도킹 실패는 `SAFE_HOLD`로 잠그지 않으며**, 로봇이 스스로 재출발하거나 순찰을 재개하지 않습니다. 관제가 원인을 확인한 뒤 `return_dock`을 재승인하면 즉시 재출발하며 2분 제한을 새로 산정합니다.
  * **`return_timeout` 예시**:
    ```json
    { "type": "mission_ack", "event_id": "EVT-20261230-001", "robot_id": "R1", "mission": "RETURN_DOCK", "status": "FAILED", "detail": "return_timeout", "timestamp": "2026-12-30T11:37:00.000+09:00" }
    ```
  * **`RETURN_DOCK` 실패 `detail` 코드 목록**:
    | `detail` | 의미 | 관제 대응 |
    | :--- | :--- | :--- |
    | `return_timeout` | 승인 후 전체 2분 내 도킹 미완료 | 위치·영상으로 원인 확인 후 `return_dock` 재승인 |
    | `nav_unavailable` | Nav2가 5초 내 준비되지 않아 출발 불가 | Nav2 상태 확인 후 `return_dock` 재승인 |
    | `return_blocked` | Nav2가 주행 불가로 2회(최초+재시도 1회) 판단 | 장애물 제거 후 `return_dock` 재승인 |
    | `dock_failed` | 충전독 앞 도착 후 도킹 실패 | 충전독·로봇 위치 확인 후 재승인 |
    | `event_mismatch` | 승인된 `event_id` 불일치 | 사건 번호 확인 |
    | `localization_unknown` | 로봇 위치 추정 불가(`AMCL UNKNOWN`) | 초기 위치(`/initialpose`) 재설정 |
    | `dock_pose_unset` | 설정 파일에 충전독 앞 좌표 미입력 | `r1/r2_return_dock.yaml` 좌표 설정 |
    | `safe_hold` | 복귀 중 관제 정지(`safe_hold`) 수신 | 복구 승인(`recover_safe_hold`) 후 종료 재승인 |
    | `new_emergency` | 복귀 중 신규 사고 발생 | 신규 사고 대응 전환 |

* **`evade_signal` (R2 비정상 접근 감지 시 — PC 2 → PC 3, `≤ 0.5s` 최우선)**
```json
{
  "type": "evade_signal",
  "event_id": "EVT-20261230-001",
  "robot_id": "R2",
  "timestamp": "2026-12-30T11:31:45.050+09:00",
  "ttc_sec": 2.4,
  "tte_sec": 4.8,
  "approach_speed_mps": 1.35,
  "confidence": 0.91
}
```

* **`person_count` (R1 인원 확인 결과 — PC 1 → PC 3, `WARN` 배치 완료 즉시 1차 보고 및 `evade_command` 수신 후 `≤ 1.5s` 재확인 갱신)**
```json
{
  "type": "person_count",
  "event_id": "EVT-20261230-001",
  "robot_id": "R1",
  "timestamp": "2026-12-30T11:31:46.100+09:00",
  "person_count": 2,
  "is_unknown": false,
  "evac_path_safe": true,
  "evac_guidance_issued": true,
  "confidence": 0.92
}
```
> *인원 확인 불가 또는 지연 `> 0.5s` 시: `"person_count": null, "is_unknown": true, "evac_path_safe": false`로 전송하여 위험 방향 안내를 차단합니다.*

#### ② PC 3 → PC 1·2 (중앙 명령)

* **`start_patrol` (관제 UI `[순찰 시작]` 클릭 시 — `PRECHECK` 통과한 `IDLE` 로봇 출동 지시)**
```json
{
  "type": "start_patrol",
  "target_robot": "ALL",
  "operator_id": "op_01",
  "timestamp": "2026-12-30T11:30:05.000+09:00"
}
```

* **`dispatch_emergency` (사고 확정 후 R1 전방 / R2 후방 `2.00±0.10m` 배치 지시)**
```json
{
  "type": "dispatch_emergency",
  "event_id": "EVT-20261230-001",
  "target_robot": "R2",
  "role": "REAR_GUARD",
  "target_pose": { "x": 3.10, "y": 1.20, "yaw": 0.0 },
  "enable_warning": true
}
```

* **`evade_command` (PC 3 → PC 1 즉시 중계 `≤ 0.5s`, 로깅보다 우선 포워딩 — 긴급 사이렌 격상·잔여 인원 재확인·자체 회피 트리거)**
```json
{
  "type": "evade_command",
  "event_id": "EVT-20261230-001",
  "timestamp": "2026-12-30T11:31:45.120+09:00",
  "ttc_sec": 2.4,
  "action": "VERIFY_PERSON_AND_EVADE"
}
```

* **`safe_hold` / `recover_safe_hold` / `return_dock`**
```json
{ "type": "safe_hold", "reason": "OPERATOR_MANUAL_STOP", "timestamp": "2026-12-30T11:32:00.000+09:00" }
{ "type": "recover_safe_hold", "next_state": "PRECHECK", "operator_id": "op_01", "timestamp": "2026-12-30T11:33:00.000+09:00" }
{ "type": "return_dock", "event_id": "EVT-20261230-001", "operator_id": "op_01", "timestamp": "2026-12-30T11:35:00.000+09:00" }
```
> *`RETURN_DOCK` 실패(`FAILED`) 이후 관제가 `return_dock`을 재발행하면 로봇은 즉시 재출발하며 전체 2분 타이머를 새로 시작합니다.*

---

### 3.2 관제 UI 실시간 Push WebSocket (`ws://<PC3_IP>:8000/ws/dashboard`)

PC 3 서버가 관제 브라우저 UI로 실시간 상태를 푸시합니다.

* **푸시 메시지 타입**:
  * `robot_state_update`: R1·R2 최신 `map_position`, `state`, `battery_pct`, `latency_ms`, `warning_status` *(및 `RETURN_DOCK` `FAILED` 수신 시 로봇별 실패 사유 `detail` 포함 표시)*
  * `alert_snapshot` (`≤ 3.0s`): 사고·회피·포트홀·음주/졸음 의심 스냅샷 URL + 메타데이터 실시간 알림 카드
  * `fsm_transition`: 전체 시스템 상태 변화 및 `event_id` 갱신 알림

---

### 3.3 REST & HTTP 스트리밍

| 엔드포인트 | 방향 | 요청 / 응답 요약 | 지연 기준 |
| :--- | :--- | :--- | :---: |
| `POST /api/auth/login`<br>`POST /api/auth/logout` | UI → PC 3 | 담당자 로그인(`{username, password}` → 세션/Bearer 토큰 + `operator_id`) 및 로그아웃(세션 만료 · 감사 로그) — 미인증 요청 `401/403` 차단 | 즉시 |
| `POST /api/events/snapshot` | PC 1·2 → PC 3 | `multipart/form-data`: `image`(JPEG) + `metadata`(JSON: `event_id`, `robot_id`, `event_type`, `map_position`, `confidence`, `decision_reason`) *(※ `SUSPECTED_DUI` 시 `decision_reason`에 졸음·부주의·고장 가능성 병기 필수, 음주 확정 금지)* | DB `≤ 1.0s`<br>UI `≤ 3.0s` |
| `POST /api/operator/{action}` | UI / CLI → PC 3 | `{action}` ∈ `start-patrol` *(순찰 시작)*, `manual-emergency` *(Fallback)*, `evacuation-confirm`, `handover`, `close`, `safe-hold`, `recover`, `map-candidate-approve` / Body: `event_id`, `operator_id`, `note` | 즉시 |
| `GET /api/events`<br>`GET /api/events/{event_id}`<br>`GET /api/snapshots/{id}` | UI → PC 3 | `events_with_evidence` VIEW 기반 목록 조회, 상세(`event_history` 타임라인 · `event_snapshots` 목록) 및 증빙 JPEG(`image/jpeg`) 조회 | 조회용 |
| `GET /api/downtime` | UI → PC 3 | 충전·통신 단절·`SAFE_HOLD` 감시 공백 이력(`downtime_logs`) 조회 | 조회용 |
| `GET /stream/{robot_id}` | PC 1·2 → PC 3 → UI | `multipart/x-mixed-replace` MJPEG 실시간 영상 (PC 3 프록시, 1대 선택 `[R1 / R2]`, 10fps 제한) | 실시간 |
| `POST /mock-119/dispatch` *(2단계)* | PC 3 → 모의 119 | 사고 확정 선호출 (`event_id`, `segment_id`, `map_position`, `event_type`) | 중복 0건 |
| `PATCH /mock-119/dispatch/{event_id}` *(2단계)* | PC 3 → 모의 119 | R1 인원 확인 후 추가 전달 (`person_count`, `is_unknown`, `evidence_ref`) | 재시도·알림 |
| `GET /api/mock-119/logs` *(2단계)*<br>`GET /api/road-defects` *(2단계)* | UI → PC 3 | 모의 119 호출 이력 및 포트홀/차선 지도 변경 후보 조회 | 조회용 |

---

## 4. 파트별 작성 범위 및 통합 검수 체크리스트

각 파트는 [amr_lifecycle_architecture.drawio](diagrams/amr_lifecycle_architecture.drawio)를 기준으로 본인 파트 영역의 상세 구현을 진행합니다.

| 파트 | 고정 입력 (계약) | 고정 출력 (계약) |
| :--- | :--- | :--- |
| **AMR** | `/scan`, `/odom`, `/battery_state`, `/dock_status`, WS `start_patrol` / `dispatch_emergency` / `evade_command` / `return_dock` / `safe_hold` / `recover_safe_hold` | `/initialpose`, `/amcl_pose`, `/navigate_to_pose`, `/dock`, `/undock`, `/cmd_vel`, `/cmd_audio`, WS `telemetry` / `mission_ack` |
| **Vision** | `/oakd/rgb/image_raw/compressed`, *(선택)* `/oakd/stereo/image_raw`, WS `evade_command` | WS `incident_detected` / `evade_signal` / `person_count`, REST `POST /api/events/snapshot`, MJPEG `GET /stream/{robot_id}` |
| **시스템 모니터링** | WS `telemetry` / `incident_detected` / `mission_ack` / `evade_signal` / `person_count`, REST snapshot, UI 수동 승인 | WS `start_patrol` / `dispatch_emergency` / `evade_command` / `return_dock` / `safe_hold` / `recover_safe_hold`, UI Push `/ws/dashboard`, 조회 `GET` API, DB 저장, 모의 119 |

### PM 통합 검수 체크리스트 (합칠 때 확인)
- [ ] 모든 파트가 1.2의 **공통 FSM 상태 문자열**을 동일하게 사용하는가?
- [ ] 파트별 L2 플로우의 시작/끝 토픽·WS·REST 이름이 본 계약서(2~3장)와 **100% 일치**하는가?
- [ ] `evade_signal → evade_command` 경로가 DB 로깅을 기다리지 않고 **선(先)중계(`≤ 0.5s`)**로 설계되었는가?
- [ ] `SAFE_HOLD` 진입 시 `/cmd_vel = 0.0` 정지, `downtime_logs` 기록, `recover_safe_hold` 복구 경로가 모두 연결되었는가?
- [ ] `manual-emergency` 수동 비상 트리거(Fallback)와 2단계 점선(`opt`) 구분이 반영되었는가?
