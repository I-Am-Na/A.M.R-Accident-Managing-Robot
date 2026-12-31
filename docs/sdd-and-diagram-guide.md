# A.M.R 시스템 설계 문서(SDD) 및 하드웨어 기준 다이어그램 작성 가이드

> **기준 문서**: [BRD V2.5](a-m-r-비즈니스-요구사항-정의서-brd-v2-5.md) · [SRD V2.5](a-m-r-시스템-요구사항-정의서-srd-v2-5.md) · [인터페이스 계약서 V1.1](interface-contract-v1.md)  
> **작성 목적**: 도슨트 로봇 SDD 예시 및 표준 SDD(1~11장) 형식에 맞춰, **하드웨어 실행 위치 기준의 상세 아키텍처 다이어그램(노드·토픽·조건 분기 포함)**과 **파트별 설계 산출물(Nav2 로직, Vision 파이프라인, DB 스키마, UI 목업)**을 각 파트가 작성하고 PM이 하나로 통합하기 위한 실전 가이드입니다.

---

## 1. SDD 표준 목차 및 파트별 작성 분담

전체 SDD는 아래 11장 구조로 통합하며, 각 파트는 담당 영역을 작성해 PM에게 제출합니다.

| 장 | 섹션명 | 주 작성자 | 핵심 포함 내용 |
| :---: | :--- | :---: | :--- |
| **1** | 개요 | **PM** | 프로젝트 목적, 2대 1조 협업 콘셉트, 1·2단계 범위 요약 |
| **2** | **시스템 아키텍처** | **PM + 전 파트** | **2.1 고레벨 아키텍처 다이어그램 (하드웨어 5분할 기준 통합도)** |
| **3** | 구성 요소 설계 | **PM + 전 파트** | 3.1 하드웨어 구성(TB4×2, PC×3, 충전독) / 3.2 소프트웨어 스택(ROS 2, Nav2, Vision, FastAPI, DB) |
| **4** | **데이터 흐름 설계** | **전 파트** | 수집 → **노드(`.py`)별 처리·분기 로직** → **DB 스키마(저장)** → 경고/알림 흐름 |
| **5** | **상세 설계** | **AMR / Vision / 모니터링** | **5.1 AMR Nav2·주행·회피**, **5.2 Vision 인지·Fallback**, **5.3 관제 서버·UI 목업·모의 119** |
| **6** | 보안 및 격리 설계 | **PM + 모니터링** | ROS 2 도메인 격리(`DOMAIN 3/4`), `.env` 관리, 실제 119·외부망 송신 차단(0건) |
| **7** | 성능 요구사항 | **PM + 전 파트** | 지연 기준(`≤0.2s` 공유, `≤0.5s` 회피, `≤1.5s` 인원, `≤1.0s` 정지·DB, `≤3.0s` UI) 및 실측치 |
| **8** | **오류 처리 및 복구** | **AMR + 모니터링** | 통신 단절(`>0.5s`), 위치 `UNKNOWN`, 저전압, 센서/음성 장애 시 **`SAFE_HOLD`** 및 복구 절차 |
| **9** | 테스트 및 검증 | **전 파트** | 단위 테스트(노드별), 통합 테스트(S-01~S-11), 통신 테스트(DDS·WS·REST) |
| **10** | 배포 및 유지보수 계획 | **PM** | PC 1·2·3 실행 순서(`launch`/서버 기동), 공통 `map` 버전 배포 절차 |
| **11** | 부록 | **PM** | 라이브러리/종속성 목록, 용어 사전, 참고 문헌 |

---

## 2. 하드웨어 기준 다이어그램 작성 규칙 (draw.io 기준)

도슨트 로봇 예시(2.1 고레벨 아키텍처)와 동일하게 **실행되는 하드웨어 박스** 안에 **실제 실행 파일/노드와 분기 로직**을 그립니다.

### 2.1 최상위 하드웨어 5분할 레이아웃 (고정)

```text
[ AMR 1 (R1) ]  ──(ROS 2 DDS · DOMAIN 3)──  [ PC 1 (R1 전담) ]  ──(WS/REST/MJPEG)──  [ PC 3 (중앙통제·관제·DB) ]  ──(WS/REST/MJPEG)──  [ PC 2 (R2 전담) ]  ──(ROS 2 DDS · DOMAIN 4)──  [ AMR 2 (R2) ]
```

* **AMR 1 / AMR 2 박스**: 로봇 온보드(Raspberry Pi 4B + Create3 + LiDAR + OAK-D)가 직접 발행/구독하는 **실제 ROS 2 토픽·액션 박스**만 배치
* **PC 1 / PC 2 박스**: `ros2 launch` 외곽 프레임 안에 **노드(`.py` 또는 Nav2 노드)별 컨테이너 박스**를 넣고, 그 안에 내부 처리 단계와 **조건 분기(마름모 ◇)**를 배치
* **PC 3 박스**: ROS 2 미연결 구역. `FastAPI / WebSocket Server`, `FSM 오케스트레이터`, `DB(SQLite/PostgreSQL)`, `관제 UI`, `모의 119 서버(점선)` 배치

### 2.2 도형 · 선 표기 규칙 (통일 필수)

| 요소 | 도형 / 스타일 | 표기 예시 |
| :--- | :--- | :--- |
| **하드웨어 호스트** | 최외곽 스윔레인 박스 | `AMR 1 (R1 · DOMAIN 3)`, `PC 1 (:11811)`, `PC 3 (FastAPI)` |
| **Launch / 프로세스 그룹** | 내부 큰 프레임 | `ros2 launch amr_r1 r1_bringup.launch.py` |
| **개별 노드 / 스크립트** | 접이식 컨테이너 박스 | `patrol_navigator.py`, `accident_detector.py`, `orchestrator.py` |
| **조건 분기 (필수)** | **마름모 (◇)** + `Yes / No` | `is_docked?`, `정상 정체?`, `TTC ≤ 3.0s?`, `evac_path_safe?` |
| **데이터 / 토픽 / API** | 직사각형 또는 화살표 라벨 | `/scan`, `/amcl_pose`, `/navigate_to_pose`, `WS evade_signal` |
| **1단계 vs 2단계 구분** | 1단계 **실선**, 2단계/검토중 **점선** | `POST /mock-119/dispatch` (점선), `2단계 택1 추론` (점선) |

---

## 3. 전체 라이프사이클 & 필수 분기(◇) 로직 기준

다이어그램에 아래 **핵심 분기(마름모)**가 누락되지 않도록 각 파트가 본인 구간에 반드시 반영합니다.

| 단계 (FSM State) | 담당 파트 | 필수 분기 조건 (◇) | `Yes` 분기 동작 | `No` 분기 동작 |
| :--- | :---: | :--- | :--- | :--- |
| **01. `PRECHECK`** | AMR | `battery ≥ 기준?` / `관제 [순찰 시작]?` / `localization_ok?` | `IDLE` 대기 → 관제 `start_patrol` 수신 시 `/undock` · 초기 정렬(≤0.15m) → `PATROL` | 출동 보류(충전 유지) 또는 `SAFE_HOLD` (관제 알림) |
| **02. `PATROL / IDLE`** | AMR · Vision | `차량 간 접촉 의심·비정상 배치/방향 또는 차로 차단?` | `ASSESS` 진입 | 순찰/IDLE 감시 지속 *(2단계 택1 병행)* |
| **03. `ASSESS`** | Vision · PC 3 | `정상 정체(정렬·비접촉)인가?` | 오탐 차단 → `PATROL / IDLE` 복귀 | `(접촉 의심 OR 배치·방향 이상) AND 차로 차단` 연속 프레임 확정(≤2.0s) → `EMERGENCY` (`event_id` 발급, 2단계 평시 추론 중단) |
| **04. `EMERGENCY`** | PC 3 · AMR | `R1 전방 / R2 후방(2.00±0.10m) 배치 완료?` | `WARN` 진입 *(2단계: 모의 119 선호출)* | Nav2 재계획 (≤20s 초과/막힘 시 `SAFE_HOLD`) |
| **05. `WARN`** | Vision(PC1·2) · AMR · PC 3 | `배치 즉시 R1 인원확인·부저 대피유도 수행 중, 접근 차량 TTC ≤ 3.0s 또는 TTE ≤ 5.5s?` | **R2→PC3→R1 `evade_signal` 선중계(≤0.5s)** → `EVAC` | R2 후방 부저 주의 비프음 & R1 부저 유도 알림음 기반 기본 대피 유도 유지 |
| **06. `EVAC`** | Vision(PC1) · AMR | `긴급 사이렌 격상 후 잔여 인원 재확인(≤1.5s) & evac_path_safe?` | **긴급 사이렌 패턴(`/cmd_audio`)** + 긴급 대피 경보 + R1 자체 안전 회피 | `UNKNOWN` 보고 · 위험 방향 안내 차단 · 안전 정지 |
| **07. `HANDOVER`** | 모니터링(PC 3) | `관제 담당자 수동 대피 확인 & 종료 승인?` | `WS return_dock` 발행(≤5.0s) → `RETURN/DOCK` | 후방 경고 유지(≤3s 간격), 자동 철수 금지 |
| **08. `RETURN / DOCK`** | AMR | `복귀 경로 안전 & /dock 성공?` | `PATROL / IDLE` 전환 *(2단계 ≤5.0s 재개)* | 재시도 또는 관제 개입 요청 |
| **전 구간 예외** | 전 파트 | `통신 >0.5s / UNKNOWN / 저전압 / 수동 정지?` | **`SAFE_HOLD`** (`/cmd_vel=0.0` ≤1.0s, 대체 경고, `downtime_logs`) | 현재 상태 유지 |

---

## 4. 파트별 상세 작성 가이드

### 4.1 AMR 파트 — Nav2 핵심 노드 및 동작 로직 작성 가이드

AMR 파트는 **"Nav2가 알아서 간다"**가 아니라, **실제 사용하는 Nav2 내부 노드와 커스텀 제어 노드(`.py`) 간의 연결**을 하드웨어 기준(AMR ↔ PC 1/2)으로 명시해야 합니다.

#### ① 반드시 표기할 Nav2 구성 노드 (9개 개별 노드 · PC 1 · PC 2 공통) & TurtleBot4 주요 4노드
| Nav2 노드명 | 입력 (Subscribe / Input) | 출력 (Publish / Action) | A.M.R에서의 역할 |
| :--- | :--- | :--- | :--- |
| **`lifecycle_manager`** | 노드 상태 | Nav2 노드 활성화/비활성화 | 기동 시 Nav2 스택 일괄 관리 |
| **`map_server`** | `map.pgm`, `map.yaml` | `/map` (`OccupancyGrid`) | 검수 승인된 공통 정적 점유 지도 제공 |
| **`amcl`** | `/scan`, `/odom`, `/map`, `/initialpose` | `/amcl_pose`, TF(`map→odom`) | GPS 없는 LiDAR 기반 위치 추정 (오차 ≤0.15m, 공분산 초과 시 `UNKNOWN`) |
| **`bt_navigator`** | `/navigate_to_pose` *(Action Goal)* | Planner/Controller/Behavior 호출 | 순찰·배치·회피·복귀 Goal을 Behavior Tree로 실행 |
| **`planner_server`** | `/map`, Global Costmap(금지구역 포함) | `nav_msgs/Path` | 사고차·금지구역을 피하고 이격 `≥0.30m` 유지하는 전역 경로 생성 |
| **`controller_server`** | Global Path, Local Costmap(`/scan`) | `/cmd_vel_nav` (`Twist`) | 실시간 장애물 회피 및 경로 추종 속도 명령 생성 |
| **`behavior_server`** | Recovery 요청 | `/cmd_vel_nav` (spin/wait) | 경로 막힘 시 제한적 복구 *(금지구역 침입 금지)* |
| **`velocity_smoother`** | `/cmd_vel_nav` | `/cmd_vel_smoothed` (`Twist`) | 급가감속 완화 |
| **`collision_monitor`** | `/scan`, `/cmd_vel_smoothed` | 최종 `/cmd_vel` (`Twist`) | 충돌 위험 감지 시 자동 감속·정지 후 `create3`로 출력 |

* **TurtleBot4 온보드 주요 4노드**: **`create3`**(핵심 ①: `/cmd_vel`, `/odom`, `/battery_state`, `/dock_status`, `/dock`·`/undock`, `/cmd_audio` 부저), **`turtlebot4_bringup`**(핵심 ②: `robot_state_publisher` TF; `turtlebot4_node` `/hmi/*` OLED/LED는 1단계 제외·선택), **`rplidar_node`**(`/scan`), **`oakd_camera`**(`/oakd/rgb/image_raw/compressed`)

#### ② AMR 파트가 다이어그램에 그려야 할 커스텀 노드 예시 (`.py`)
* `amr_bridge_node.py`: `/amcl_pose`, `/battery_state`, `/dock_status` 구독 → PC 3 `WS telemetry(0.2s)` 송신 / PC 3 명령(`dispatch_emergency`, `evade_command`, `return_dock`, `safe_hold`) 수신
* `patrol_and_deploy_node.py`: 의미 지도(YAML/JSON) 로드 → 순찰 waypoint 반복 실행 → 비상 시 기존 Goal Cancel 후 R1 전방 / R2 후방(`2.00±0.10m`) `/navigate_to_pose` 호출
* `failsafe_monitor_node.py`: Heartbeat `>0.5s`, AMCL 공분산 초과(`UNKNOWN`), 저전압 감지 시 즉시 Nav2 Cancel + `/cmd_vel = 0.0` 발행(≤1.0s) + Create3 부저(`/cmd_audio`) 및 PC 3 관제 UI 긴급 알림 연동 *(로봇 OLED/LED 1단계 제외)*

---

### 4.2 Vision 파트 — 노드별 파이프라인 및 Fallback 작성 가이드

* **PC 1 (R1 GPU · `DOMAIN 3`)**과 **PC 2 (R2 경량 · `DOMAIN 4`)**를 명확히 분리해 작성합니다.
* **필수 표기 항목**:
  * 입력 토픽: `/oakd/rgb/image_raw/compressed` (640×480, 10~15fps) — 필요 시 `/oakd/stereo/image_raw` 사용 여부 명시
  * 노드 예시: `accident_detector_node.py` (`RT-DETRv2-S` + `ByteTrack` ID 유지 기반 `(접촉 의심 OR 배치·방향 이상) AND 차로 차단` 연속 프레임 판정, 정체 구분), `rear_approach_tracker_node.py` (PC 2, TTC ≤3.0s / TTE ≤5.5s), `person_counter_node.py` (PC 1, 0~5명/`UNKNOWN`, `WARN` 1차 보고 + `EVAC` ≤1.5s 재확인), `stage2_perception_node.py` (2단계 택1, 점선)
  * **필수 분기(◇)**: `AI 추론 지연 ≤ 0.5s & 조명 정상?` (No → OpenCV Fallback 또는 `UNKNOWN`), `EMERGENCY 수신?` (Yes → 2단계 추론 즉시 중단 ≤2.0s)
  * 출력 경계: `WS incident_detected`, `WS evade_signal`, `WS person_count`, `REST POST /api/events/snapshot`

---

### 4.3 시스템 모니터링 파트 — DB 스키마 & 관제 UI 목업 작성 가이드

#### ① DB 스키마 (ERD / 테이블 명세 — PC 3 · SQLite `STRICT` · `WAL` · FK 활성)
SDD 4장(데이터 저장)에 아래 1단계 5테이블+1VIEW 및 2단계 2테이블의 **컬럼명, 데이터 타입, PK/FK, NOT NULL 여부**를 확정해 작성합니다.

| 테이블 / 뷰명 | 구분 | 핵심 컬럼 (확정 스키마 기준) |
| :--- | :---: | :--- |
| **`operators`** | 1단계 필수 | `operator_id` (PK), `username` (UNIQUE), `password_hash`, `role`, `last_login_at`, `session_token` |
| **`events`** | 1단계 필수 | `event_id` (PK), `segment_id` (`'POC-SEG-01'`), `map_version`, `robot_id`, `event_type`, `timestamp`, `map_x`, `map_y`, `map_yaw`, `confidence`, `decision_reason`, `risk_state`, `warning_status`, `person_count` (`NULL=UNKNOWN`), `evacuation_status`, `operator_id` (FK), `approval_time`, `resolution` |
| **`event_history`** | 1단계 필수 | `history_id` (PK), `event_id` (FK→`events`, `1:0..N`), `entry_type`, `timestamp`, `received_at`, `robot_id`, `operator_id`, `payload_json` |
| **`event_snapshots`** | 1단계 필수 | `snapshot_id` (PK), `(event_id, history_id)` (복합 FK→`event_history`, `1:0..1`), `robot_id`, `map_x`, `map_y`, `map_yaw`, `confidence`, `decision_reason`, `evidence_ref` (UNIQUE), `jpeg` (`BLOB`) |
| **`downtime_logs`** | 1단계 필수 | `log_id` (PK), `robot_id`, `event_id` (선택 FK→`events`), `reason`, `start_time`, `end_time` |
| **`events_with_evidence`** | 1단계 VIEW | `events` 전체 + 동일 `event_id` 최신 `snapshot_id`의 대표 `evidence_ref` |
| **`mock_119_logs`** | 2단계(점선) | `call_id` (PK), `event_id` (FK→`events`), `call_stage`, `report_status`, `report_payload`, `call_timestamp`, `retry_count`, `mock_receipt` |
| **`road_defects`** | 2단계(점선) | `defect_id` (PK), `event_id` (FK→`events`), `defect_type`, `map_position`, `evidence_ref`, `review_status`, `operator_id` |

#### ② 관제 UI 간단 목업 (Wireframe) 필수 구성 영역
SDD 5장에 간단한 와이어프레임(draw.io / Figma / PPT 스케치 등)을 포함하며, **로그인/로그아웃 인증 바**와 아래 5개 영역이 모두 들어가야 합니다.

```text
+---------------------------------------------------------------------------------------+
| [0. 인증 바]  담당자: op_01  [로그인 / 로그아웃]  (미인증 시 조작 버튼 잠금)          |
| [1. 상단 상태바]  시스템 상태: [EMERGENCY]  |  R1: ● 42ms · 84%  |  R2: ● 38ms · 79%  |
+---------------------------------------------------+-----------------------------------+
| [2. 공통 SLAM 지도 뷰 (map.pgm + 의미 레이어)]     | [3. 실시간 영상 & 스냅샷 알림]    |
|  • R1(전방), R2(후방 2.0m) 실시간 위치·방향       |  • 1대 선택 토글: [ R1 ] [ R2 ]   |
|  • 사고 지점 / 안전지대 / 금지구역 오버레이       |  • 10fps MJPEG 실시간 스트림      |
|  • [2단계] 포트홀·의심차량 마커 표시              |  • 최근 탐지 스냅샷 카드 (≤3.0s)  |
+---------------------------------------------------+-----------------------------------+
| [4. Human-in-the-Loop 수동 통제 패널]                                                 |
|  [▶ 순찰 시작]  [대피 확인]  [인계 기록]  [종료 승인]  [긴급 SAFE_HOLD]  [증빙 사진]  |
+---------------------------------------------------------------------------------------+
| [5. 하단 이력 탭]  [사건 타임라인]  [공백 이력]  [2단계: 모의 119]  [2단계: 지도승인] |
+---------------------------------------------------------------------------------------+
```

---

## 5. 파트별 제출물 및 PM 통합 체크리스트

### 파트별 제출 산출물
* **AMR 파트**: ① AMR/Nav2 하드웨어 기준 다이어그램(`draw.io` 또는 JSON/PNG), ② 사용 Nav2 노드·커스텀 `.py` 노드별 입출력 설명(4장·5.1장), ③ `SAFE_HOLD` 복구 흐름(8장)
* **Vision 파트**: ① PC 1/PC 2 Vision 파이프라인 다이어그램, ② 노드(`.py`)별 모델 스펙·임계치·Fallback 설명(4장·5.2장)
* **시스템 모니터링 파트**: ① PC 3 서버·UI·모의 119 다이어그램, ② 확정 DB ERD/테이블 명세(4장), ③ 관제 UI 목업(5.3장)

### PM 통합 시 최종 검수 기준
- [ ] 모든 파트의 다이어그램이 **5개 하드웨어 경계(`AMR 1 | PC 1 | PC 3 | PC 2 | AMR 2`)**에 맞게 정렬되는가?
- [ ] 토픽명, WebSocket 이벤트명, FSM 상태 문자열이 [인터페이스 계약서 V1.1](interface-contract-v1.md)과 100% 일치하는가?
- [ ] 3장의 **필수 분기(◇)**가 누락 없이 `Yes / No`로 표현되었는가?
- [ ] 1단계 MVP(실선)와 2단계 확장(점선)이 시각적으로 명확히 구분되는가?

---

## 6. 파트별 전용 AI 프롬프트 (복붙용 · 자동 통합 보장)

각 파트는 최종 기준선 파일 [amr_lifecycle_architecture.drawio](diagrams/amr_lifecycle_architecture.drawio)와 [interface-contract-v1.md](interface-contract-v1.md)를 AI에게 함께 첨부한 뒤, 아래 본인 파트 프롬프트를 그대로 입력해 산출물을 생성합니다.

> **공통 원칙**: 프롬프트의 **`[LOCKED]` 경계명(토픽·WS·REST·FSM 상태명)**과 **뼈대 파일의 스윔레인 ID·구역 좌표**를 절대 변경하지 않아야 PM이 복사-붙여넣기만으로 즉시 통합할 수 있습니다.

### 6.1 AMR 파트 전용 프롬프트

```text
너는 ROS 2 Jazzy + TurtleBot4 Standard × 2 + Nav2 전문 로보틱스 아키텍트야.
첨부한 `amr_system_architecture_skeleton.drawio`, `interface-contract-v1.md`, `sdd-and-diagram-guide.md`를 기반으로
[AMR 파트]의 상세 아키텍처 다이어그램(.drawio)과 SDD 본문(4장 노드별 데이터 흐름, 5.1장 Nav2 상세 설계, 8장 SAFE_HOLD)을 작성해줘.

[필수 제약 — 절대 변경 금지 (LOCKED)]
1. 첨부된 `.drawio`의 5개 하드웨어 스윔레인 구조와 ID를 유지하고, 오직 `pc1_amr_zone`(PC 1 상단)과 `pc2_amr_zone`(PC 2 상단) 내부만 채워줘. (Vision 구역과 PC 3 구역은 건드리지 마.)
2. 경계 토픽/액션명: `/scan`, `/odom`, `/battery_state`, `/dock_status`, `/initialpose`, `/amcl_pose`, `/cmd_vel`, `/cmd_audio`, `/navigate_to_pose`, `/dock`, `/undock` 그대로 사용.
3. PC 3 WebSocket 이벤트명: `telemetry`(0.2s), `mission_ack`, `dispatch_emergency`, `evade_command`, `return_dock`, `safe_hold`, `recover_safe_hold` 그대로 사용.
4. FSM 상태 문자열: `PRECHECK`, `PATROL`, `IDLE`, `ASSESS`, `EMERGENCY`, `WARN`, `EVAC`, `HANDOVER`, `RETURN`, `DOCK`, `SAFE_HOLD` 그대로 사용.

[반드시 포함할 내용]
- Nav2 핵심 노드 7개(`map_server`, `amcl`, `bt_navigator`, `planner_server`, `controller_server`, `behavior_server`, `lifecycle_manager`)와 커스텀 노드(`.py`) 연결
- 조건 분기 마름모(◇ + Yes/No): `is_docked?`, `battery ≥ 기준?`, `localization_ok?`, `배치 완료(≤20s)?`, `evac_path_safe?`, `통신 >0.5s 또는 UNKNOWN?`
- R1 전방 감독 · 자체 회피 vs R2 후방 2.00±0.10m 갓길 배치 · 이격 ≥0.30m · 경고 유지(≤3s) 구분
- SAFE_HOLD 시 Nav2 Goal Cancel → `/cmd_vel = 0.0` (≤1.0s) 경로 명시
```

### 6.2 Vision 파트 전용 프롬프트

```text
너는 ROS 2 + Edge/GPU Computer Vision 아키텍트야.
첨부한 `amr_system_architecture_skeleton.drawio`, `interface-contract-v1.md`, `sdd-and-diagram-guide.md`를 기반으로
[Vision 파트]의 상세 아키텍처 다이어그램(.drawio)과 SDD 본문(4장 노드별 데이터 흐름, 5.2장 Vision·Fallback 상세 설계)을 작성해줘.

[필수 제약 — 절대 변경 금지 (LOCKED)]
1. 첨부된 `.drawio`의 5개 하드웨어 스윔레인 구조와 ID를 유지하고, 오직 `pc1_vision_zone`(PC 1 하단)과 `pc2_vision_zone`(PC 2 하단) 내부만 채워줘. (AMR 구역과 PC 3 구역은 건드리지 마.)
2. 카메라 입력 토픽: `/oakd/rgb/image_raw/compressed` (640×480, 10~15fps) 그대로 사용. (Depth 사용 시 `/oakd/stereo/image_raw` 점선/실선 구분)
3. 출력 경계: WS `incident_detected`, `evade_signal`(≤0.5s), `person_count`(0~5/`UNKNOWN`, ≤1.5s), REST `POST /api/events/snapshot`, HTTP `GET /stream/{robot_id}`(10fps MJPEG) 그대로 사용.
4. 1단계 MVP는 실선, 2단계 택1(Option 1 포트홀·차선 / Option 2 인원 트래킹·대피 재평가 / Option 3 졸음·음주 컨텍스트, 낙하물 제외)은 반드시 점선(dashed=1)으로 표시.

[반드시 포함할 내용]
- PC 1(RTX 4070: 사고 판별 + 인원수 확인 + 2단계 택1)과 PC 2(경량: R2 후방 접근 차량 TTC/TTE 추적) 노드(`.py`) 분리
- 조건 분기 마름모(◇ + Yes/No): `정상 정체인가?`(오탐 0), `TTC ≤ 3.0s 또는 TTE ≤ 5.5s?`, `추론 지연 ≤ 0.5s & 조명 정상?`(No → OpenCV Fallback / `UNKNOWN`), `EMERGENCY 수신?`(Yes → 2단계 추론 ≤2.0s 즉시 중단)
- SDD 본문에 사용 모델, 입력 해상도, 목표 FPS/지연, OpenCV Fallback 조건 명시
```

### 6.3 시스템 모니터링 파트 전용 프롬프트

```text
너는 FastAPI + WebSocket + 관제 대시보드 + DB 시스템 아키텍트야.
첨부한 `amr_system_architecture_skeleton.drawio`, `interface-contract-v1.md`, `sdd-and-diagram-guide.md`를 기반으로
[시스템 모니터링 파트]의 상세 아키텍처 다이어그램(.drawio), DB ERD/테이블 명세(4장), 관제 UI 목업 및 서버 상세 설계(5.3장)를 작성해줘.

[필수 제약 — 절대 변경 금지 (LOCKED)]
1. 첨부된 `.drawio`의 5개 하드웨어 스윔레인 구조와 ID를 유지하고, 오직 `lane_pc3` 내부(`pc3_orch_zone`, `pc3_db_zone`, `pc3_ui_zone`)만 채워줘. (PC 3는 ROS 2 미연결 유지.)
2. 인터페이스 명칭 고정:
   - 로봇 WS: `ws://<PC3_IP>:8000/ws/robot/{robot_id}` (`telemetry`, `incident_detected`, `mission_ack`, `evade_signal`, `person_count` / `dispatch_emergency`, `evade_command`, `return_dock`, `safe_hold`, `recover_safe_hold`)
   - UI Push WS: `ws://<PC3_IP>:8000/ws/dashboard` (`robot_state_update`, `alert_snapshot`, `fsm_transition`)
   - REST: `POST /api/events/snapshot`, `POST /api/operator/{action}` (`manual-emergency` 포함), `GET /api/events`, `GET /api/downtime`, `GET /stream/{robot_id}`
   - 2단계(점선): `POST /mock-119/dispatch`, `PATCH /mock-119/dispatch/{event_id}`, `GET /api/mock-119/logs`, `GET /api/road-defects`
3. FSM 상태 문자열: `PRECHECK`, `PATROL`, `IDLE`, `ASSESS`, `EMERGENCY`, `WARN`, `EVAC`, `HANDOVER`, `RETURN`, `DOCK`, `SAFE_HOLD` 그대로 사용.

[반드시 포함할 내용]
- `evade_signal` 수신 시 DB 로깅을 기다리지 않고 R1으로 `evade_command`를 선(先)중계(≤0.5s)하는 비동기 분기
- 조건 분기 마름모(◇ + Yes/No): `Heartbeat > 0.5s?`(Yes → `SAFE_HOLD` + `downtime_logs`), `관제 수동 대피 확인 & 종료 승인?`(Yes → `return_dock`, No → 경고 유지), `[2단계] 모의 119 호출 성공?`(No → 재시도·담당자 알림, 중복 0건, 실제 119 송신 0건)
- 4개 DB 테이블(`events`, `downtime_logs`, `mock_119_logs`, `road_defects`) 컬럼/타입/PK·FK 상세 명세
- 관제 UI 5개 필수 영역(상단 상태바, 공통 지도 뷰, 1대 선택 10fps 영상+스냅샷 알림, 수동 통제 패널, 하단 이력 탭) 와이어프레임 목업
```

