# A.M.R (Accident Managing Robot) 시스템 설계 문서 (SDD)

| 항목 | 내용 |
| :--- | :--- |
| **프로젝트 제목** | A.M.R (Accident Managing Robot) — 2대 1조 무(無)GPS SLAM 기반 고속도로 2차 사고 예방·대응 시스템 |
| **문서 버전** | **V1.0** |
| **작성일** | 2026-12-30 |
| **기준 문서** | [BRD V2.5](a-m-r-비즈니스-요구사항-정의서-brd-v2-5.md) · [SRD V2.5](a-m-r-시스템-요구사항-정의서-srd-v2-5.md) · [인터페이스 계약서 V1.1](interface-contract-v1.md) · [SDD 및 다이어그램 작성 가이드](sdd-and-diagram-guide.md) |
| **첨부 다이어그램** | [`amr_lifecycle_architecture.drawio`](diagrams/amr_lifecycle_architecture.drawio) · [전체 라이프사이클 아키텍처 PNG](images/amr_lifecycle_architecture.png) · [네트워크 통신 구조도 PNG](images/amr_network_architecture.png) |

---

## 1. Project Overview (프로젝트 개요)

### 1.1 Summary of Project Requirement (프로젝트 요구사항 요약)

#### ① 추진 배경 및 핵심 목적
* **치명적인 2차 사고 예방**: 고속도로 2차 사고는 전체 사고의 3.9%에 불과하지만 사망자의 **17.8%**를 차지하며(치사율 약 **5.4배**), 사고 당사자가 도로교통법상 안전삼각대·불꽃신호기 등 **간이 교통 통제 키트**를 직접 설치·통제하는 과정에서 2차 추돌에 무방비로 노출됩니다.
* **안전순찰원 위험 노출 경감**: 고속 주행 차량 옆에서 반복 순찰·현장 통제를 수행하는 안전순찰원의 산재·공상(64건)과 과로 부담을 줄이고, 관제 담당자의 수동 승인(Human-in-the-Loop) 기반 안전 지휘 체계를 구축합니다.
* **2대 1조 협업 운용 콘셉트**: 실내 9일 PoC(`2026-12-28 ~ 2027-01-05`) 환경의 **5~10m 축소 도로**에서 기존 **TurtleBot4 Standard 2대(R1·R2, 추가 구매비 0원)**를 GPS 없이 LiDAR SLAM으로 운용합니다.
  * **R1 (전방 감독)**: 사고 현장 전방 배치 즉시 인원수 확인(`0~5명` / `UNKNOWN`)·안전 경로 확인 시 Create3 부저(`/cmd_audio`) 유도 알림음 출력 및 안전지대 동행 유도 이동 수행(확인 불가·지연 `>0.5초`·경로 위험 시 소리·이동 즉시 정지) → R2 위험 접근 회피 신호 수신 시(`≤0.5초`) 즉시 긴급 사이렌 패턴 격상·`≤1.5초` 내 잔여 인원 재확인(성공 시 이동 유지, 실패 시 정지).
  * **R2 (후방 경계)**: 사고차 후단 `2.00±0.10m` 갓길 배치 → Create3 부저(`/cmd_audio`) 주의 비프음·관제 UI 경고로 사고 당사자의 간이 교통 통제 대체 → 후속 차량 비정상 접근(`TTC ≤ 3.0s` 또는 `TTE ≤ 5.5s`) 시 `≤0.5초` 내 R1 회피 신호 발행 및 긴급 사이렌 패턴 격상.
  * **PC 3 (중앙통제·관제)**: ROS 2 미연결 구역에서 FastAPI/WebSocket 기반 FSM 오케스트레이터, 공통 SLAM 지도·1대 선택 10fps MJPEG 실시간 영상·증빙 스냅샷 관제 UI, SQLite 사건/공백 DB, 2단계 모의 119 서버를 통합 운용.

#### ② 단계별 개발 범위 및 제외 범위 (Scope)
| 단계 | 핵심 개발 범위 |
| :--- | :--- |
| **1단계 · MVP**<br>*(최우선 Gate)* | • **무GPS SLAM & 순찰/IDLE**: 사전 정적 지도(`map.pgm + map.yaml`) 및 분리된 의미 지도 구축, 2대 공통 정렬(`≤0.15m`), 100% 커버리지 순찰(편도 `≤35s`) 및 IDLE 감시<br>• **사고 감지 & 2대 협업 배치**: `RT-DETRv2-S` + `ByteTrack`(ID 유지) 기반 `(차량 간 접촉 의심 OR 비정상 배치·방향) AND 차로 차단` 연속 프레임 판정(속도·3초 정지·급감속 조건 제외, 정상 정체 오탐 0건) → `≤2.0s` 비상 전환, `≤20.0s` 내 R1 전방 / R2 후방(`2.00±0.10m`, 이격 `≥0.30m`) 배치<br>• **후방 경고 & 대피 지원**: R2 부저 주의 비프음 경고 및 `≤0.5s` 회피 신호 선중계, R1 배치 즉시 인원 확인(`≥90%`)·부저 유도 알림음 기반 안전지대 동행 유도 이동 및 위험 접근 시 즉시 긴급 사이렌 패턴 격상·`≤1.5s` 재확인 후 이동 유지(실패 시 정지)<br>• **관제 통제 & Fail-Safe**: 담당자 인증, 사건 ID 기반 스냅샷·감사 로그 DB 저장(`≤1.0s`), 수동 대피 확인·인계·종료 승인 후 복귀·자동 Dock(`≥90%`), 장애 시 `≤1.0s` `SAFE_HOLD` |
| **2단계 · 확장**<br>*(1단계 통과 후)* | • **모의 119 API 자동 호출**: 사고 확정 시 선호출 → R1 인원 확인 후 추가 전달(중복 0건, 실패 재시도/알림, **실제 119 송신 0건**)<br>• **2차 통합 객체 인식 (일정 여유도별 택1)**: ① **Option 1(최우선)** 포트홀·차선 손상 탐지(정밀도·재현율 `≥85%`, 위치 오차 `≤0.30m`, 승인 지도 자동 변경 0회) / ② **Option 2** 인원 트래킹·대피 경로 동적 재평가 / ③ **Option 3** 졸음·음주 운전 컨텍스트 탐지(단속·확정 0건, 낙하물 제외)<br>• **비상 우선순위 선점**: 평시 추론 중 사고 감지 시 `≤2.0s` 비상 선점, 종료 승인 후 `≤5.0s` 평시 재개 |
| **Out-of-Scope** | NEOLIX X3 실제 구매·실도로 진입, 사람 탑승 대피 운송·물리적 차량 차단, 실제 119·경찰·도로공사 외부 송신, GPS 의존 측위, 음주 측정·단속, 자동 대피 완료 확정, 낙하물 탐지 |

---

### 1.2 System Requirement (시스템 요구사항)

#### ① 핵심 기능 요구사항 요약 (`SR-F01 ~ SR-F22`)
| 영역 | 요구사항 ID | 핵심 설계 요구사항 |
| :--- | :---: | :--- |
| **SLAM · 순찰 · IDLE** | `SR-F01 ~ F05` | GPS 없는 LiDAR SLAM 4계층 지도, 2대 공통 정렬(`≤0.15m`), 관제 `[순찰 시작]` 기반 반복 순찰(편도 `≤35s`) 및 IDLE 2차 사고 감시, 위치 `UNKNOWN` 시 `SAFE_HOLD` |
| **사고 감지 · 협업 배치** | `SR-F06 ~ F08` | `RT-DETRv2-S` + `ByteTrack`(ID 유지) 기반 `(차량 간 접촉 의심 OR 비정상 배치·방향) AND 차로 차단` 연속 프레임 판정(속도·3초 정지·급감속 제외, 정상 정체 오탐 0건, `≤2.0s` 전환), `≤20.0s` 내 R1 전방·R2 후방(`2.00±0.10m`, 이격 `≥0.30m`) 배치, `0.2s` 주기 상태 공유 |
| **후방 경고 · 회피 신호** | `SR-F09` | R2 후방 Create3 부저(`/cmd_audio`) 주의 비프음 경고·관제 UI 알림, 접근 차량 추적(정밀도 `≥85%`, 재현율 `≥90%`), `TTC ≤ 3.0s` 또는 `TTE ≤ 5.5s` 감지 시 `≤0.5s` 내 PC 3 경유 R1 회피 신호 선중계 |
| **인원 확인 · 대피 · 복귀** | `SR-F10 ~ F12` | R1 배치 즉시 인원 확인(`0~5명`/`UNKNOWN`, `≥90%`)·안전 경로 확인 시 부저 유도 알림음 기반 기본 대피 유도, 위험 접근 회피 신호 수신 시 `≤1.5s` 재확인·긴급 사이렌 패턴 격상·자체 회피, 지연 `>0.5s` 시 `UNKNOWN` 차단, 종료 승인 전 경고 유지(`≤3.0s` 간격), 수동 승인 후 `≤5.0s` 복귀·자동 Dock(`≥90%`) |
| **2단계 확장 · 선점** | `SR-F13 ~ F20` | 모의 119 2단계 호출(중복 0건, 실제 송신 0건), 2차 통합 객체 인식 택1(스냅샷 UI 알림 `≤3.0s`), 사고 발생 시 `≤2.0s` 비상 선점 및 종료 후 `≤5.0s` 평시 재개 |
| **관제 · 영상 · DB** | `SR-F21 ~ F22` | 담당자 로그인/인증, 동일 `event_id` 기준 상태·경고·증빙 스냅샷·승인 이력 `≤1.0s` DB 저장/조회, 1대 선택 `10fps` MJPEG 영상 스트리밍, 충전·장애 공백 이력(`downtime_logs`) 자동 기록 |

#### ② 비기능 요구사항 (`SR-N01 ~ SR-N06`)
| 항목 | ID | 정량 기준 및 제약 |
| :--- | :---: | :--- |
| **실시간성** | `SR-N01` | 상태 공유 주기 `≤0.2s` (지연 `≤0.5s`), 비상 전환 `≤2.0s`, 회피 선중계 `≤0.5s`, 인원 확인 `≤1.5s`, `SAFE_HOLD` 정지 `≤1.0s`, DB 저장 `≤1.0s`, UI 스냅샷 알림 `≤3.0s` |
| **안전성 (Zero-Tolerance)** | `SR-N02` | 통신(`>0.5s`)·위치(`UNKNOWN`)·센서·저전압·부저 장애 시 `≤1.0s` `SAFE_HOLD` 또는 PC 3 관제 UI 긴급 알림 대체 *(로봇 OLED/LED 1단계 제외)* / 실내 충돌·금지구역 침입·오탐·무승인 종료 **0건** |
| **가용성** | `SR-N03` | 실내 시연 가용성 `≥95%`, 충전·통신 단절·장애 공백 이력(`downtime_logs`) 누락 0건 |
| **보안 · 법적 격리** | `SR-N04` | ROS 2 도메인 격리(`DOMAIN 3 / 4`, PC 3 미연결), 실제 119/경찰 외부 송신 0건, 음주 단속 확정 0건, 미인증 조작 요청 `401/403` 차단 |
| **원가 · 회귀 안전성** | `SR-N05 ~ N06` | 실내 PoC 추가 장비 구매비 **0원**, 2단계 통합 시 1단계 Gate(`SC-01A, SC-02~11`) 100% 회귀 통과 필수 |

#### ③ 하드웨어 및 소프트웨어 스택
| 구분 | 대상 | 사양 및 소프트웨어 스택 |
| :--- | :--- | :--- |
| **로봇 하드웨어** | AMR 1 (`R1` · `robot3` · `192.168.107.103`), AMR 2 (`R2` · `robot11` · `192.168.107.111`) | TurtleBot4 Standard × 2 (Raspberry Pi 4B, iRobot Create3, RPLiDAR, OAK-D Pro/Lite, 자동 충전독 × 2) |
| **연산 서버 (PC 3대)** | PC 1 / PC 2 / PC 3 | • **PC 1**: Intel i7 + NVIDIA RTX 4070 (`ROS_DOMAIN_ID=3`, Discovery Server `:11811`) — R1 Nav2 + GPU Vision<br>• **PC 2**: 서브 PC (`ROS_DOMAIN_ID=4`, Discovery Server `:11812`) — R2 Nav2 + 경량 Vision<br>• **PC 3**: 중앙 관제 PC (**ROS 2 미연결**) — FastAPI/WebSocket(`:8000`) + 관제 Web UI + SQLite DB + 모의 119 |
| **소프트웨어 스택** | ROS 2 / AI / Web / DB | ROS 2 Jazzy, Nav2 (9개 노드), SLAM Toolbox, AMCL, Fast DDS Discovery Server, `chrony`(NTP), PyTorch / `RT-DETRv2-S` + `ByteTrack` + `SegFormer-B0` *(성능 미달 시 차선책: `YOLOv11`)* + `OpenCV` *(전처리·Fallback)*, FastAPI, Uvicorn, WebSocket, SQLite (`STRICT` · `WAL` · FK 활성), React/TypeScript 관제 UI |

---

## 2. System Design Diagram (시스템 설계 다이어그램 · draw.io Attachment)

본 시스템은 멀티로봇 간 TF·네임스페이스 혼선을 원천 차단하기 위해 **하드웨어 5분할 경계(`AMR 1 | PC 1 | PC 3 | PC 2 | AMR 2`)**로 설계되었으며, PC 1·PC 2는 각각 독립된 ROS 2 도메인(`DOMAIN 3`, `DOMAIN 4`)을 사용하고 중앙 서버 PC 3는 ROS 2와 분리되어 WebSocket/REST/MJPEG로만 통신합니다.

* **원본 draw.io 파일**: [`docs/diagrams/amr_lifecycle_architecture.drawio`](diagrams/amr_lifecycle_architecture.drawio)

### 2.1 분산 네트워크 및 통신 구조도

![A.M.R 시스템 통신 구조도](images/amr_network_architecture.png)

### 2.2 하드웨어 5분할 전체 라이프사이클 시스템 아키텍처 (draw.io 렌더링)

> 실선은 **1단계 MVP 필수 경로**, 점선(`dashed`)은 **2단계 확장(모의 119 및 2차 통합 객체 인식 택1)** 경로를 의미합니다. 마름모(`◇`)는 시스템 핵심 조건 분기(`Yes / No`)를 나타냅니다.

![A.M.R 전체 라이프사이클 시스템 아키텍처](images/amr_lifecycle_architecture.png)

### 2.3 하드웨어 5분할 배치 요약
```text
[ AMR 1 (R1 · robot3 · 192.168.107.103) ] ──(ROS 2 DDS · DOMAIN 3)── [ PC 1 (R1 전담 · GPU) ] ──(WS/REST/MJPEG)── [ PC 3 (중앙통제·관제·DB) ] ──(WS/REST/MJPEG)── [ PC 2 (R2 전담 · 경량) ] ──(ROS 2 DDS · DOMAIN 4)── [ AMR 2 (R2 · robot11 · 192.168.107.111) ]
```
* **시간 동기화**: 5개 호스트(AMR 1, AMR 2, PC 1, PC 2, PC 3) 전체에 NTP(`chrony`)를 적용하여 `>0.5s` 통신 타임아웃 판정과 `events` / `event_history` 타임스탬프 정합성을 보장합니다.
* **공통 지도 동기화**: PC 1에서 생성·검수 승인한 `map.pgm + map.yaml` 및 의미 지도(YAML/JSON)를 동일한 `map_version`으로 PC 1·PC 2에 배포하고, PC 3 관제 지도 오버레이에 동일 버전을 반영합니다.

---

## 3. Detail Description (상세 설계)

### 3.1 Function (기능별 상세 설계)

#### 3.1.1 통합 시스템 상태 머신 (FSM) 및 핵심 조건 분기 (`◇`)
모든 파트(AMR, Vision, PC 3 서버, UI, DB)는 아래 **11개 대문자 상태 문자열**을 유일한 표준으로 사용합니다.
`PRECHECK | PATROL | IDLE | ASSESS | EMERGENCY | WARN | EVAC | HANDOVER | RETURN | DOCK | SAFE_HOLD`

| FSM 상태 | 담당 파트 | 핵심 조건 분기 (`◇`) | `Yes` 분기 동작 | `No` 분기 동작 |
| :--- | :---: | :--- | :--- | :--- |
| **`PRECHECK`** | AMR · PC 3 | `battery ≥ 기준?` & `localization_ok?` & `관제 [순찰 시작]?` | `IDLE` 대기 → `WS start_patrol` 수신 시 `/undock` · 초기 정렬(`≤0.15m`) → `PATROL` | 출동 보류(충전 유지, `downtime_logs(CHARGING)`) 또는 `SAFE_HOLD` |
| **`PATROL / IDLE`** | AMR · Vision | `차량 간 접촉 의심·비정상 배치/방향 또는 차로 차단?` | `ASSESS` 진입 | 순찰(편도 `≤35s`) / IDLE 감시 지속 *(2단계 택1 병행)* |
| **`ASSESS`** | Vision · PC 3 | `정상 정체(정렬·비접촉)인가?` | 오탐 차단(0건) → `PATROL / IDLE` 복귀 | `(접촉 의심 OR 배치·방향 이상) AND 차로 차단` 연속 프레임 확정(`≤2.0s`) → `EMERGENCY` (`event_id` 발급, 2단계 평시 추론 중단) |
| **`EMERGENCY`** | PC 3 · AMR | `R1 전방 / R2 후방(2.00±0.10m) 배치 완료(≤20s)?` | `WARN` 진입 *(2단계: 모의 119 선호출)* | Nav2 재계획 (`>20s` 초과·경로 막힘 시 `SAFE_HOLD`) |
| **`WARN`** | Vision(PC1·2) · AMR · PC 3 | `배치 즉시 R1 인원확인·부저 유도·안전지대 동행 이동 수행 중, 접근 차량 TTC ≤ 3.0s 또는 TTE ≤ 5.5s?` | **R2→PC3→R1 `evade_signal` 선중계(`≤0.5s`)** → `EVAC` | R2 후방 부저 주의 비프음 & R1 부저 유도 알림음·안전지대 동행 이동 유지 *(확인 불가·지연 `>0.5s`·경로 위험 시 소리·이동 즉시 정지)* |
| **`EVAC`** | Vision(PC1) · AMR | `즉시 긴급 사이렌 격상 후 ≤1.5s 내(evade 이후 촬영 프레임 기준) 잔여 인원 재확인 & evac_path_safe?` | **긴급 사이렌 패턴(`/cmd_audio`)** + 안전지대 이동 유지 | `UNKNOWN`/`FAILED` 보고 · 위험 방향 안내 차단 · 안전 정지 |
| **`HANDOVER`** | 모니터링(PC 3) | `관제 담당자 수동 대피 확인 & 종료 승인?` | `WS return_dock` 발행(`≤5.0s`) → `RETURN / DOCK` | 후방 경고 유지(`≤3.0s` 간격), 자동 철수 금지 |
| **`RETURN / DOCK`** | AMR | `승인 후 2분 내(재시도 1회 포함) 안전 복귀 & /dock 완료(≥90%)?` | `ARRIVED` 보고 → `PATROL / IDLE` 전환 *(2단계 `≤5.0s` 재개)* | Nav2 최대 5초 대기, 주행·도킹 실패 시 1회 재시도; 재시도 실패·2분 초과 시 정지 후 `FAILED(detail)` 보고 및 관제 재승인 대기 *(`SAFE_HOLD` 미잠금, 자동 재출발/순찰 금지)* |
| **`SAFE_HOLD`** *(전 구간 예외)* | 전 파트 | `통신 >0.5s / UNKNOWN / 위험 저전압 / 수동 정지 / 배치 중 경로 막힘?` *(복귀 중 막힘 제외)* | Nav2 Cancel + `/cmd_vel=0.0`(`≤1.0s`), PC 3 관제 UI 긴급 알림 대체, `downtime_logs` 기록 | 현재 상태 유지 |

---

#### 3.1.2 AMR 파트 상세 설계 (`robot/` — AMR 1·2 & PC 1·2 상단)

1. **4계층 무(無)GPS SLAM 지도 구조**
   * **Layer 1 (정적 점유 지도)**: LiDAR SLAM으로 사전 작성·검수 승인한 `map.pgm + map.yaml`
   * **Layer 2 (의미 지도 레이어)**: 차로, 순찰 waypoint, 안전지대, 금지구역 좌표를 분리 관리하는 YAML/JSON
   * **Layer 3 (위치 추정 계층)**: 공통 `map` 좌표계 기반 AMCL 위치 추정(초기 정렬 오차 `≤0.15m`, 공분산 임계치 초과 시 `UNKNOWN` 판정)
   * **Layer 4 (동적 이벤트 레이어)**: 사고·결함 마커를 별도 관리하며, 담당자 승인 전 주행 지도 자동 변경 **0회** 보장

2. **온보드 노드(4개) 및 PC 1·2 Nav2 스택(9개)**
   * **TurtleBot4 온보드 4노드**: `create3`(`/cmd_vel`, `/odom`, `/battery_state`, `/dock_status`, `/dock`, `/undock`, `/cmd_audio` 부저), `turtlebot4_bringup`(`robot_state_publisher` TF; `turtlebot4_node` `/hmi/*` OLED/LED는 1단계 제외·선택), `rplidar_node`(`/scan`), `oakd_camera`(`/oakd/rgb/image_raw/compressed`)
   * **Nav2 9개 노드 (PC 1·PC 2 공통)**:
     | Nav2 노드 | 핵심 입출력 | A.M.R 설계 역할 |
     | :--- | :--- | :--- |
     | `lifecycle_manager` | 노드 상태 → 활성/비활성 | 기동 시 Nav2 전체 노드 라이프사이클 일괄 관리 |
     | `map_server` | `map.pgm/yaml` → `/map` | 승인된 공통 정적 점유 지도 발행 |
     | `amcl` | `/scan`, `/odom`, `/map`, `/initialpose` → `/amcl_pose`, TF | 무GPS 위치 추정 (`≤0.15m`, 공분산 초과 시 `UNKNOWN`) |
     | `bt_navigator` | `/navigate_to_pose` → Planner/Controller/Behavior | 순찰·비상 배치·회피·복귀 Goal을 Behavior Tree로 제어 |
     | `planner_server` | `/map`, Global Costmap → `nav_msgs/Path` | 금지구역·사고차 회피 및 최소 이격 `≥0.30m` 전역 경로 생성 |
     | `controller_server` | Global Path, Local Costmap(`/scan`) → `/cmd_vel_nav` | 실시간 동적 장애물 회피 및 경로 추종 |
     | `behavior_server` | Recovery → `/cmd_vel_nav` | 경로 막힘 시 제한적 복구(금지구역 침입 절대 금지) |
     | `velocity_smoother` | `/cmd_vel_nav` → `/cmd_vel_smoothed` | 급가감속 완화 및 주행 안정성 확보 |
     | `collision_monitor` | `/scan`, `/cmd_vel_smoothed` → 최종 `/cmd_vel` | 충돌 위험 감지 시 자동 감속·정지 후 `create3` 전달 |

3. **커스텀 제어 노드 (`.py`) 설계**
   * **`amr_bridge_node.py`**: `/amcl_pose`, `/battery_state`, `/dock_status` 구독 → `0.2s` 주기로 PC 3 `WS telemetry` 송신 및 중앙 명령(`start_patrol`, `dispatch_emergency`, `evade_command`, `return_dock`, `safe_hold`, `recover_safe_hold`) 수신·`mission_ack` 회신.
   * **`patrol_and_deploy_node.py`**: 의미 지도 로드 → `start_patrol` 시 `/undock` 및 순찰 waypoint 반복 주행 → `dispatch_emergency` 수신 시 기존 Goal 즉시 Cancel 후 R1 전방 / R2 후방(`2.00±0.10m`) `/navigate_to_pose` 실행(`≤20.0s`). *(※ `return_dock` 처리는 아래 `return_dock_node.py`로 분리 구현되었으며, 최종 담당 노드 통합 여부는 주행 파트 합의 후 확정)*
   * **`evac_evade_node.py` (`evac_evade_core.py`, R1 전용)**: 전방 배치 완료(`WARN`) 후 `/robot1/vision/evac_assessment`(`person_count` JSON, 촬영 시각 지연 `≤0.5s`)를 검증하여 부저 유도 알림음(`2.5s` 간격) 및 안전지대 동행 이동 신호를 제어하며(확인 불가·지연·경로 위험 시 소리·이동 즉시 정지), `evade_command` 수신(`EVAC`) 즉시 긴급 사이렌 패턴(`1.2s` 간격)으로 격상하고 `1.5s` 내(`evade` 이후 촬영 프레임 기준) 재확인 성공 시 이동 유지·실패 시 정지 및 `mission_ack(EVADE, FAILED)`를 보고합니다. *(※ 실제 안전지대 주행 및 `EVADE ARRIVED/FAILED` 보고는 주행 노드 연동 대상, 설정: `config/r1_evac_evade.yaml`)*
   * **`return_dock_node.py` (`return_dock_core.py`, R1·R2 공통)**: `return_dock` 수신 시 사건 번호·충전독 앞 좌표(`dock_approach_pose`)·현재 위치 검증 후 `ACCEPTED` 발행 → Nav2 미연결·거절 시 최대 `5초`(`nav_wait_sec=5`, `0.5s` 간격 재요청) 대기 → 승인부터 도킹까지 **전체 `120초`(`return_timeout_sec=120`)** 내 복귀 주행 및 `/dock` 실행(주행·도킹 실패 시 `max_retries=1` 1회 재시도). 재시도 실패 또는 2분 초과 시 정지 후 `mission_ack(RETURN_DOCK, FAILED, detail)` 9종(`return_timeout`, `nav_unavailable`, `return_blocked`, `dock_failed`, `event_mismatch`, `localization_unknown`, `dock_pose_unset`, `safe_hold`, `new_emergency`)을 보고하고 관제 재승인을 대기하며, **`SAFE_HOLD`로 잠그거나 자동 재출발/순찰을 수행하지 않습니다.** (설정: `config/r1_return_dock.yaml`, `config/r2_return_dock.yaml`)
   * **`failsafe_monitor_node.py`**: Heartbeat `>0.5s`, AMCL `UNKNOWN`, 위험 저전압, 비상 배치 중 경로 막힘 감지 시 즉시 Nav2 Goal Cancel + `/cmd_vel = 0.0` 발행(`≤1.0s`) + Create3 부저(`/cmd_audio`) 및 PC 3 관제 UI 긴급 알림 연동 *(로봇 OLED/LED 1단계 제외 / 단, `RETURN/DOCK` 복귀 중 길 막힘·도킹 실패는 `SAFE_HOLD` 대상에서 제외)*.
   * **배터리 보호 분기**: `PRECHECK` 기준 미만 → 출동 금지(`IDLE`/충전 유지) / 평시(`PATROL`) 저전압 → 순찰 중단·자동 `/dock` + `downtime_logs(CHARGING)` / 전 구간 위험 저전압 → 즉시 `SAFE_HOLD` + `downtime_logs(SAFE_HOLD)`.

---

#### 3.1.3 Vision 파트 상세 설계 (`vision/` — PC 1 GPU & PC 2 경량)

1. **하드웨어 역할 분리**
   * **PC 1 (`RTX 4070`, `DOMAIN 3`)**: 사고 판별(`accident_detector_node.py`), R1 인원 확인(`person_counter_node.py`), 승인 의미지도 ROI 투영(`road_observation_node`), 2단계 택1 추론(`stage2_perception_node.py` — 점선), R1 스냅샷 캡처 및 10fps MJPEG 송출.
   * **PC 2 (경량 연산, `DOMAIN 4`)**: R2 후방 접근 차량 추적 및 TTC/TTE 산출(`rear_approach_tracker_node.py` / `rear_risk_node`), R2 스냅샷 캡처 및 토글 시 10fps MJPEG 송출.

2. **모델·파이프라인 및 임계치 설계**
   * **공통 입력**: `/oakd/rgb/image_raw/compressed` (640×480, 10~15fps), 선택적 깊이 보정(`/oakd/stereo/image_raw`, `/oakd/camera_info`).
   * **객체 탐지 및 추적**: `RT-DETRv2-S` + `ByteTrack`(객체 ID 유지) + TF2 좌표 변환 → 내부 트랙 토픽(`/robot1/vision/metric_tracks`, `/robot2/vision/metric_tracks`) 발행.
   * **세그멘테이션 및 영상 처리**: 도로·차로/결함 영역 분할에 `SegFormer-B0`를 기본 적용하며, 실내 PoC 성능·지연 기준 미달 시 차선책으로 **`YOLOv11`**로 전환합니다. 영상 전처리·ROI 처리 및 경량 대체 파이프라인에는 `OpenCV`를 사용합니다.
   * **사고 판별 (`ASSESS`)**: 속도(`≤0.05 m/s`)·3초 정지·급감속 조건을 제외하고, 차로/갓길 ROI 내 **`(차량 간 접촉 의심 OR 비정상 배치·방향) AND 차로 차단`** 상태가 연속 프레임 유지될 때 정상 정체(정렬·비접촉, 오탐 0건)를 걸러낸 뒤 `≤2.0s` 내 `WS incident_detected` 발행.
   * **후방 접근 판별 (`WARN`, PC 2)**: 접근 차량 재현율 `≥90%`·정밀도 `≥85%` 기준으로 `TTC ≤ 3.0s` 또는 `TTE ≤ 5.5s` 감지 시 `WS evade_signal` 즉시 송출.
   * **인원 확인 (`WARN` 1차 / `EVAC` 재확인, PC 1)**: R1 전방 배치 완료(`WARN`) 즉시 1차 인원수(`0~5명`, 정확도 `≥90%`)·대피 경로 안전 여부(`evac_path_safe`)를 판정해 `WS person_count`를 보고하고, `WS evade_command` 수신 시 `≤1.5s` 내 잔여 인원을 재확인해 갱신.

3. **Fallback 및 비상 우선순위 선점**
   * **OpenCV Fallback / `UNKNOWN` 차단**: AI 추론 지연 `>0.5s` 또는 급격한 조명 저하 시 OpenCV 기반 경량 Fallback으로 전환하며, 판별 신뢰도 미달 또는 지연 초과 시 `person_count = null, is_unknown = true, evac_path_safe = false`를 전송해 위험 방향 대피 안내를 원천 차단합니다.
   * **비상 우선순위 선점 (2단계)**: `EMERGENCY` 수신 즉시 PC 1의 2단계 평시 추론(`Option 1/2/3`)을 `≤2.0s` 내 중단하여 GPU 자원을 1단계 인원 확인에 집중하며, 종료 승인(`return_dock` 완료) 후 `≤5.0s` 내 평시 추론을 재개합니다.

---

#### 3.1.4 시스템 모니터링 파트 상세 설계 (`web/` — PC 3 중앙통제·관제 UI·DB·모의 119)

1. **중앙통제 오케스트레이터 (`web/backend/` — FastAPI + WebSocket)**
   * **FSM 오케스트레이션**: R1·R2의 `telemetry(0.2s)`와 Vision 이벤트를 통합해 단일 `event_id` 중심으로 전체 상태 전이를 통제합니다.
   * **선(先)중계 비동기 파이프라인**: PC 2로부터 `evade_signal` 수신 시 **DB 저장/로깅을 기다리지 않고** `evade_command`를 PC 1로 즉시 포워딩(`≤0.5s`)한 뒤 백그라운드 태스크로 `event_history`를 기록합니다.
   * **Heartbeat 감시 및 기본값 보완**: 로봇별 마지막 `telemetry` 수신 후 `>0.5s` 경과 시 즉시 `SAFE_HOLD` 전환 및 `downtime_logs(COMM_LOSS)` 기록. 로봇 페이로드에 없는 DB 필수 필드는 서버가 기본값(`segment_id="POC-SEG-01"`, `risk_state="UNKNOWN"`, `evacuation_status="PENDING"`, `resolution="OPEN"`)으로 자동 보완합니다.
   * **인증 및 Human-in-the-Loop 통제**: `POST /api/auth/login`·`logout` 기반 담당자 세션/토큰 인증을 강제하며(미인증 조작 `401/403` 차단), 자동 대피 완료·자동 철수를 금지하고 오직 담당자의 `[대피 확인]`·`[인계 기록]`·`[종료 승인]` 시에만 `return_dock`을 발행합니다. `RETURN_DOCK`의 `FAILED(detail)` 수신 시 해당 로봇과 실패 사유를 관제 UI에 표시하고, 담당자 확인 후 `return_dock` 재승인(2분 타이머 초기화)을 지원합니다.

2. **관제 모니터링 웹 UI 와이어프레임 (`web/frontend/`)**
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
+---------------------------------------------------+-----------------------------------+
| [5. 하단 이력 탭]  [사건 타임라인]  [공백 이력]  [2단계: 모의 119]  [2단계: 지도승인] |
+---------------------------------------------------------------------------------------+
```

3. **2단계 모의 119 API 격리 서버 (점선)**
   * 사고 확정 시 `POST /mock-119/dispatch`로 선호출하고, R1 인원 확인 완료 시 `PATCH /mock-119/dispatch/{event_id}`로 인원·증빙을 추가 전달합니다.
   * 동일 `event_id` 중복 호출 0건, 호출 실패 시 재시도 및 UI 알림, 로컬 테스트 엔드포인트로 완전 격리하여 **실제 119/외부망 송신 0건**을 보장합니다.

---

### 3.2 Dataflow (데이터 흐름 및 인터페이스·DB 설계)

#### 3.2.1 End-to-End 데이터 흐름
```text
[1. 센서 수집 (AMR 1/2)]
  LiDAR(/scan), Odom(/odom), Battery(/battery_state), Dock(/dock_status), OAK-D(/oakd/rgb/image_raw/compressed)
        │  (ROS 2 Fast DDS · DOMAIN 3 / DOMAIN 4 · BEST_EFFORT)
        ▼
[2. 엣지 인지 및 주행 제어 (PC 1 / PC 2)]
  • AMR: AMCL(/amcl_pose) + Nav2 9노드(/navigate_to_pose → /cmd_vel) + Fail-Safe 감시
  • Vision: RT-DETRv2-S + ByteTrack + SegFormer-B0(차선책 YOLOv11) + OpenCV → 사고 판별 / 도로·결함 / 후방 TTC·TTE / 인원 확인 / 스냅샷 캡처 / 10fps MJPEG
        │  (WebSocket /ws/robot/{id} · REST /api/events/snapshot · HTTP /stream/{id})
        ▼
[3. 중앙 오케스트레이션 및 선중계 (PC 3 FastAPI)]
  • evade_signal 수신 시 DB 로깅 전 R1으로 evade_command 선(先)중계 (≤0.5s)
  • FSM 상태 전이, event_id 발급, 담당자 수동 승인 검증, [2단계] 모의 119 호출
        │  (SQLite STRICT/WAL ≤1.0s)          │  (WS /ws/dashboard ≤3.0s · MJPEG 10fps)
        ▼                                      ▼
[4. 영구 저장 (PC 3 SQLite DB)]        [5. 관제 시각화 및 현장 경고]
  operators / events / event_history    • 관제 UI: 지도·영상·스냅샷 알림·수동 승인
  event_snapshots / downtime_logs       • AMR 현장: Create3 부저(/cmd_audio — WARN 유도·비프 / EVAC 사이렌)
```

#### 3.2.2 경계 A — ROS 2 내부 인터페이스 (PC 1 `DOMAIN 3` / PC 2 `DOMAIN 4`)
| 방향 | 토픽 / 액션명 | 타입 | QoS / 주기 | 생산자 → 소비자 |
| :--- | :--- | :--- | :--- | :--- |
| AMR → PC | `/scan`, `/odom`, `/battery_state`, `/dock_status` | `LaserScan`, `Odometry`, `BatteryState`, `DockStatus` | `BEST_EFFORT`, 1~20 Hz | TB4 센서·Create3 → AMCL/Nav2·저전압·도킹 감시 |
| AMR → PC | `/oakd/rgb/image_raw/compressed` *(선택: `/oakd/stereo/image_raw`)* | `CompressedImage` *(Image)* | `BEST_EFFORT`, 10~15 Hz (640×480) | OAK-D → Vision · 스냅샷 · MJPEG |
| PC 내부 | `/initialpose`, `/amcl_pose` | `PoseWithCovarianceStamped` | 초기 1회 / `≤0.2s` | AMR 브릿지 ↔ AMCL |
| PC 내부 (Vision) | `/robot1/vision/metric_tracks`, `/robot1/vision/road_observation`, `/robot1/vision/evac_assessment`<br>`/robot2/vision/metric_tracks`, `/robot2/vision/risk_event` | 커스텀 Track/ROI/Risk 메시지<br>(`evac_assessment`: `String` JSON · `person_count` 형식) | 실시간 (10~15 Hz / 지연 `≤0.5s`) | RT-DETRv2-S + ByteTrack → 사고·인원(`evac_evade_node`)·TTC/TTE 판정 |
| PC → AMR | `/navigate_to_pose`, `/dock`, `/undock` *(Action)* | `NavigateToPose`, `Dock`, `Undock` | 이벤트 (`≤20.0s` 배치) | Nav2 클라이언트·브릿지 → `bt_navigator`·Create3 |
| PC → AMR | `/cmd_vel`, `/cmd_audio`<br>*(1단계 제외·선택: `/hmi/display/message`, `/hmi/led`)* | `Twist`, `AudioNoteVector` | 즉시(`≤1.0s`) / `≤3.0s` | Fail-Safe·경고 노드 → Create3 구동·부저 (`WARN` 유도·비프 / `EVAC` 사이렌) |

#### 3.2.3 경계 B — 중앙통제 연동 인터페이스 (PC 1·2 ↔ PC 3 ↔ UI)
| 채널 / 엔드포인트 | 방향 | 핵심 메시지 / 기능 | 지연 기준 |
| :--- | :--- | :--- | :---: |
| `WS /ws/robot/{robot_id}` | PC 1·2 → PC 3 | `telemetry`(0.2s Heartbeat), `incident_detected`, `mission_ack`, `evade_signal`, `person_count` | 공유 `≤0.5s` / 인원 `≤1.5s` |
| `WS /ws/robot/{robot_id}` | PC 3 → PC 1·2 | `start_patrol`, `dispatch_emergency`, `evade_command`, `safe_hold`, `recover_safe_hold`, `return_dock` | 회피 선중계 `≤0.5s` |
| `WS /ws/dashboard` | PC 3 → UI | `robot_state_update`, `alert_snapshot`, `fsm_transition` 실시간 푸시 | 알림 `≤3.0s` |
| `POST /api/auth/login`, `logout` | UI → PC 3 | 담당자 인증(세션/Bearer 토큰 발급·만료, 미인증 요청 `401/403` 차단) | 즉시 |
| `POST /api/events/snapshot` | PC 1·2 → PC 3 | `multipart/form-data`: JPEG(`BLOB`) + JSON 메타데이터 (`SUSPECTED_DUI` 시 졸음·부주의·고장 병기 필수) | DB `≤1.0s` / UI `≤3.0s` |
| `POST /api/operator/{action}` | UI / CLI → PC 3 | `start-patrol`, `manual-emergency`(Fallback), `evacuation-confirm`, `handover`, `close`, `safe-hold`, `recover`, `map-candidate-approve` | 즉시 |
| `GET /api/events`, `/{id}`, `/snapshots/{id}`, `/downtime` | UI → PC 3 | 사건 목록(`events_with_evidence`), 타임라인(`event_history`), 증빙 JPEG, 공백 이력(`downtime_logs`) 조회 | 조회용 |
| `GET /stream/{robot_id}` | PC 1·2 → PC 3 → UI | `multipart/x-mixed-replace` MJPEG 프록시 (1대 선택 `[R1 / R2]`, `10fps` 제한) | 실시간 |
| `POST/PATCH /mock-119/dispatch` *(2단계)* | PC 3 → 모의 119 | 사고 확정 선호출 → 인원 확인 후 추가 전달, `GET /api/mock-119/logs`, `GET /api/road-defects` | 중복 0건 |

#### 3.2.4 데이터 저장 설계 (PC 3 · SQLite `STRICT` · `WAL` · 외래키 활성화)
| 테이블 / 뷰명 | 단계 | 핵심 컬럼 및 제약 조건 |
| :--- | :---: | :--- |
| **`operators`** | 1단계 | `operator_id`(TEXT PK), `username`(NN UNIQUE), `password_hash`(NN), `role`(NN `'OPERATOR'`), `last_login_at`, `session_token` |
| **`events`** | 1단계 | `event_id`(TEXT PK), `segment_id`(NN `'POC-SEG-01'`), `map_version`(NN), `robot_id`, `event_type`(NN), `timestamp`(NN), `map_x`/`map_y`/`map_yaw`(전부 존재 또는 전부 NULL), `confidence`, `decision_reason`(NN), `risk_state`(NN `'UNKNOWN'`), `warning_status`(NN `'UNKNOWN'`), `person_count`(INTEGER NULL=`UNKNOWN`), `evacuation_status`(NN `'PENDING'`), `operator_id`(FK), `approval_time`(존재 시 `operator_id` 필수), `resolution`(NN `'OPEN'`) |
| **`event_history`** | 1단계 | `history_id`(INTEGER PK), `event_id`(FK→`events`, `1:0..N`), `entry_type`(NN), `timestamp`(NN), `received_at`(NN), `robot_id`, `operator_id`(`OPERATOR_ACTION` 시 필수), `payload_json`(NN `'{}'`), `UNIQUE (event_id, history_id)` |
| **`event_snapshots`** | 1단계 | `snapshot_id`(INTEGER PK), `(event_id, history_id)`(복합 FK→`event_history`, `1:0..1`), `robot_id`(NN), `map_x`/`map_y`/`map_yaw`(REAL NN), `confidence`(REAL NN), `decision_reason`(NN), `evidence_ref`(TEXT NN UNIQUE), `jpeg`(BLOB NN, 빈 값 금지) |
| **`downtime_logs`** | 1단계 | `log_id`(INTEGER PK), `robot_id`(NN), `event_id`(선택 FK→`events`), `reason`(`CHARGING`/`COMM_LOSS`/`SENSOR_FAULT`/`SAFE_HOLD`), `start_time`(NN), `end_time`(`>= start_time`, 진행 중 `NULL`, 열린 공백 `(robot_id, reason)` `UNIQUE`) |
| **`events_with_evidence`** | 1단계 VIEW | `events` 전체 컬럼 + 동일 `event_id` 최신 `snapshot_id` 기준 대표 `evidence_ref` |
| **`mock_119_logs`** | 2단계 | `call_id`(PK), `event_id`(FK→`events`), `call_stage`, `report_status`, `report_payload`, `call_timestamp`, `retry_count`, `mock_receipt` |
| **`road_defects`** | 2단계 | `defect_id`(PK), `event_id`(FK→`events`), `defect_type`, `map_position`, `evidence_ref`, `review_status`(`PENDING`/`APPROVED`/`REJECTED`), `operator_id` |

* **주요 조회 인덱스**: `events_recent (timestamp DESC, event_id)`, `history_timeline (event_id, timestamp, history_id)`, `snapshots_event (event_id, snapshot_id)`, `downtime_recent (start_time DESC, log_id)`, `downtime_open_reason (robot_id, reason) UNIQUE WHERE end_time IS NULL`.

---

### 3.3 Security, Isolation & Error Handling (보안·격리 및 오류 처리·복구)

* **보안 및 격리 원칙**:
  * ROS 2 네트워크는 `DOMAIN 3`(R1)과 `DOMAIN 4`(R2)로 물리·논리 격리하며, PC 3는 ROS 2를 설치/연결하지 않습니다.
  * **테스트 환경 격리 주의**: PC에 TurtleBot4 Discovery Server 설정(`/etc/turtlebot4_discovery/setup.bash`)이 활성화되어 있으면 `ROS_DOMAIN_ID`를 바꿔도 실제 로봇과 통신이 섞일 수 있습니다. 단독/시뮬레이션 테스트 실행 전 반드시 `unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT` 및 `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 로컬 격리를 적용합니다.
  * 비밀번호 해시·세션 시크릿·`.env`·모델 가중치(`.pt/.onnx/.engine`)·실행 DB(`.db/.sqlite3`)는 Git 추적에서 제외합니다.
  * 2단계 모의 119 서버는 로컬 테스트 URL로만 바인딩하여 실제 긴급기관 송신을 원천 차단합니다.
* **오류 유형별 `SAFE_HOLD` 및 복구 절차**:
  | 오류 유형 | 감지 조건 | 즉시 대응 (`≤1.0s`) | 복구 절차 |
  | :--- | :--- | :--- | :--- |
  | **통신 단절** | Heartbeat(`telemetry`) 미수신 `>0.5s` | Nav2 Cancel + `/cmd_vel=0.0`, `SAFE_HOLD` 전환, `downtime_logs(COMM_LOSS)` | 통신 재연결 확인 후 관제 `recover_safe_hold` → `PRECHECK` |
  | **위치 불확실** | AMCL 공분산 초과 (`localization_ok=false`) | 신규 주행 차단, `SAFE_HOLD`, `downtime_logs(SAFE_HOLD)` | `/initialpose` 재정렬(`≤0.15m`) 후 관제 복구 승인 |
  | **저전압** | 평시 저전압 / 전 구간 위험 저전압 | 평시: 자동 `/dock`(`CHARGING`) / 위험: 즉시 `SAFE_HOLD` + 대체 경고 | 충전독 복귀·충전 완료 후 `PRECHECK` 통과 |
  | **센서·추론·부저 장애** | 추론 `>0.5s`·조명 저하 / 부저 장애 | OpenCV Fallback 또는 `UNKNOWN` 차단 / PC 3 관제 UI 긴급 알림 대체 *(OLED/LED 1단계 제외)* | 정상화 확인 또는 관제 수동 개입(`manual-emergency`) |
  | **복귀·도킹 실패 (`SAFE_HOLD` 제외)** | `RETURN_DOCK` 2분 초과, Nav2 5초 미준비, 주행/도킹 재시도 실패 등 | **비상정지(`SAFE_HOLD`) 미잠금**, 제자리 정지 후 `mission_ack(FAILED, detail)` 보고 (자동 재출발·순찰 금지) | 관제 UI에서 로봇·`detail` 사유 확인 후 원인 조치 및 `return_dock` 재승인(2분 초기화) |

---

## 4. Testing and Integration Plan (테스트 및 통합 계획)

### 4.1 단위 테스트 계획 (Unit Test — 파트별)
| 파트 | 테스트 대상 모듈 | 핵심 검증 항목 및 합격 기준 |
| :--- | :--- | :--- |
| **AMR** | `amcl`, `nav2`, `patrol_and_deploy_node.py`, `failsafe_monitor_node.py` | 초기 정렬 오차 `≤0.15m`, 5~10m 순찰 커버리지 100%(편도 `≤35s`), R2 후방 배치 `2.00±0.10m`·이격 `≥0.30m`, `SAFE_HOLD` 시 `/cmd_vel=0.0` `≤1.0s`, 자동 `/dock` 성공률 `≥90%` |
| **Vision** | `accident_detector_node.py`, `rear_approach_tracker_node.py`, `person_counter_node.py` | 정상 정체 오탐 **0건**, 사고 판별 `≤2.0s`, 접근 차량 재현율 `≥90%`·정밀도 `≥85%`, 인원 확인 정확도 `≥90%`(`≤1.5s`), 지연 `>0.5s` 시 `UNKNOWN` 반환 및 OpenCV Fallback 동작 |
| **시스템 모니터링** | FastAPI WS/REST 라우터, FSM 오케스트레이터, SQLite DB, 관제 UI | 미인증 요청 `401/403` 차단, `evade_signal→evade_command` 선중계 `≤0.5s`, 스냅샷 DB 저장 `≤1.0s`·UI 알림 `≤3.0s`, `downtime_logs` 중복 오픈 방지(`UNIQUE`), 수동 승인 없는 `return_dock` 차단 |

### 4.2 인터페이스 및 통신 통합 테스트 (Communication & Integration Test)
1. **ROS 2 도메인 및 테스트 격리 테스트**: `PC 1(DOMAIN 3)`과 `PC 2(DOMAIN 4)` 동시 기동 시 상호 토픽/TF 간섭 0건 확인. 또한 단독·시뮬레이션 테스트 시 Discovery Server 환경 변수 해제 및 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` 적용으로 실제 로봇 네트워크에 테스트 노드가 노출되지 않음을 확인.
2. **WebSocket 실시간성 테스트**: `telemetry` 0.2s 주기 수신, 네트워크 강제 단절 시 `0.5s` 초과 즉시 양측 `SAFE_HOLD` 전환 및 `downtime_logs` 자동 기록 확인.
3. **선중계 우선순위 부하 테스트**: DB 쓰기 지연을 인위적으로 주입한 상태에서 `evade_signal` 수신 → PC 1 `evade_command` 도달 시간이 `≤0.5s` 이내임을 검증.
4. **영상·스냅샷 스트리밍 테스트**: `[R1 / R2]` 토글 전환 시 10fps MJPEG 프레임 안정성 및 `POST /api/events/snapshot` → `GET /api/snapshots/{id}` 무결성 검증.

### 4.3 시나리오 기반 시스템 통합 검증 (`S-01 ~ S-11` & Gate `SC-01A ~ SC-16`)

> **단계 전환 원칙**: **1단계 필수 시나리오(`S-01, S-02, S-03, S-04, S-06, S-07`)**와 Zero-Tolerance 항목을 100% 통과한 뒤에만 2단계 확장을 통합하며, 2단계 통합 후에도 1단계 회귀 검증(`SR-N06`)을 재수행합니다.

| 시나리오 | 단계 | 검증 내용 | 핵심 합격 기준 (Gate) |
| :---: | :---: | :--- | :--- |
| **`S-01`** | 1단계 | 무GPS SLAM 매핑·정렬·순찰·IDLE 감시 | 정렬 오차 `≤0.15m`, 커버리지 100%(편도 `≤35s`), 공백 누락 0건 |
| **`S-02`** | 1단계 | 정상 정체 vs 1차 사고 판별 및 2대 협업 배치 | 정상 정체 오탐 **0건**, 비상 전환 `≤2.0s`, 2대 배치 `≤20.0s`(후방 `2.00±0.10m`, 이격 `≥0.30m`) |
| **`S-03`** | 1단계 | R2 후방 경고·R1 기본 대피 유도 및 정상 감속 차량 통과 | R2 부저 주의 비프음(`≤3.0s` 간격)·R1 배치 즉시 인원 확인 및 부저 유도 알림음 기반 기본 대피 유도, 불필요 긴급 사이렌 0건 |
| **`S-04`** | 1단계 | 후속 차량 비정상 접근 → R2 회피 신호 → 긴급 사이렌 격상·R1 재확인·자체 회피 | `TTC ≤ 3.0s`/`TTE ≤ 5.5s` 감지 후 회피 선중계 `≤0.5s`, 긴급 사이렌 패턴(`/cmd_audio`) 격상, R1 잔여 인원 재확인 `≤1.5s`(`≥90%`)·자체 회피 |
| **`S-06`** | 1단계 | 관제 수동 대피 확인·인계·종료 승인 → 복귀·자동 Dock | 무승인 자동 철수 0건, 승인 후 `≤5.0s` 복귀 시작, 자동 Dock `≥90%`, 감사 로그 완결 |
| **`S-07`** | 1단계 | 통신 단절(`>0.5s`)·위치 `UNKNOWN`·저전압·부저 장애 | `≤1.0s` `SAFE_HOLD`(`/cmd_vel=0.0`) 또는 PC 3 관제 UI 긴급 알림 대체, `downtime_logs` 기록, 수동 복구 성공 |
| **`S-05`** | 2단계 | 모의 119 API 자동 선호출 및 인원 확인 후 추가 전달 | 중복 호출 **0건**, 실패 재시도·알림 동작, **실제 119 송신 0건** |
| **`S-08/09/10`** | 2단계 | 2차 통합 객체 인식 *(택1: 포트홀·차선 / 인원 트래킹 / 음주·졸음)* | 탐지 스냅샷 UI 알림 `≤3.0s`, 승인 지도 자동 변경 0회, 단속·확정 0건 |
| **`S-11`** | 2단계 | 평시 2단계 탐지 중 사고 발생 시 비상 우선순위 선점 | `≤2.0s` 내 평시 추론 중단·비상 선점, 종료 승인 후 `≤5.0s` 평시 재개 |

### 4.4 배포·기동 순서 및 현장 Fallback 운영 계획

1. **통합 기동 순서 (Runbook)**
   * **Step 1 (인프라 점검)**: PC 1·2·3 및 AMR 1·2 NTP(`chrony`) 시간 동기화 확인 및 동일 `map_version` 정적·의미 지도 배포 확인.
   * **Step 2 (PC 3 중앙 서버 기동)**: FastAPI/WebSocket 서버(`:8000`) 및 SQLite DB 초기화, 관제 웹 UI 접속 및 담당자 로그인.
   * **Step 3 (PC 1 · PC 2 스택 기동)**: 각 PC에서 Fast DDS Discovery Server(`:11811`, `:11812`) 확인 후 AMR(Nav2 + 브릿지) 및 Vision 노드 `ros2 launch` 실행.
   * **Step 4 (관제 출동 승인)**: UI 상단 상태바에서 R1·R2 `PRECHECK` 통과(`IDLE`, `localization_ok=true`, 배터리 정상) 확인 후 **`[▶ 순찰 시작]`** 클릭.
2. **시연 현장 Fallback 수단**
   * 자동 사고 감지 지연 시: 관제 UI/CLI `POST /api/operator/manual-emergency`로 즉시 비상 시나리오 진입.
   * AI 추론 지연·조명 변화 시: OpenCV Fallback 자동 전환 또는 `UNKNOWN` 안전 차단.
   * 부저 출력 장애 시: PC 3 관제 UI 긴급 알림 대체 출력 *(로봇 OLED/LED는 1단계 제외)*.
   * 2단계 기능 통합 중 1단계 성능 저하 발생 시: `SR-N06`에 따라 2단계 모듈을 즉시 비활성화하고 1단계 MVP 안정 상태로 복귀.
