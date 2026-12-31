# AMR 비상 배치와 R2 후방 경고 인수인계

**2026-12-31 기준 · `feat/robot-emergency-dispatch` 작업 트리**

이 폴더는 순찰 중인 R1·R2의 기존 목표를 취소하고 각 로봇을 비상 목표로 이동시킨다. R2는 도착하면 일반 경고를 시작하고, 위험 차량 신호를 받으면 긴급 사이렌으로 전환한다. 같은 사건의 종료 승인이 올 때까지 경고를 유지한다.

**검증 범위** · Gazebo에서 시험 어댑터가 호출한 공통 주행·경고 로직와 모의 관제·센서를 연결해 검증했다. 실물 주행, 실제 관제 서버, 실제 Vision 모델과의 통합은 남아 있다. R1은 이 시험에서 회피 명령 수신까지만 확인한다.

| 담당 | 먼저 할 일 | 완료를 확인하는 방법 |
| --- | --- | --- |
| [웹](#web) | 두 로봇의 배치 응답을 구분하고 위험 신호를 R1에 우선 전달한다. | 같은 사건의 R1·R2 도착을 각각 기록한다. DB 저장을 지연시켜도 R1 전달이 0.5초 이내인지 확인한다. |
| [비전](#vision) | 사고 위치와 배치 목표를 구분하고 R2 접근 위험 메시지를 만든다. | 동일 차로 접근·고속 접근은 각 1건, 중간 정차·옆 차로 통과는 각 0건인지 비교한다. |
| [AMR](#amr) | 주행 객체를 실물용 브리지에 연결하고 Launch를 준비한다. | 기존 목표의 취소 완료, 최종 도착, 경고 시작·격상·승인 후 종료 순서를 확인한다. |

[바로 실행하기](#run) · [예제 메시지](#messages) · [시험 결과와 오류 진단](#verify) · [협의할 사항](#decisions) · [R1 도착 위치 협의](#r1-arrival) · [실물 체크리스트](REAL_ROBOT_CHECKLIST.md)

> **공유 전 확인** · 작성 시점에는 소스와 문서가 로컬 미커밋 상태다. 다른 PC에서는 브랜치 이름만으로 같은 파일이 있는지 판단할 수 없다. 저장소 루트에서 `robot/ros2_ws/src/amr_navigation/`, `robot/simulation/`, `robot/tools/amr_verifier/` 세 경로와 아래 예제 파일이 함께 있는지 확인한다.

## 1. 사건 한 건의 흐름

| 순서 | 통합 시 동작 | 현재 Gazebo에서 확인하는 범위 |
| --- | --- | --- |
| 1. 순찰 | 관제의 `start_patrol`을 받은 AMR이 순찰을 시작한다. | 시험기가 로봇별 순찰 목표 하나와 간격 유지를 위한 속도 제한을 전달한다. 반복 순찰·도크 이탈은 미구현이다. |
| 2. 사고 확정 | Vision이 `incident_detected`를 보내면 관제가 사건 번호를 발급한다. | R1의 LiDAR 반사와 미리 지정한 사고차 위치로 감지 상황을 재현한다. 사건 번호는 시험 설정에서 읽는다. |
| 3. 비상 배치 | 관제가 같은 사건 번호로 R1·R2에 각각 `dispatch_emergency`를 보낸다. | 두 주행 노드가 기존 Nav2 목표를 취소하고 R1은 전방, R2는 후방으로 이동한다. |
| 4. 도착 | 각 로봇이 `mission_ack`로 결과를 보고한다. | R1은 사고차를, R2는 후속 차량이 오는 방향을 바라본다. **R2의 일반 경고는 R2 자체 도착 즉시** 시작한다. |
| 5. 위험 접근 | PC 2에서 R2 경고를 격상하고 동시에 관제로 `evade_signal`을 보낸다. PC 3는 R1에 `evade_command`를 전달한다. | 모의 RGB-D 센서, 공통 R2 경고 로직, 모의 관제와 R1 수신기로 검증한다. R1 경고음·인원 재확인·자체 회피는 별도 담당 범위다. |
| 6. 종료 승인 | 관제 담당자가 대피 확인·인계·종료 승인을 마치면 `return_dock`을 전달한다. | 다른 사건의 승인을 먼저 보내 경고 유지를 확인하고 정상 승인 후 R2 음표 발행 종료를 검증한다. 복귀 주행·자동 도킹은 미구현이다. |

**두 통신 경로를 구분한다.** Gazebo의 순찰·배치·응답은 [시험 제어기](../../../simulation/scenarios/full/control.py)와 [로봇별 시험 브리지](../../../simulation/scenarios/full/bridge.py)가 로컬 소켓으로 주고받는다. 위험 중계와 R2 종료 승인은 [모의 PC 3](../../../simulation/src/pc3.py)가 WebSocket으로 처리한다. 실제 관제의 인증·DB·전체 상태 전이는 이 시험에 포함되지 않는다.

<a id="run"></a>
## 2. 바로 실행하기

아래 명령은 각각 **저장소 루트**에서 실행한다. 웹·비전 담당자는 ROS 2 없이도 첫 번째 예제로 송수신 데이터를 볼 수 있다.

### ROS 없이 위험 신호 1건 대조

[전체 주행 표본](../../../tools/amr_verifier/tests/fixtures/full.json)에는 계측 시각과 실제로 주고받은 JSON이 함께 있다. 아래 명령은 네트워크에 연결하지 않는다.

```bash
python3 - <<'PY'
import json
from pathlib import Path

data = json.loads(Path("robot/tools/amr_verifier/tests/fixtures/full.json").read_text())
signal = data["r2"]["sent"]
command = data["r1"]["received"]
assert signal == data["pc3"]["received"]
assert command == data["pc3"]["forwarded"]
assert signal["event_id"] == command["event_id"]
assert signal["ttc_sec"] == command["ttc_sec"]
print(signal)
print(command)
PY
```

두 줄에 같은 사건 번호와 TTC가 나오면 정상이다. 웹 테스트 입력에는 `r2.sent`, 기대 출력에는 `pc3.forwarded`를 사용한다. 최상위 `pid`, `frame_ns`, `sim_s` 등은 시험기 계측값이므로 전송하지 않는다. 새 명령의 `timestamp`는 전송할 때 생성한다.

### 분야별 회귀 검사

```bash
# 검증기와 메시지 대조 · Python 3.12와 pytest
/usr/bin/python3 -B -m pytest -q -p no:cacheprovider robot/tools/amr_verifier/tests

# 주행과 경고 로직 · ROS 2 Jazzy가 설치된 PC 1 또는 PC 2
source /opt/ros/jazzy/setup.bash
(cd robot/ros2_ws/src/amr_navigation && /usr/bin/python3 -B -m pytest -q -p no:cacheprovider test)
```

### Gazebo 통합 시험

Ubuntu 24.04, ROS 2 Jazzy, Nav2, Gazebo Harmonic 기준이다. [의존성 및 설치 안내](../../../tools/README.md)와 [시험 환경](../../../simulation/README.md)을 확인한다. 새 환경에서는 다음 명령으로 모의 관제 의존성을 한 번 설치한다.

```bash
/usr/bin/python3 -m pip install --target robot/simulation/.deps -r robot/simulation/requirements.txt
```

아래 실행 방식 중 하나를 선택한다. 모의 관제가 `127.0.0.1:8000`을 사용하므로 같은 PC의 실제 백엔드와 포트가 겹치지 않도록 한다.

```bash
# 대시보드에서 전체 주행 선택 후 시험 시작
bash robot/tools/amr_verifier/start.sh

# 터미널에서 전체 주행과 후방 4조건을 실행하고 전체 주행만 녹화
bash robot/tools/amr_verifier/start.sh run --cases full approach fast brake adjacent --record
```

대시보드는 [127.0.0.1:8765](http://127.0.0.1:8765)에서 열린다. 기본 시험은 화면과 소리를 끈다. 창과 PC 소리는 `run`에 `--gui`를 추가한다. 실행 중단은 대시보드의 **시험 중단** 또는 실행 터미널의 Ctrl+C를 사용한다. 이 실행기는 로컬 도메인 82·83만 사용한다. 카메라와 경고만 빠르게 재현하려면 저장소 루트에서 `bash robot/tools/amr_verifier/start.sh run --cases approach`를 실행한다.

<a id="messages"></a>
## 3. 파트 간 메시지 예제

규격의 최종 기준은 [인터페이스 계약서 V1.1 §1~3](../../../../docs/interface-contract-v1.md)이다. 아래 예제는 한 사건을 시간순으로 보여 준다. **검증용 좌표와 시각을 실물에 그대로 보내지 않는다.** 각 JSON 블록은 독립된 메시지 한 건이다.

- `type`, 로봇·사건·담당자 ID, 역할과 상태는 문자열이다. `timestamp`는 시간대 오프셋을 포함한 ISO 8601 문자열이다.
- 좌표 객체는 같은 버전의 `map` 기준이다. `x`, `y`는 m, `yaw`는 rad 단위 숫자다. `enable_warning`은 JSON 불리언이다.
- PC 1·2는 `ws://<PC3_IP>:8000/ws/robot/{robot_id}`에 각각 `R1`, `R2`로 연결한다. PC 3에는 ROS 2가 필요 없다.

**① Vision → PC 3 · 사고 감지 확정 보고**

`map_position`은 사고 차량의 위치다. PC 3는 사건 번호를 발급하고 이후 명령과 응답에 같은 `event_id`를 사용한다.

```json
{"type":"incident_detected","robot_id":"R1","timestamp":"2026-12-31T10:00:00.000+09:00","segment_id":"POC-SEG-01","event_type":"ACCIDENT","map_position":{"x":0.63,"y":-0.435,"yaw":0.0},"confidence":0.93,"decision_reason":"vehicle_contact_and_lane_blocked"}
```

**② PC 3 → R2 · 비상 배치**

`target_pose`는 로봇의 최종 정차 자세다. R1에는 같은 사건 번호로 대상·역할·목표·경고 설정을 별도로 지정한다. R1의 실제 역할값은 아직 협의 중이다.

```json
{"type":"dispatch_emergency","event_id":"EVT-DEMO-001","target_robot":"R2","role":"REAR_GUARD","target_pose":{"x":-1.67,"y":-0.435,"yaw":-3.141592653589793},"enable_warning":true}
```

**③ R2 → PC 3 · 배치 도착**

`ACCEPTED`는 기존 순찰 취소를 요청한 단계다. `ARRIVED`는 최종 목표에 성공한 경우만 보낸다. 실패 시 `FAILED`와 원인 `detail`을 확인한다. 경유점 통과만으로는 도착이 아니다.

```json
{"type":"mission_ack","event_id":"EVT-DEMO-001","robot_id":"R2","mission":"DISPATCH_EMERGENCY","status":"ARRIVED","timestamp":"2026-12-31T10:00:08.000+09:00","detail":"nav2_goal_reached"}
```

**④ PC 2 → PC 3 · 후속 차량 위험 감지**

`ttc_sec`와 `tte_sec`는 초, `approach_speed_mps`는 m/s, `confidence`는 신뢰도다. 네 값 모두 숫자여야 한다.

```json
{"type":"evade_signal","event_id":"EVT-DEMO-001","robot_id":"R2","timestamp":"2026-12-31T10:00:18.000+09:00","ttc_sec":2.4,"tte_sec":4.8,"approach_speed_mps":1.35,"confidence":0.91}
```

**⑤ PC 3 → PC 1 · 회피 명령**

④의 사건 번호와 TTC를 보존하고 R1 연결로 즉시 전송한다.

```json
{"type":"evade_command","event_id":"EVT-DEMO-001","timestamp":"2026-12-31T10:00:18.070+09:00","ttc_sec":2.4,"action":"VERIFY_PERSON_AND_EVADE"}
```

**⑥ PC 3 → 로봇 · 담당자 종료 승인**

관제에서 담당자 인증과 승인 절차를 확인한다. R2 노드는 일치하는 사건 번호, 비어 있지 않은 담당자 ID, 도착 이후의 유효한 승인 시각을 검사한다.

```json
{"type":"return_dock","event_id":"EVT-DEMO-001","operator_id":"op_01","timestamp":"2026-12-31T10:01:00.000+09:00"}
```

<a id="web"></a>
## 4. 웹 담당자가 이어갈 작업

[웹 구성](../../../../web/README.md) · [모의 중계 코드](../../../simulation/src/pc3.py) · [메시지 검사](../../../simulation/src/wire.py)

1. **사건과 연결을 분리한다.** `web/backend/app/ws/`에서 R1·R2 연결을 구분한다. `web/backend/app/fsm/`에서는 `event_id`, `robot_id`, `mission`을 함께 보고 응답을 관리한다. 같은 로봇의 중복 도착을 두 대의 도착으로 세지 않는다.
2. **배치 상태를 구분한다.** 두 로봇이 같은 사건에 대해 모두 `DISPATCH_EMERGENCY / ARRIVED`를 보낸 뒤 중앙 상태를 `WARN`으로 전환한다. 한쪽이 `FAILED`이거나 응답이 없으면 성공으로 표시하지 않는다. 현재 노드는 잘못된 대상·역할·목표를 수락 전에 거부할 때 ACK를 보내지 않을 수 있다.
3. **위험 신호를 우선 전달한다.** PC 2에서 ④를 받으면 PC 1로 ⑤를 전송하고 DB 이력을 저장한다. R2의 현장 경고는 PC 3의 응답을 기다리지 않는다. DB 저장에 지연을 준 상태에서도 R1 수신을 확인한다.
4. **승인 경로를 구현한다.** 관제 UI는 `/ws/dashboard`의 상태 변경을 표시하고, 인증된 담당자의 대피 확인·인계·종료 요청을 `POST /api/operator/{action}`으로 보낸다. 순서대로 `evacuation-confirm`, `handover`, `close`를 사용한다. 미인증 요청은 401/403으로 차단한다. R2의 `stopped`는 경고 종료 알림이다. 도킹 완료로 처리하지 않는다.

**통합 확인** · `telemetry`는 0.2초 이내 주기로 수신하고 0.5초를 초과해 끊기면 `SAFE_HOLD`로 전환한다. 실기 브리지와 이 감시 경로는 미연결이다. 배치 실패 테스트에는 ③의 `status`를 `FAILED`로, `detail`을 `비상 배치 20초 초과`로 바꿔 사용한다. 현재 모의 서버는 R1·R2 각 한 연결과 한 사건만 다루며 배치 명령, 로그인, DB, 관제 UI를 제공하지 않는다.

<a id="vision"></a>
## 5. 비전 담당자가 이어갈 작업

[비전 구성](../../../../vision/README.md) · [모의 RGB-D 입력 처리](../../../simulation/src/r2.py) · [시험용 거리·접근 속도 계산](../../../simulation/src/risk.py)

| 담당 | 입력과 가공 | 전달할 결과 |
| --- | --- | --- |
| PC 1 · `vision_r1` | 사고 후보를 추적하고 차로 차단 여부를 확인한다. 카메라 관측값을 공통 지도 좌표로 변환한다. | 사고 확정 시 ①을 전송한다. 배치 뒤 인원 확인과 ⑤ 수신 후 재확인은 `person_count` 계약을 따른다. |
| PC 2 · `vision_r2` | `/oakd/rgb/image_raw/compressed`와 필요 시 `/oakd/stereo/image_raw`, `/oakd/camera_info`를 사용한다. 거리 감소와 진행 경로가 겹치는지 확인한다. | `/robot2/vision/risk_event`의 위험 정보를 브리지에 전달한다. 동일한 사건의 ④가 R2 경고 로직와 PC 3 양쪽에 도달해야 한다. |

- **위험 조건** · TTC는 충돌까지 남은 시간, TTE는 위험 구역 진입까지 남은 시간이다. **TTC ≤ 3.0초 또는 TTE ≤ 5.5초** 중 하나만 충족해도 전환한다. 현재 R2 코드는 두 시간 모두 유한한 0 이상 숫자, 접근 속도 > 0, 신뢰도 > 0 및 ≤ 1을 요구한다. 비교 전 수치를 반올림하지 않는다.
- **시각과 사건** · R2는 도착 전에 받은 위험 신호를 보관하지 않는다. 일반 경고가 시작된 뒤 같은 사건의 신호를 보내고, 신호 시각이 도착 시각보다 이르지 않은지 확인한다. PC 간 시계를 동기화한다.
- **모의 센서 한계** · 현재 시험기는 정지한 R2와 빨간 전면을 가진 모형 차량 한 대를 가정한다. 실제 차량 검출 모델, 차선 판별 정확도, OAK-D 보정값을 검증한 결과로 사용할 수 없다. 모의 TTE 경계는 R2 중심에서 사고차 방향으로 2 m 떨어진 지점이다.
- **독립 시험** · [고속 접근 표본](../../../tools/amr_verifier/tests/fixtures/fast.json)의 `r2.sent`에서 TTC가 3초보다 커도 TTE가 판정을 일으키는지 확인한다. [중간 정차](../../../tools/amr_verifier/tests/fixtures/brake.json)와 [옆 차로](../../../tools/amr_verifier/tests/fixtures/adjacent.json)는 `result.signals`와 `result.audio.evac_count`가 모두 0이어야 한다.

<a id="amr"></a>
## 6. AMR 담당자가 이어갈 작업

### 수정할 파일 찾기

| 파일 | 진입점과 책임 | 관련 테스트 |
| --- | --- | --- |
| [patrol_and_deploy_node.py](patrol_and_deploy_node.py) | `PatrolAndDeploy.start → dispatch → poll → report`에서 목표 수락·지도 검사·응답을 관리한다. | [노드 간 연결](test/test_deploy_nodes.py) |
| [emergency_dispatch.py](emergency_dispatch.py) | `validate_dispatch`, `EmergencyDispatch.poll`에서 명령 검증, 기존 목표 취소 확인, 경유·최종 목표를 처리한다. | [취소·전환·시간 초과](test/test_emergency_dispatch.py) |
| [incident_targets.py](incident_targets.py) | `incident_targets`는 직선 도로를 가정한 시험용 좌표 계산 함수다. 경로의 안전성은 판정하지 않는다. | [배치 방향](test/test_incident_targets.py) |
| [시험용 주행](test/lab_drive.py) · [시험용 경고](test/lab_warning.py) | 로컬 Gazebo에서만 모의 관제 토픽을 연결한다. | [연결 및 격리 검사](test/test_deploy_nodes.py) |

### 노드 연결 방법

실물에서는 PC 1(도메인 3)과 PC 2(도메인 4)의 브리지가 각자 `PatrolAndDeploy(send_ack)`를 같은 프로세스에서 생성한다. `robot_id`와 합의된 `role`을 설정하고 `use_sim_time=false`를 사용한다. 이 모듈은 독립 실행용 진입점이나 WS 클라이언트를 제공하지 않는다. 현재 브랜치에는 실제 브리지와 Launch가 아직 없다.

| 단계 | 브리지와 주행 코드 연결 |
| --- | --- |
| 순찰 | 승인된 WS `start_patrol`과 사전 점검·언도킹·정렬을 확인한 뒤 의미 지도에서 선택한 `PoseStamped`를 `start(pose)`에 전달한다. |
| 배치 | WS `dispatch_emergency`를 해석한 사전을 `dispatch(cmd)`에 전달한다. SDD §3.1.2의 `/map` 빈 셀을 확인하고 `/navigate_to_pose` 액션을 사용한다. R1의 선택 경유점 `shoulder_via`는 로컬 지도 설정이다. |
| 응답 | `send_ack`는 `mission_ack` 사전을 지연 없이 WS 송신 큐에 넣는다. 같은 사건의 R2 도착 시 주행 객체가 직접 부저 경고를 시작한다. |
| 위험 | PC 2가 Vision의 `/robot2/vision/risk_event`를 계약 형식으로 변환해 `evade_signal`을 PC 3로 즉시 보내고 같은 사전을 `warning.escalate(signal)`에 전달한다. PC 3에서 R1으로 보내는 명령은 `evade_command`다. |
| 종료 | 인증된 WS `return_dock`을 `warning.approve(cmd)`에 전달한다. 경고 종료는 복귀·도킹 완료를 의미하지 않는다. |
| 예외 | 주행 실패 시 목표 취소와 `/cmd_vel` 정지를 요청한다. 통신 단절과 위치·센서·전압 감시 및 승인 복구는 별도 안전 감시가 필요하다. |

모든 직접 호출은 ROS 단일 실행기에서 순차 처리한다. [실물 체크리스트](REAL_ROBOT_CHECKLIST.md)를 먼저 확인한다. [Gazebo 실행기](../../../simulation/scenarios/full/lab.py)의 시험용 토픽 연결은 실물에서 사용하지 않는다.

**한 사건만 처리하는 제약** · 순찰이 비상 명령보다 먼저 끝나면 현재 주행 노드는 정지 상태에 들어간다. 다음 시험은 기존 목표와 경고가 종료된 것을 확인한 뒤 노드를 새로 기동한다. 반복 순찰, 다음 사건 초기화, 복귀와 도킹은 별도 구현이 필요하다.

<a id="verify"></a>
## 7. 시험 결과와 오류 진단

**기준 기록** · 2026-12-31의 Gazebo 실행 `20261231_020902_538804_gazebo`에서 각 조건을 한 번씩 실행해 5건 모두 통과했다. 전체 주행 1건과 R2 배치 후 시작하는 후방 시험 4건이다. 같은 날 주행·경고 단위 테스트 73개와 검증기 테스트 32개를 통과했다. 이 수치만으로 실물 성공률이나 전체 시스템의 1단계 통과 여부를 판단할 수 없다.

| 확인 항목 | 판정 기준 | 기준 기록 |
| --- | --- | --- |
| 두 대 비상 배치 | 모의 사고 감지부터 마지막 도착까지 20초 이내 | 15.564초 |
| R1 전방 거리 | 사고차 앞단부터 R1 중심까지 측정. 시험 목표 2.00 m, 실물 허용 오차 미정 | 1.976 m |
| R2 후방 거리 | 사고차 후단에서 차량 진행축을 따라 R2 중심까지 1.90~2.10 m | 1.965 m |
| 사고차 최소 이격 | 0.30 m 이상 | 0.411 m |
| R2 일반·긴급 경고 | 발행 간격 최대 3초, 종료 승인 후 추가 발행 0건 | 최장 0.65초, 0건 |
| 위험 중계 | R2 → PC 3 → R1 0.5초 이내 | 같은 PC에서 송신부터 R1 수신까지 0.358 ms, 프레임 처리 시작부터 4.894 ms |
| 긴급 음표 전환 | 모의 시험 설정으로 프레임 처리 시작부터 500 ms 이내 | 5.387 ms |
| 후방 단독 시험 | `approach`·`fast`는 위험 신호 각 1건, `brake`·`adjacent`는 각 0건 | 1 / 1 / 0 / 0건 |

**시간 기준 주의** · 주행 코드의 2초 제한은 배치 명령 수신부터 첫 새 목표 수락까지다. 시스템의 사고 감지부터 비상 전환까지 걸린 시간은 별도로 측정한다. 실물 부저의 실제 소리와 무선망 지연도 별도로 확인한다.

**결과 위치** · `robot/tools/amr_verifier/results/<실행 폴더>/`에서 `index.html`과 `metrics.csv`를 연다. 같은 조건을 여러 번 실행하면 `summary.csv`에서 표본 수와 P95를 확인할 수 있다. 영상은 녹화한 회차의 `raw/AMR_Full_Gazebo.mp4`에 있다. 결과 폴더는 Git에서 제외되므로 다른 PC에서는 재실행하거나 결과 폴더를 따로 전달받아야 한다.

| 증상 | 먼저 확인할 곳 |
| --- | --- |
| 모의 관제 기동 실패 | 회차의 `console.log`에서 8000번 포트 충돌, WebSocket 의존성, ROS 환경을 확인한다. |
| 배치 명령 후 ACK가 없음 | 순찰 목표 수락 여부, `target_robot`과 `role`, `map` 좌표의 빈 셀 여부, 이전 사건 및 정지 상태를 확인한다. |
| R2가 도착해도 소리가 안 남 | `raw/navigation.json`의 R2 최종 ACK와 도착 토픽 재매핑, `enable_warning`, `raw/audio.json` 순서로 확인한다. |
| 긴급 전환 또는 R1 수신이 안 됨 | `raw/measurements.jsonl`에서 위험 판정을 확인하고 `r2.json → pc3.json → r1.json`의 사건 번호·TTC를 대조한다. 위험 신호 0건이 정상인 조건에서는 이 파일들이 없을 수 있다. |
| 승인 후에도 경고가 계속됨 | `raw/wrong.json`과 `raw/approve.json`의 사건 번호, 담당자 ID, 시간대, 도착 이후 시각을 대조한다. |
| 실물 기록이 미검증으로 표시됨 | [수집 설정](../../../tools/amr_verifier/field.example.json)의 사건 번호, 시간 동기화, 독립 실측값과 관제 로그를 확인한다. AMCL 추정값만으로 위치 오차를 실측 처리하지 않는다. |

<a id="decisions"></a>
## 8. 다음 통합 전에 결정할 사항

| 협의 담당 | 결정할 내용 | 결정 전 가능한 작업 |
| --- | --- | --- |
| AMR · 비전 · 웹 | [R1 도착 위치와 방향](#r1-arrival)을 정한다. 전방 거리, 차로 내 위치, 시선 방향과 도착 허용 오차를 함께 결정한다. | 후보 위치별로 주행 기록과 카메라 영상을 대조한다. |
| 웹 · AMR · 비전 | 사고차 위치에서 두 `target_pose`를 누가 산출·검증할지, 필요한 차체 길이와 차로 정보를 어디서 얻을지 | 미리 검증한 고정 목표로 배치와 응답 흐름을 시험한다. 계약에 임의 필드를 추가하지 않는다. |
| 웹 · AMR | 실제 R1 `role` 값과 R2 정차 위치. SDD는 갓길을 명시하고 현재 [시험 설정](../../../simulation/scenarios/full.json)은 사고 차로에 둔다. | `LAB_FRONT`와 `shoulder_offset=0`은 모의 시험에서만 유지한다. |
| 비전 · AMR | TTE 기준 경계, `risk_event` 메시지 형식, 사건 번호 전달, PC 2의 WebSocket 송신 주체 | [표본](../../../tools/amr_verifier/tests/fixtures/approach.json)의 ④ 형식을 이용해 경고와 중계를 독립 시험한다. 중복 송신을 피한다. |
| AMR · 웹 | 배치 응답 누락·실패 시 정지와 복구 절차, 다음 사건으로 넘어가는 시점 | 실패·중복·다른 사건 입력의 처리와 승인 전 경고 유지를 검증한다. |

<a id="r1-arrival"></a>
### R1은 사고차 앞 어디에 서서 어느 쪽을 볼까?

**확정된 범위** · R1은 사고차 전방에 배치해 현장 인원을 확인한다. 후방 2.00 ± 0.10 m 기준은 R2에만 적용된다. R1의 전방 거리와 허용 오차는 세 팀이 함께 정한다.

**현재 Gazebo 설정** · [전체 주행 시나리오](../../../simulation/scenarios/full.json)의 `incident.front_gap=2.0`은 차량 진행축을 따라 사고차 앞단에서 R1 중심까지 잰 거리다. [시험용 계산 함수](incident_targets.py)는 R1이 사고차 중심을 바라보도록 한다. 현재는 차체 길이가 0.60 m이고 좌우 편차가 0이라 두 목표가 차량 중심에서 앞뒤로 각각 2.30 m 떨어져 있다. `front_gap`만 바꾸면 R2 목표는 그대로다.

| 협의 담당 | 후보 위치별로 확인할 내용 |
| --- | --- |
| AMR | R1이 사고 차로에서 차량 중심선에 맞춰 설지, 좌우로 얼마나 옮길지 정한다. 접근 중 최소 이격, 두 대의 배치 시간, 정차 후 위치·각도 오차를 측정한다. |
| 비전 | OAK-D 영상에서 사고차에 가려지는 영역과 화면 밖으로 벗어나는 사람을 확인한다. 실제 인원수와 인식 결과를 비교하고 `UNKNOWN` 사례를 기록해 거리와 시선 방향을 제안한다. |
| 웹·관제 | 같은 사건에서 사고 지점, R1에 보낸 `dispatch_emergency.target_pose`, 실제 정차 위치·방향을 지도에서 구분해 확인한다. 도착 오차가 합의 범위를 벗어날 때 관제에 표시할 상태와 대응을 AMR과 정한다. |

**회의에서 남길 결론** · 같은 장면에서 후보별 주행 기록과 영상을 비교해 전방 거리(m), 좌우 편차(m), 바라볼 지점, 위치·각도 허용 오차를 기록한다. 안전한 접근과 인원 확인을 함께 만족하는 위치가 없을 때의 대응도 정한다. 목표 좌표를 누가 계산하고 검증할지는 위 표의 별도 안건이다.

**관련 기준** · [시스템 설계 문서 §3~4](../../../../docs/a-m-r-시스템-설계-문서-sdd-v1-0.md) · [인터페이스 계약서](../../../../docs/interface-contract-v1.md) · [로봇 파트 구조](../../../README.md) · [실물 시험 순서](REAL_ROBOT_CHECKLIST.md)
