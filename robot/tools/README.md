# AMR 개발 도구

비상 배치와 R2 경고 시험을 반복 실행하고, 회차별 측정값을 기준과 비교해 보고서로 남깁니다. 시험할 도로·차량·시나리오는 [Gazebo 시뮬레이션](../simulation/README.md)에서 설명합니다.

## 실행하기

저장소 루트에서 실행합니다. 웹의 **시험 시작**은 로컬 Gazebo만 기동합니다. 이전에 따로 배포한 `AMR_Verifier`는 배포 당시의 코드가 들어 있으므로 현재 브랜치를 검증할 때는 아래 경로를 사용합니다.

```bash
# 새 환경에서 최초 한 번만 실행합니다.
/usr/bin/python3 -m pip install --target robot/simulation/.deps -r robot/simulation/requirements.txt

# 웹 화면을 열고 시나리오를 선택합니다.
bash robot/tools/amr_verifier/start.sh

# 터미널에서 전체 주행 1회와 후방 단독 시험 4회를 실행합니다.
bash robot/tools/amr_verifier/start.sh run --cases full approach fast brake adjacent

# 전체 주행만 2회 반복하고 영상도 저장합니다.
bash robot/tools/amr_verifier/start.sh run --cases full --repeat 2 --record
```

[로컬 검증 화면](http://127.0.0.1:8765)에서 회차를 선택해 목표와 도착 좌표, TTC 그래프, 경고 전환 시각과 판정을 확인합니다. 기본 실행은 화면과 소리를 끕니다. Gazebo 창과 PC 소리는 웹의 체크박스 또는 `run --gui`로 켭니다. 한 번에 한 세션만 실행하세요. 웹을 종료하려면 해당 터미널에서 Ctrl+C를 누릅니다.

### 필요한 환경

Ubuntu 24.04, Python 3.12, ROS 2 Jazzy, Nav2, Gazebo Harmonic을 사용합니다. `nav2_minimal_tb4_description`, `ros_gz_bridge`, `robot_state_publisher`, `xacro`, `irobot_create_msgs`, `message_filters`, NumPy, OpenCV와 PyYAML이 필요합니다. 영상 변환에는 Pillow, Noto Sans CJK와 ffmpeg가 필요합니다. ffmpeg 위치가 기본 경로와 다르면 `FFMPEG` 환경 변수에 실행 파일 경로를 지정합니다.

모의 관제 전용 `127.0.0.1:8000`을 사용하는 다른 실행이 있으면 먼저 종료합니다. WebSocket 의존성은 `robot/simulation/.deps/`에만 설치합니다. 로봇 제어 코드에서 이 패키지를 가져오지 않습니다.

## 기동 문제 진단

**상태 진단 기록**을 켜고 **전체 주행**을 시작하면 R1·R2를 각각 관측합니다. 후방 단독 시험은 Nav2를 기동하지 않으므로 R2의 부저 명령, 모의 관제 연결과 PC 부하만 봅니다. 시험 중에는 최근 60개 표본, 종료 후에는 선택한 회차의 전체 기록을 표시합니다. 기존 이력에는 진단 자료가 없을 수 있습니다.

| 확인 순서 | 관측값 | 해석 |
| --- | --- | --- |
| 1. 기동 | 관리자 노드 발견, 8개 노드별 Lifecycle, Nav2 목표 서비스 | 미발견이면 도메인과 Discovery 설정, 실행 로그를 먼저 확인합니다. `inactive`는 아직 활성화되지 않은 상태입니다. 상태 막대에 마우스를 올리면 구간을 확인할 수 있습니다. |
| 2. 위치 추정 | 초기 자세 메시지와 AMCL 위치 수신 이력, 최근 1초간 `map → odom`, `odom → base_link` 또는 `odom → base_footprint` 수신 | 중간에 접속하면 일회성 초기 자세를 놓칠 수 있습니다. 정차 시 AMCL 위치 갱신이 드물 수 있습니다. TF 표시는 해당 프레임 쌍을 수신했다는 뜻이며 정렬 정확도를 보증하지 않습니다. |
| 3. 통신 | 토픽별 수신 Hz, 마지막 수신 경과, 구간 내 최대 공백, 관제 연결 | `/scan`·`/odom` 미수신과 500 ms 초과 공백은 진단용 강조입니다. 계약 §1.3의 `telemetry` 타임아웃과 별개입니다. 모의 WS는 서버의 연결·종료 기록을 봅니다. 실기에서는 선택한 PC 3의 8000번 TCP 연결만 확인합니다. |
| 4. 부하 | PC 전체 CPU·RAM·GPU, 관측기 CPU·RSS, 네트워크 수신·송신·드롭 | CPU 전체는 모든 논리 코어 합계 기준, 관측기 CPU는 코어 하나를 100%로 봅니다. RSS에는 공유 메모리도 포함됩니다. 네트워크는 루프백 등 전체 인터페이스 합계입니다. 동일 PC의 두 그래프를 더하지 마세요. |

관측기는 담당 PC에서 별도 프로세스(우선순위 nice +8)로 실행됩니다. 상태 전이를 구독하고 약 3초마다 노드별 `GetState`를 비동기 요청합니다. 센서는 BEST_EFFORT로 받고 영상은 구독하지 않습니다. 원본 스캔은 저장하지 않습니다. 단조 시계 기준 1초 단위로 집계하므로 짧은 전이는 기록 사이에서 지나갈 수 있습니다. 표본이 3초 넘게 갱신되지 않으면 화면에 표시합니다. 실시간 안전 제어나 주행 합격 판정을 담당하지 않습니다.

### 실기 담당 PC에서 사용하기

시스템 Python에 `psutil`(Ubuntu 패키지 `python3-psutil`)이 필요합니다. NVIDIA NVML이 없으면 GPU 0은 미측정입니다. PC 1 또는 PC 2의 ROS 환경에서 웹을 띄워 두고, 같은 PC의 다른 터미널에서 자신의 역할 한 개만 실행합니다. PC 3에는 ROS를 연결하지 않습니다.

```bash
# PC 1 (ROS_DOMAIN_ID=3)에서 Nav2 기동 전부터 120초 관측
bash robot/tools/amr_verifier/start.sh monitor R1 --seconds 120
# PC 2 (ROS_DOMAIN_ID=4)에서 선택적으로 로봇·관제 IPv4도 지정
bash robot/tools/amr_verifier/start.sh monitor R2 --seconds 120 --peer "$ROBOT_IP" --pc3 "$PC3_IP"
```

`--peer`는 해당 로봇 IP로 초당 최대 한 번 ICMP 요청을 보내 왕복 시간과 누적 무응답률을 잽니다. ping 실행이 거절되면 권한 안내를 표시하고 요청을 멈춥니다. 실기에서는 마지막 `/odom` 헤더 시각부터 수신까지의 차이도 기록합니다. 이 값은 처리 시간과 시계 오차를 포함하므로 두 장치의 NTP 동기화를 확인하세요. DDS 손실률이나 단방향 지연과 구분합니다. `--pc3`는 이미 열린 TCP 연결을 조회합니다. WebSocket 인증 및 heartbeat 전달은 실제 관제 로그로 대조해야 합니다. 실제 로봇의 센서 통신 부하와 무선 지연은 현장에서 별도 비교하세요.

### 기록과 성능 비교

- 회차 폴더의 `health_R1.csv`·`health_R2.csv`와 동명 JSONL에 UTC 시각과 초 단위 표본을 남깁니다. 세션의 `index.html`에서 그래프와 표를 다시 열 수 있습니다. 관측기가 실패하면 회차의 `health.log`와 누락 안내를 확인합니다.
- `metrics.csv`의 `monitor`는 진단 사용 여부, `host_pct`는 기동부터 정리까지 호스트 CPU 평균, `wall_s`는 영상 변환을 제외한 실제 경과 시간입니다. `deploy_s`는 시뮬레이션 시간입니다. `R1_active_s`·`R2_active_s`는 관측 시작 후 8개 노드 모두 활성으로 처음 관측된 시점입니다.
- 웹의 **상태 진단 기록**을 끄거나 CLI에 `--no-monitor`를 주면 새 관측기를 실행하지 않습니다. 기존 검증기는 두 조건 모두 작동합니다. 같은 화면·녹화 설정으로 OFF와 ON을 번갈아 실행하고 배치 시간, 위치 오차, 중계 지연, 전체 CPU와 실제 경과 시간을 비교하세요.

## 결과 확인

결과는 `robot/tools/amr_verifier/results/<실행 폴더>/`에 저장됩니다. `index.html`은 보고서, `metrics.csv`는 회차별 수치, `summary.csv`는 시나리오별 표본 수·평균·최솟값·최댓값·P95, `report.json`은 판정 상세입니다. 재판정한 과거 기록은 새 주행 횟수와 구분합니다.

## 판정 해석

- **PASS**는 필수 항목을 모두 충족한 경우입니다. **FAIL**은 측정값이나 동작이 기준을 벗어난 경우입니다.
- **미검증**은 필요한 근거가 빠진 경우입니다. **ERROR**는 실행이나 자료 처리에 문제가 생긴 경우로, 해당 회차의 로그를 확인합니다.
- 대표 기준은 두 대 배치 20초 이내, R2 후방 거리 2.00 ± 0.10 m, 위험 신호의 관제 경유 전달 0.5초 이내입니다. 항목별 범위는 [시스템 설계 문서 §4](../../docs/a-m-r-시스템-설계-문서-sdd-v1-0.md)와 [인터페이스 계약서](../../docs/interface-contract-v1.md)를 참고합니다.
- 같은 PC에서 측정한 모의 중계 시간과 실제 무선망 지연은 구분합니다. 부저 검사는 `/cmd_audio` 명령을 확인하며 실제 음량은 별도 측정이 필요합니다.

개발용 목표점 허용 오차는 15 cm, 승인 후 관찰 시간은 최소 3초입니다. 모의 부저 시험에서는 발행 주기 0.65초에 여유를 둔 0.75초 이내 간격도 확인합니다. 이 시험은 배치·후방 경고에 한정되며 1단계 시스템 전체의 통과 여부를 결정하지 않습니다.

## 실물 기록 분석

`collect`는 PC1과 PC2에서 ROS 2 메시지를 구독해 기록합니다. 주행이나 경고 명령을 발행하지 않습니다. 같은 사건의 R1·R2 기록을 모아 `field`로 분석합니다. PC3는 ROS 2에 연결하지 않습니다.

실물 시험 전에는 토픽 이름과 메시지 형식을 확인합니다. 위치 오차에는 독립 실측값, PC 간 지연에는 시계 동기화와 관제 송수신 기록이 필요합니다. 실물 주행 검증은 아직 진행하지 않았습니다.

### 수집과 분석 예시

각 PC에서 [예제 설정](amr_verifier/field.example.json)을 `field.json`으로 복사합니다. `event_id`를 시험 사건 번호에 맞추고 AMCL·주행계·Nav2 액션 상태·R2 부저의 실제 이름을 확인합니다. 실물에서 배치·응답·위험·승인 이벤트는 WS 기록으로 별도 대조합니다. 이 ROS 수집만으로는 전체 사건의 성공을 판정할 수 없습니다. 한 폴더에 한 사건만 기록합니다. 순찰 시작 전부터 종료 승인 후 최소 4초까지 수집하세요. 기존 파일을 덮어쓰지 않으므로 새 시험은 폴더를 바꿉니다.

```bash
cd robot/tools/amr_verifier
cp -n field.example.json field.json
# 설정을 수정한 뒤 각 PC의 기존 ROS 터미널에서 해당 명령만 실행합니다.
# PC 1 · 도메인 3
bash start.sh collect captures/evt01 R1 --config field.json --seconds 120
# PC 2 · 도메인 4
bash start.sh collect captures/evt01 R2 --config field.json --seconds 120
# 분석 PC에서 두 JSONL을 같은 폴더에 모은 후 실행합니다.
bash start.sh field captures/evt01 --config field.json
```

- `measured_xy_m`에 외부에서 측정한 로봇별 [x, y]를 입력합니다. `car`에는 사고차 중심 x, y, 진행각 yaw와 길이 length를 같은 지도 기준으로 넣습니다. 단위는 m와 rad입니다. `min_clearance_m`에는 주행 중 측정한 최소 이격을 넣습니다. AMCL 추정치는 참고용입니다.
- PC 간 시계 동기화가 확인된 경우에만 `clocks_synced`를 true로 두고 `incident_utc_s`에 감지 시각을 유닉스 초로 입력합니다.
- 관제 기록은 자동 수집하지 않습니다. `relay_trace`에 관제 수신·송신 및 R1 수신 원문을 각각 `pc3_received`, `pc3_forwarded`, `r1_received`로 넣습니다. `frame_utc_s`, `sent_utc_s`, `r1_utc_s`에는 처리 시작·전송·수신 시각을 유닉스 초로 넣습니다. 정차·옆 차로 시험에서 신호 0건을 확인할 때는 구독이 정상임을 검증한 뒤 `signal_channel_verified`를 true로 둡니다.
- 실물의 사이렌 전환 시간은 R2 신호 수신부터 첫 긴급 명령까지 측정합니다. 모의 시험은 센서 프레임 처리 시작부터 측정합니다.

## amr_verifier 구성

| 파일 | 역할 |
| --- | --- |
| `verify.py` | 명령행 진입점과 로컬 웹 서버 |
| `dashboard.html` | 시나리오 선택, 진행 상황, 회차별 수치와 그래프 표시 |
| `runner.py` | Gazebo 시험 시작·중단과 반복 실행 |
| `health.py` | 노드 활성화, 센서·통신, PC 부하를 읽기 전용으로 관측 |
| `field.py` | 로봇별 ROS 2 기록 수집과 사건별 결합 |
| `scoring.py` | Gazebo와 실물 기록의 공통 지표 계산 및 판정 |
| `report.py` | 통계 집계와 HTML·CSV·JSON 보고서 작성 |

## 회귀 검사

저장소 루트에서 아래 명령을 실행합니다. 검증기 테스트는 `tests/fixtures/`의 축약된 모의 자료를 임시 폴더에 복원합니다. 실행 결과와 실기 기록, 로컬 설정은 Git에서 제외합니다.

```bash
/usr/bin/python3 -B -m pytest -q robot/tools/amr_verifier/tests
source /opt/ros/jazzy/setup.bash
(cd robot/ros2_ws/src/amr_navigation && /usr/bin/python3 -B -m pytest -q test)
```
