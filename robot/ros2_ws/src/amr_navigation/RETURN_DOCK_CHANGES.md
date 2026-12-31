# 복귀·도킹 로직 수정 내용

2026-12-31 기준, 사고 종료 승인 후 충전독으로 복귀하는 노드(`return_dock_node`, R1·R2 공통)에서 바뀐 로직입니다.

## 한눈에 보기

| 항목 | 수정 전 | 수정 후 |
| :--- | :--- | :--- |
| 제한 시간 | 주행과 도킹 각각 60초, 넘으면 취소하고 재시도 | **승인부터 도킹까지 전체 2분** (재시도 포함) |
| 시간 초과 보고 | `return_blocked` 또는 `dock_failed` | **`return_timeout`** |
| 승인 때 Nav2가 연결되지 않음 | 바로 실패, `return_blocked` | **승인을 보관하고 최대 5초 대기**, 연결되면 출발 |
| 켜지는 중인 Nav2가 주행을 거절함 | 바로 재시도까지 쓰고 실패 | **0.5초마다 다시 요청** (같은 5초 안에서) |
| 5초 안에 Nav2가 준비되지 않음 | `return_blocked` | **`nav_unavailable`** |

## 현재 동작

1. 관제가 종료를 승인하면(`return_dock`) 사건 번호, 충전독 좌표, 현재 위치를 확인하고 `ACCEPTED`를 보냅니다.
2. Nav2가 준비되어 있으면 바로 출발합니다. 아니면 최대 5초 기다립니다.
3. 충전독 앞에 도착하면 도킹하고, 도킹이 확인되면 `ARRIVED`를 보냅니다.
4. Nav2가 갈 수 없다고 하거나 도킹에 실패하면 한 번 재시도합니다.
5. 재시도도 실패하거나 승인 후 2분이 지나면 **그 자리에 멈추고** `FAILED`와 이유를 관제에 보냅니다.
6. 관제가 다시 승인하면 바로 출발하고 2분을 새로 셉니다.

도킹에 실패해도 비상정지(`SAFE_HOLD`)로 잠그지 않습니다. 스스로 다시 출발하거나 순찰을 시작하지도 않습니다.

## 관제가 받는 실패 이유

| `detail` | 뜻 | 관제가 할 일 |
| :--- | :--- | :--- |
| `return_timeout` **(추가)** | 2분 안에 도킹하지 못함 | 위치와 영상으로 원인을 확인하고 다시 승인 |
| `nav_unavailable` **(추가)** | Nav2가 준비되지 않아 출발하지 못함 | Nav2를 확인하고 다시 승인 |
| `return_blocked` | Nav2가 갈 수 없다고 두 번 판단함 | 장애물을 치우고 다시 승인 |
| `dock_failed` | 충전독 앞까지 갔지만 도킹에 실패함 | 충전독과 로봇 위치 확인 |
| `event_mismatch` | 승인한 사건 번호가 다름 | 사건 번호 확인 |
| `localization_unknown` | 로봇이 자기 위치를 모름 | 초기 위치 다시 설정 |
| `dock_pose_unset` | 충전독 좌표가 설정되지 않음 | 설정 파일에 좌표 입력 |
| `safe_hold` | 관제가 정지를 누름 | 복구 승인 후 다시 종료 승인 |
| `new_emergency` | 복귀 중 새 사고가 발생함 | 새 사고 대응 |

`return_timeout` 메시지 예시입니다. 형식은 계약서의 `mission_ack` 그대로입니다.

```json
{ "type": "mission_ack", "event_id": "EVT-20261230-001", "robot_id": "R1",
  "mission": "RETURN_DOCK", "status": "FAILED", "detail": "return_timeout",
  "timestamp": "2026-12-30T11:37:00.000+09:00" }
```

## 바꾼 이유

- **전체 2분**: 60초마다 취소하면 느리게라도 가고 있는 로봇까지 실패로 처리합니다. 시험에서 정상 복귀가 58초까지 걸린 적이 있습니다. 위치만으로는 "가는 중"과 "못 가는 중"을 구분하기 어려워 시간 제한은 남겼습니다.
- **Nav2 대기**: 승인은 한 번만 오므로 받아 두지 않으면 사라집니다. Nav2를 찾는 데 0.2~2.4초가 걸렸습니다.
- **5초까지만 대기**: 계속 기다리면 한참 뒤 Nav2가 켜졌을 때 로봇이 갑자기 출발할 수 있습니다.
- **실패 이유 분리**: 길 막힘, 시간 초과, Nav2 문제는 관제가 할 일이 서로 다릅니다.

## 설정값

`config/r1_return_dock.yaml`, `config/r2_return_dock.yaml`에서 바꿀 수 있습니다.

| 이름 | 값 | 비고 |
| :--- | :--- | :--- |
| `return_timeout_sec` | 120초 | 새로 추가 (`step_timeout_sec` 60초는 삭제) |
| `nav_wait_sec` | 5초 | 새로 추가, 임시값 |
| `max_retries` | 1회 | 그대로, 임시값 |
| `dock_approach_pose` | 비어 있음 | **입력하기 전에는 복귀를 거절함** |

## 확인 결과

- 단위·통신 테스트 55개(대피 유도 포함)와 Gazebo 시험 4개가 모두 통과했습니다.
- Gazebo에서 충전독 앞을 막으면 120.1초 뒤 `return_timeout`을 보내고 멈췄습니다.
- 실제 로봇에서는 아직 시험하지 않았고, 도킹은 위치만 확인하는 시험용 서버로 대신했습니다.

## 팀에서 정하거나 해야 할 일

- [ ] **문서**: 2분 제한, 재시도 1회, 실패 이유 목록을 SDD와 계약서에 추가
- [ ] **문서**: 막힘은 `SAFE_HOLD` 조건으로 적혀 있음(SDD 137줄, SRD 122줄). 복귀 중 길 막힘은 제외한다고 명시
- [ ] **웹**: `RETURN_DOCK`의 `FAILED`를 받으면 로봇과 이유를 담당자 화면에 표시
- [ ] **통신**: 로봇과 PC 3를 잇는 `amr_bridge` 구현. 없으면 실패 보고가 관제에 도착하지 않음
- [ ] **주행**: `return_dock`을 이 노드와 `patrol_and_deploy_node.py` 중 어느 쪽이 처리할지 결정
- [ ] **주행**: R1·R2의 충전독 앞 좌표 측정
- [ ] **공통**: 실제 로봇의 토픽은 `/robot3/...`인데 계약서와 코드에는 `/robot3`이 없음. 맞출 방법 결정

## 관련 파일

- 판단 로직: [return_dock_core.py](amr_navigation/return_dock_core.py)
- ROS 통신: [return_dock_node.py](amr_navigation/return_dock_node.py)
- 흐름도: [return_to_patrol_flowchart.png](../../../flowcharts/return_to_patrol_flowchart.png)
- 시험 기록: [test/README.md](test/README.md)
- 문제 원인 분석: [test/TROUBLESHOOTING.md](test/TROUBLESHOOTING.md)
