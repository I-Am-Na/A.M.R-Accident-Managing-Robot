# 시험 결과 모음 (2026-12-31)

시험 방법과 해석은 [테스트 기록](../README.md), 문제 분석은 [TROUBLESHOOTING.md](../TROUBLESHOOTING.md)에 있습니다.

## 한눈에 보기

| 시험 | 결과 | 자료 |
| :--- | :--- | :--- |
| 단위·ROS 통신 시험 | 55개 모두 통과 (대피 유도 27, 복귀·도킹 28) | [표](unit/unit_tests.csv), [실행 출력](unit/unit_tests.txt) |
| Gazebo 전체 시험 | 4개 모두 통과 | [장면](gazebo_4tests.png), 아래 영상 |
| Gazebo 반복 복귀 (최종 설정) | 12회 모두 도착, 12.6~15.0초 | [표](return_repeat.csv) |
| Gazebo 옆 목표 (최종 설정) | 14회 모두 도착, 4.8~19.3초 | [표](side_goal.csv), [장면](gazebo_before_after.png) |
| **실제 로봇 복귀·도킹** | **1회 시도, 1회 성공, 35초** | [표](real_robot/return_dock.csv), [로그](real_robot/2026-12-31_return_dock.log), [라이다와 지도](real_robot/lidar_vs_map.png) |

표에는 채택하지 않은 설정의 결과도 들어 있습니다. 가제보의 `docked`는 시험용 서버의 응답이며, 실제 충전독 결합은 실제 로봇 시험에서만 확인했습니다.

## 영상 (Gazebo)

| 파일 | 내용 |
| :--- | :--- |
| [0_before_after.webm](0_before_after.webm) | 옆 47cm 목표. 왼쪽은 고치기 전(멈춤), 오른쪽은 고친 후(14.8초에 도착) |
| [1_normal_return.webm](1_normal_return.webm) | 종료 승인 후 복귀 |
| [2_wrong_event.webm](2_wrong_event.webm) | 다른 사건의 승인. 출발하지 않음 |
| [3_safe_hold.webm](3_safe_hold.webm) | 복귀 중 긴급 정지 후 재승인 |
| [4_blocked.webm](4_blocked.webm) | 길 막힘. 2분 뒤 `return_timeout` (4배속) |

실제 로봇 영상은 없습니다.

## 실제 로봇 시험 조건

- 로봇 `robot3`(R1), 지도 `AMR_Map`, Nav2 기본 제어기 DWB. Gazebo에서 고친 MPPI 설정과는 무관합니다.
- 충전독 앞 좌표(map): `[-0.59, 0.04, -0.12]`. 실행할 때 직접 넣었고 `config/r1_return_dock.yaml`에는 저장하지 않았습니다.
- 약 1.5m 주행 13초, 도킹 22초. 긴급 정지 잠금 중에 온 승인 2번은 출발하지 않고 거절했습니다.
- 확인하지 않은 것: 반복 성공률, 주행 중 긴급 정지, 길 막힘, 두 로봇 동시 복귀

## 원본 로그

`raw/`에 Gazebo 시험의 원본 출력과 위치 기록이 있습니다. 파일 이름의 `default`는 기본 설정, `final`은 최종 설정입니다.
