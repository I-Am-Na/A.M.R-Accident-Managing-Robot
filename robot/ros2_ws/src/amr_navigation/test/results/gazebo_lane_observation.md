# Gazebo 차로 인식 관찰과 R1·R2 사고 배치 시험

## 시험 범위

- 기준은 로봇 코드 4b98f60, 비전 코드 74ece0d, ROS 2 Jazzy, Gazebo robot3 단독 역할 교대다. integration/amr-v1의 전체 연동 시험은 남아 있다.
- 시험용 capture.py가 /robot3/rgbd_camera/image에서 RGB 장면을 가져오고 live.py가 640×480 BGR로 변환된 입력을 처리했다. vision_r1.road_perception.Road와 lane_lines.py가 도로·갓길 분할 및 차로 추정을 수행했다. 상태와 영상 내 표본점의 차로 번호를 live.jsonl에 기록했다.
- 모델은 SegFormer이며 배경·도로·갓길을 분할한다. 가중치 배포는 [비전 파트 안내](https://github.com/I-Am-Na/A.M.R-Accident-Managing-Robot/blob/74ece0d/vision/ros2_ws/src/vision_r1/README_road.md)를 따른다.
- 별도 시험용 bridge.py가 01·02는 3차로, 03·04는 2차로로 고정하고 더미 사고 좌표에서 목표를 계산했다. 인식 결과를 조향·목표 보정에 사용하지 않았다. 동적 통로와 위치·방향 분리 플러그인은 별도 시험용 구현이다.
- 아래 집계는 기존 시험 자료다. 이 자료만으로 같은 Gazebo 실행 환경이 설치되지는 않는다.

## 완료 20회 집계

OK는 차로 판단 가능, SEG_ONLY는 분할만 가능, UNKNOWN은 판단 보류 상태다. 각 수치는 추론 건수이며 차로 인식 정확도를 나타내지 않는다. 배치 판정에는 Gazebo 정답 기준 앞뒤 ±8 cm, 좌우 ±2 cm, 방향 ±0.12 rad 및 목표 수락 2초·정지 확인 20초 제한을 적용했다.

|회차|역할|사고 차로|OK|SEG_ONLY|UNKNOWN|배치 통과|
|---|---|---|---:|---:|---:|---:|
|01|R1|3|351|129|114|4/5|
|02|R2|3|327|118|104|4/5|
|03|R1|2|319|176|104|2/5|
|04|R2|2|308|142|111|4/5|
|합계| | |1,305|565|433|14/20|

실패 6회는 모두 좌우 오차 초과다. 기동 후 미판정 3건은 분모에서 제외했다. 완료 7회에서 전송 손실 경고가 있었다. R2 경보 명령 시험은 10/10, 금지 지도 복원은 20/20이다. 실물 01은 위치추정 불확실성으로 출발 전 종료했고 02는 미실시다.

## 다음 검토

- 인식 기반 목표 보정은 영상 좌표와 지도 좌표의 정합 및 인식 실패 시 처리 방식을 먼저 합의한다.
- 팀 순찰 노드와 배치 모듈 연결, R1 도착 보고 인계, R2 경보 해제와 복귀 연동은 별도 통합 검증이 필요하다.

## 첨부한 Gazebo 관찰 코드

- [capture.py](../gazebo/lane_observation/capture.py)는 격리된 도메인 81의 모의 로봇 전방 영상을 약 0.4초 간격으로 수집한다. RGB 입력이면 BGR로 바꾸어 /tmp/front.npz를 교체한다.
- [live.py](../gazebo/lane_observation/live.py)는 최신 장면을 640×480으로 조정하고 차로 인식 모듈을 호출한다. 인수로 로컬 모델 폴더가 필요하며 TEST_DIR/live.jsonl에 추론 상태를 남긴다. lanes 값은 고정된 네 영상 좌표의 추정값이다.
- 두 파일은 당시 시험 방식 검토용이다. 자동 실행되는 ROS 노드나 독립 실행 패키지로 설치되지 않는다. 재현하려면 별도 격리 실행기, 격리된 /tmp, POINT_ISOLATED=1, TEST_DIR과 종료 표시 파일 end, ROS 2 Jazzy, NumPy, OpenCV, PyTorch, Transformers, vision_r1 모듈 및 모델이 필요하다. 실물 토픽에는 연결하지 않는다.
