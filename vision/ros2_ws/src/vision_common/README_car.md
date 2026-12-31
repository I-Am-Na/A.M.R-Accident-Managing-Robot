# 차량·사람 탐지와 추적 (metric_tracks) 사용법

로봇 카메라 영상에서 **일반 차, 사고 차, 뒤집힌 차, 사람**을 찾아 번호를 붙여 내보냅니다. R1과 R2가 함께 씁니다.
RT-DETRv2-S로 찾고 ByteTrack으로 추적합니다. 로봇을 움직이는 명령은 내지 않습니다.

> **아직 확정 모델이 아닙니다.** 추가 사진으로 다시 학습할 예정이고, 그때 모델 파일만 바꾸면 됩니다.

## 1. 준비 (처음 한 번)

1. **학습된 모델 받기**: Git에 올리지 않으므로 Superthread의 **"Vision model 파일"** 페이지에서 `vehicle_rtdetr_model.zip`을 내려받아, 저장소 맨 위 폴더로 옮긴 뒤 풉니다.

   ```bash
   unzip vehicle_rtdetr_model.zip -d vision/models
   ```

   `vision/models/vehicle_rtdetr/` 안에 `config.json`과 `model.safetensors`가 **둘 다** 있어야 합니다.
   이 파일은 커밋하지 마세요. `.safetensors`는 자동으로 막히지 않으니 `git add .` 대신 파일을 골라 추가하세요.

2. **설치**: PyTorch와 torchvision을 그래픽카드에 맞게 먼저 설치한 뒤 실행합니다.

   ```bash
   pip install "transformers>=5" "ultralytics>=8.4,<9" "lap>=0.5" opencv-python numpy
   ```

## 2. 실행

로봇에 연결되는 터미널에서, 저장소 맨 위 폴더에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
export PYTHONPATH=vision/ros2_ws/src/vision_common:$PYTHONPATH
```

**R1 (로봇 3)**

```bash
python3 -m vision_common.vehicle_detection_node --ros-args --params-file vision/configs/vehicle_detection.yaml
```

**R2 (로봇 11)**

```bash
python3 -m vision_common.vehicle_detection_node --ros-args --params-file vision/configs/vehicle_detection.yaml -p robot_id:=R2 -p camera_topic:=/robot11/oakd/rgb/image_raw/compressed -p output_topic:=/robot2/vision/metric_tracks
```

다른 터미널에서 결과를 봅니다.

```bash
ros2 topic echo /robot1/vision/metric_tracks --field data --full-length
```

로봇 없이 녹화 파일로 볼 때는 `ros2 bag play 폴더 --clock`으로 재생하고, 실행 명령 끝에 `-p use_sim_time:=true`를 붙입니다.

## 3. 결과 읽기

> 형식은 계약서에서 "팀 합의" 항목이라 **임시**입니다 (`std_msgs/String`에 JSON).

| 항목 | 뜻 |
|---|---|
| `valid` | `false`이면 `tracks`가 비어 있어도 "아무것도 없음"이 아니라 **"모름"**입니다 |
| `reason` | `ok`, `image_size`(640x480이 아님), `image_late`(1초 넘게 늦음), `no_image`(영상이 안 옴) |
| `tracks` | 찾은 물체 목록 |
| `source_stamp`, `latency_ms` | 영상을 찍은 시각(초), 결과가 나올 때까지 걸린 시간 |

`tracks`의 물체 하나

| 항목 | 뜻 |
|---|---|
| `track_id` | 같은 물체에 붙는 번호. 막 나타난 물체는 `null` |
| `class` | `vehicle` 일반 차, `vehicle_crash` 사고 차, `vehicle_rollover` 뒤집힌 차, `person` 사람 |
| `confidence` | 확신 0~1 |
| `box` | 네모 `[x1, y1, x2, y2]`. 화면 좌표(px)이고 왼쪽 위가 `(0, 0)` |
| `position_m` | 실제 위치(m). **아직 계산하지 않아 항상 `null`** |

차가 몇 차로인지는 `road_observation`의 `regions`와 함께 보면 됩니다 (`vision_r1/README_road.md`).

## 4. 지금 성능

학습에 쓰지 않은 사진 300장(3차로 쪽, 멈춘 차)에서 잰 값입니다.

| 종류 | 찾은 비율 |
|---|---|
| 일반 차 | 95% |
| 사고 차 | 84% |
| 뒤집힌 차 | 100% |
| 사람 | 97% |

## 5. 아직 안 되는 것

- **사고 확정**: 한 장의 결과만 줍니다. 가까이 있는 정상 차를 사고 차로 볼 때가 있으니, 여러 장을 모아 판단하기 전에는 `incident_detected`로 바로 보내지 마세요.
- **벽 너머 실제 사람**: 트랙 밖에 있는 사람도 `person`으로 찾습니다. 인원을 셀 때는 발 위치가 도로나 갓길 안인지 `road_observation`의 `regions`로 걸러야 합니다.
- **실제 위치와 속도**: 거리(m), TTC는 계산하지 않습니다.
- **많이 가려진 차**: 못 찾을 때가 있습니다.
- **2차로 쪽 도로**: 학습 사진이 없어 확인하지 못했습니다.
- 실제 로봇 실시간 시험은 아직입니다. 녹화 영상으로 확인했습니다.

## 6. 자동 시험

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest vision/tests/test_vehicle_detection.py
```
