# 도로·갓길·차로 인식 (road_observation) 사용법

로봇 카메라 영상으로 **도로와 갓길, 차로의 영역**을 알아내 `/robot1/vision/road_observation`으로 내보냅니다.
로봇을 움직이는 명령은 내지 않습니다.

## 1. 준비 (처음 한 번)

1. **학습된 모델 받기**: Git에 올리지 않으므로 Superthread의 **"Vision model 파일"** 페이지에서 `road_seg_model.zip`을 내려받아, 저장소 맨 위 폴더로 옮긴 뒤 풉니다.

   ```bash
   unzip -o road_seg_model.zip -d vision/models
   ```

   `vision/models/road_seg/` 안에 `config.json`과 `model.safetensors`가 **둘 다** 있어야 합니다.
   **이미 쓰고 있다면** 같은 명령으로 덮어쓰고 노드를 다시 켜면 됩니다. 코드와 입력(640x480)은 그대로입니다.
   2027-01-02 모델인지 확인하려면 `sha256sum vision/models/road_seg/model.safetensors`의 앞 8자리가 `495c05db`인지 봅니다 (이전 모델은 `0ec0132e`).

   이 파일은 커밋하지 마세요. `.safetensors`는 자동으로 막히지 않으니 `git add .` 대신 파일을 골라 추가하세요.

2. **설치**: PyTorch를 그래픽카드에 맞게 먼저 설치한 뒤 실행합니다.

   ```bash
   pip install "transformers>=5" opencv-python numpy
   ```

3. **설정 확인**: `vision/configs/road_observation.yaml`
   - `camera_topic`: 기본은 로봇 3(R1)입니다. 다른 로봇이면 이름을 바꿉니다.
   - `weights`: 모델 폴더 위치입니다.

## 2. 실행

로봇에 연결되는 터미널에서, 저장소 맨 위 폴더에서 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
PYTHONPATH=vision/ros2_ws/src/vision_r1:$PYTHONPATH python3 -m vision_r1.road_observation_node --ros-args --params-file vision/configs/road_observation.yaml
```

다른 터미널에서 결과를 봅니다.

```bash
ros2 topic echo /robot1/vision/road_observation --field data --full-length
```

로봇 없이 녹화 파일로 볼 때는 `ros2 bag play 폴더 --clock`으로 재생하고, 실행 명령 끝에 `-p use_sim_time:=true`를 붙입니다.

## 3. 결과 읽기

> 형식은 계약서에서 "팀 합의" 항목이라 **임시**입니다 (`std_msgs/String`에 JSON).

| 항목 | 뜻 |
|---|---|
| `valid` | `true`일 때만 도로와 갓길 결과를 믿으세요 |
| `lane_count` | 이 구간의 차로 수(2 또는 3). 확실하지 않으면 `null` |
| `road_visible`, `shoulder_visible` | 화면에 도로, 갓길이 보이는지 |
| `reason` | 아래 표 |
| `regions` | 영역 이름마다 꼭짓점 `[[x, y], ...]`. 화면 좌표(px)이고 왼쪽 위가 `(0, 0)` |
| `image_size` | 좌표의 기준이 되는 화면 크기 `[640, 480]` |
| `source_stamp`, `latency_ms` | 영상을 찍은 시각(초), 결과가 나올 때까지 걸린 시간 |

| `reason` | 뜻 | 할 일 |
|---|---|---|
| `ok` | 도로, 갓길, 차로 모두 확실함 | |
| `lane_unknown` | 도로와 갓길만 확실함. 모퉁이, 교차로, 켠 직후에는 정상 | |
| `floor_unclear` | 벽만 보이거나 판단이 엇갈림 | |
| `image_size` | 카메라가 640x480이 아님 | 로봇을 다시 켜면 704x704로 돌아가니 640x480으로 맞추기 |
| `image_late` | 영상이 0.5초 넘게 늦게 옴 | 네트워크와 시각 동기화 확인 |
| `no_image` | 영상이 안 옴 | `camera_topic`과 `ROS_DOMAIN_ID` 확인 |

### `regions` (차로·갓길 영역)

| 이름 | 뜻 |
|---|---|
| `lane_1`, `lane_2`, `lane_3` | 차로 영역. `lane_1`이 가운데 벽 쪽. 차에 가려진 바닥도 포함. `lane_count`가 `null`이면 없음 |
| `road`, `shoulder` | 실제로 보이는 도로와 갓길 중 가장 큰 덩어리 |

**지도 좌표(m)가 아니라 화면 좌표입니다.**

탐지한 차가 몇 차로인지는, 네모의 **아래변 가운데에서 네모 높이의 15%만큼 위의 점**이 어느 `lane_*` 안에 있는지로 정합니다.
아래변은 카메라와 가까운 쪽 옆면이라 그대로 쓰면 옆 차로로 나올 수 있습니다.
(3차로 구간 라벨 1,001개에서 아래변 그대로 87%, 15% 위 99% 일치)

```python
x, y = (x1 + x2) / 2, y2 - 0.15 * (y2 - y1)
lane = next((n for n, p in msg["regions"].items() if n.startswith("lane_")
             and cv2.pointPolygonTest(np.array(p), (x, y), False) >= 0), None)
```

다른 차에 많이 가려진 차는 바닥에 닿은 곳이 안 보이므로 믿지 마세요.

## 4. 되는 것과 안 되는 것

- 3차로, 2차로 직선: 도로, 갓길, 차로를 구분합니다. 로봇 주행 녹화 2개의 직선에서 차로 수를 틀린 적은 없고, 36%는 모른다고 했습니다.
- 모퉁이, 교차로: 도로와 갓길만 구분합니다.
- 차가 점선을 거의 다 가리면 차로를 모른다고 합니다.
- 사고 차와 사람은 찾지 않습니다.
- 우리 트랙(갈색 벽, 빨간 갓길 선, 흰 점선)과 현재 카메라 높이에 맞춘 값을 씁니다. 바뀌면 `lane_lines.py`의 값을 다시 재야 합니다.
- 녹화 영상으로 확인했고, 실제 로봇 실시간 시험은 아직입니다.

## 5. 자동 시험

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest vision/tests/test_road_observation.py
```

## 6. 모델 정보 (2027-01-02)

SegFormer-B0입니다. SegFormer-B1, DeepLabV3-MobileNetV3와 같은 사진과 조건으로 비교해 골랐습니다.
햇빛이 비친 바닥, 모퉁이, 짧은 길 사진을 더해 다시 학습했습니다.

| 시험 사진 (학습에 쓰지 않음) | 도로 IoU | 갓길 IoU |
|---|---|---|
| 기존 20장 | 0.980 | 0.994 |
| 새로 찍은 42장 | 0.972 (이전 모델 0.966) | 0.987 (이전 모델 0.981) |
