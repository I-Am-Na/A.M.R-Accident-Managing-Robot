"""
===============================================================================
[파일 역할]    카메라 영상에서 빨간 갓길 선을 찾고, 로봇 왼쪽에 있는지 판정하고,
               왼쪽 선까지의 실제 거리와 방향을 잰다. 모델이 나눈 도로/갓길 경계로도 잰다.
[소속 파트]    robot
[핵심 로직]    1) ROS 영상 -> BGR 변환 -> 2) 빨간색 중 가늘고 긴 모양만 선으로 인정
               -> 3) 왼쪽 아래에서 앞쪽으로 뻗은 선인지 판정
               -> 4) 선의 픽셀을 바닥 좌표로 바꿔 직선을 맞춤
[입출력 계약]  - Input : sensor_msgs CompressedImage 또는 Image(rgb8/bgr8)
                         도로/갓길 확률 배열(road_seg.py)
               - Output: 윤곽선 목록, bool, (거리 m, 방향 rad) (토픽 발행 없음)
[의존성/참고]  OpenCV, road_seg.py, patrol_and_deploy_node.py, line_tracker_node.py,
               scripts/view_red_line.py
===============================================================================
"""

import math

import cv2
import numpy as np
from sensor_msgs.msg import CompressedImage

from amr_navigation.road_seg import ROAD, SHOULDER

# 짧은 빨간 얼룩을 걸러내는 최소 길이. 영상 너비에 대한 비율이다(640px에서 60px).
MIN_LENGTH = 0.09
# 면적 / 길이^2. 꽉 찬 물체는 1에 가깝고 선은 0에 가깝다. 'ㄱ'자 모서리 선도 통과한다.
MAX_FILL = 0.2
# 화면에서 선의 기울기(세로/가로) 최솟값. 앞을 가로지르는 선은 거의 수평이라 걸러진다.
MIN_SLOPE = 0.3
# 거리를 잴 때 쓰는 앞쪽 범위(m). 더 멀면 1픽셀 차이가 3cm를 넘어 부정확하다.
MEASURE_RANGE = (0.35, 1.6)
# 이보다 왼쪽으로 먼 선(m)은 갓길 선이 아니다. 갓길 폭이 60cm다.
MEASURE_LEFT = 0.9
# 로봇이 덜 돌거나 더 돌면 선이 비스듬히 보인다. 이 각도(rad)까지는 왼쪽 선으로 인정한다.
# 45도를 넘으면 앞을 가로지르는 선과 구분할 수 없다.
MEASURE_ANGLE = math.radians(42)
# 직선을 맞추려면 앞뒤로 이만큼(m) 이어진 선이 필요하다. 짧으면 방향이 부정확하다.
MEASURE_SPAN = 0.4
# 직선에서 이만큼(m) 벗어난 점은 모서리의 꺾인 부분이나 잡음으로 보고 뺀다.
FIT_TOLERANCE = 0.01
# 모델의 경계는 테이프의 갓길 쪽 가장자리에 생긴다. 폭 2cm 테이프의 절반만큼 더해야 지도에
# 적힌 선의 가운데까지의 거리가 된다.
HALF_TAPE = 0.01
# 경계에서 양옆으로 이만큼(px) 떨어진 곳의 확률이 이 값을 넘어야 모델의 경계를 믿는다. 선이 거의
# 안 보이면 모델이 경계를 어림해 30cm까지 틀리는데, 그때는 이 확률이 낮다(Gazebo에서 측정).
EDGE_MARGIN = 12
EDGE_CONFIDENCE = 0.9


def to_bgr(msg):
    """영상 메시지를 BGR 배열로 바꾼다. 깨진 프레임이나 모르는 형식이면 None."""
    if isinstance(msg, CompressedImage):
        if not msg.data:  # imdecode는 빈 데이터에서 None 대신 예외를 낸다.
            return None
        return cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
    if msg.encoding not in ('rgb8', 'bgr8'):
        return None
    # 무선에서 잘린 프레임 한 장 때문에 노드가 죽으면 주행 내내 보정을 못 하므로 건너뛴다.
    if (not msg.height or not msg.width or msg.step < msg.width * 3
            or len(msg.data) != msg.height * msg.step):
        return None
    rows = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    frame = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return frame[:, :, ::-1].copy() if msg.encoding == 'rgb8' else frame.copy()


def find_red_lines(bgr):
    """
    BGR 영상에서 빨간 선의 윤곽선 목록을 반환한다. 없으면 빈 목록.

    빨간색은 HSV 색상환의 양 끝(0 부근과 180 부근)에 걸쳐 있어 두 구간을 합친다.
    나무 벽(주황~갈색)이 섞이지 않도록 색상 범위를 좁게 잡았다.
    실제 테이프는 분홍빛(색상 170~179)이고, 멀수록 연해져 채도가 40까지 떨어진다(실기 영상).
    바닥은 13 안팎이라 35면 구분된다. 나무 벽은 0에 가까운 쪽 색상이라 그쪽은 높게 둔다.
    """
    hsv = cv2.cvtColor(cv2.GaussianBlur(bgr, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 70, 60), (8, 255, 255))
    mask |= cv2.inRange(hsv, (168, 35, 60), (180, 255, 255))
    # 반사나 압축 잡음으로 조금 끊긴 선을 이어 준다.
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    lines = []
    for contour in contours:
        length = max(cv2.minAreaRect(contour)[1])
        if (length >= MIN_LENGTH * bgr.shape[1]
                and cv2.contourArea(contour) <= MAX_FILL * length ** 2):
            lines.append(contour)
    return lines


def line_on_left(lines, width):
    """
    로봇 왼쪽에서 앞으로 나란히 뻗은 선이 있으면 True. width: 영상 너비(px).

    왼쪽에 나란한 선은 원근 때문에 화면 왼쪽 아래에서 가운데 위로 올라간다. 오른쪽 선은
    반대로 기울고, 앞을 가로지르는 선은 거의 수평이라 둘 다 걸러진다.
    """
    for contour in lines:
        points = contour[:, 0, :].astype(float)
        near = points[points[:, 1].argmax()]
        far = points[points[:, 1].argmin()]
        across = far[0] - near[0]
        if near[0] < width * 0.5 and across > 0 and near[1] - far[1] >= MIN_SLOPE * across:
            return True
    return False


def _tape_centers(contour, shape):
    """윤곽선 하나에서 줄(행)마다 테이프 가운데 픽셀을 구해 N x 2 (u, v) 배열로 반환한다."""
    mask = np.zeros(shape, np.uint8)
    cv2.drawContours(mask, [contour], -1, 1, cv2.FILLED)
    width = mask.sum(axis=1)
    # 화면 왼쪽 끝에서 잘린 줄은 가운데를 알 수 없고, 아주 넓은 줄은 앞을 가로지르는 선이다.
    rows = np.nonzero((width > 0) & (width < shape[1] * 0.25) & (mask[:, 0] == 0))[0]
    columns = (mask[rows] * np.arange(shape[1])).sum(axis=1) / width[rows]
    return np.column_stack([columns, rows]).astype(float)


def _to_ground(pixels, matrix, distortion, rotation, position):
    """
    픽셀을 로봇 기준 바닥 좌표(앞 x, 왼쪽 y, m)로 바꾼다. 바닥을 보지 않는 픽셀은 뺀다.

    빨간 선은 바닥에 있으므로, 카메라에서 나간 시선이 바닥(z=0)과 만나는 점이 선의 위치다.
    """
    flat = cv2.undistortPoints(pixels.reshape(-1, 1, 2), matrix, distortion)[:, 0]
    rays = np.column_stack([flat, np.ones(len(flat))]) @ rotation.T
    # 지평선에 가까운 시선은 아주 먼 곳에 닿으므로 쓰지 않는다.
    rays = rays[rays[:, 2] < -0.05]
    return position[:2] + rays[:, :2] * (-position[2] / rays[:, 2:])


def measure_left_line(bgr, matrix, distortion, rotation, position):
    """
    로봇 중심에서 왼쪽 빨간 선까지의 (수직 거리[m], 선의 방향[rad])을 잰다. 못 재면 None.

    방향은 로봇 정면 기준이며 왼쪽이 양수다(0이면 선과 나란함). 로봇이 왼쪽으로 너무 돌면 선이
    화면 오른쪽에 보이므로, 화면 위치가 아니라 선까지의 수직 거리로 왼쪽인지 판단한다.
    matrix, distortion: camera_info의 K(3x3), D.
    rotation, position: base_link에서 본 카메라(optical)의 회전 행렬과 위치.
    """
    lines = [_tape_centers(contour, bgr.shape[:2]) for contour in find_red_lines(bgr)]
    return _fit_left_line(lines, matrix, distortion, rotation, position)


def measure_left_boundary(scores, matrix, distortion, rotation, position):
    """
    모델이 나눈 도로와 갓길의 경계로 왼쪽 빨간 선까지의 (거리, 방향)을 잰다. 못 재면 None.

    scores: road_seg.py의 종류별 확률(3 x 높이 x 너비). 나머지 인자와 반환값은 measure_left_line()과 같다.
    """
    labels = scores.argmax(axis=0)
    # 왼쪽이 도로, 오른쪽이 갓길로 바로 맞닿은 곳만 왼쪽 선이다. 차나 로봇이 가린 곳은 사이에
    # 배경이 끼고, 앞을 가로지르는 선은 좌우가 반대라 저절로 빠진다.
    edge = (labels[:, :-1] == ROAD) & (labels[:, 1:] == SHOULDER)
    # 한 줄에 경계가 여럿이면 얼룩이 섞인 것이라 어느 쪽이 선인지 알 수 없다.
    edge[edge.sum(axis=1) != 1] = False
    rows, columns = np.nonzero(edge)
    if len(rows) == 0:
        return None
    left = np.maximum(columns - EDGE_MARGIN, 0)
    right = np.minimum(columns + EDGE_MARGIN, labels.shape[1] - 1)
    sure = np.minimum(scores[ROAD][rows, left], scores[SHOULDER][rows, right])
    if np.median(sure) < EDGE_CONFIDENCE:
        return None
    found = _fit_left_line([np.column_stack([columns + 0.5, rows]).astype(float)],
                           matrix, distortion, rotation, position)
    return found and (found[0] + HALF_TAPE, found[1])


def _fit_left_line(lines, matrix, distortion, rotation, position):
    """선 후보마다의 픽셀(N x 2)을 바닥에 옮겨 직선을 맞추고, 가장 길게 이어진 것을 고른다."""
    best, best_span = None, MEASURE_SPAN
    for pixels in lines:
        if len(pixels) == 0:
            continue
        x, y = _to_ground(pixels, matrix, distortion, rotation, position).T
        near = ((x > MEASURE_RANGE[0]) & (x < MEASURE_RANGE[1]) & (np.abs(y) < MEASURE_LEFT))
        x, y = x[near], y[near]
        for _ in range(4):
            if len(x) < 10 or np.ptp(x) < best_span:
                break
            slope, offset = np.polyfit(x, y, 1)
            error = np.abs(y - slope * x - offset)
            keep = error <= max(FIT_TOLERANCE, 2 * np.median(error))
            if keep.all():
                # 여러 개가 보이면 가장 길게 이어진 선을 믿는다. 휘어진 모양은 직선이 아니다.
                angle = math.atan(slope)
                distance = offset * math.cos(angle)
                if (error.max() <= 2 * FIT_TOLERANCE and abs(angle) <= MEASURE_ANGLE
                        and 0 < distance < MEASURE_LEFT):
                    best, best_span = (distance, angle), np.ptp(x)
                break
            x, y = x[keep], y[keep]
    return best
