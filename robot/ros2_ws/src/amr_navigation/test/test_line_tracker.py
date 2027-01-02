"""
===============================================================================
[파일 역할]    왼쪽 선까지의 거리 측정과 위치 보정 계산 단위 시험
[소속 파트]    robot
[핵심 로직]    알고 있는 위치의 선을 가상 카메라 영상에 그려, 잰 값과 고친 위치를 검사
[입출력 계약]  없음
[의존성/참고]  pytest, red_line.py, line_tracker_node.py
===============================================================================
"""

import math

from amr_navigation.line_tracker_node import (
    can_leave, combine, is_aligned, match_line, MAX_TURN_STILL, relative)
from amr_navigation.red_line import measure_left_boundary, measure_left_line
from amr_navigation.road_seg import ROAD, SHOULDER
import cv2
import numpy as np
import pytest
from std_msgs.msg import Bool

MATRIX = np.array([[513.0, 0.0, 318.0], [0.0, 513.0, 246.0], [0.0, 0.0, 1.0]])
# optical 좌표(오른쪽, 아래, 앞)를 로봇 좌표(앞, 왼쪽, 위)로 바꾸는 행렬.
ROTATION = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
POSITION = np.array([-0.06, 0.0, 0.244])
# 왼쪽에 두고 +x로 가는 선 하나.
LINES = [((0.0, 0.0), (6.0, 0.0))]


def draw(distance, angle, color=(30, 30, 200)):
    """로봇 왼쪽 distance(m)에 angle(rad)로 놓인 폭 2cm 테이프의 영상을 그린다."""
    along = np.array([math.cos(angle), math.sin(angle)])
    left = np.array([-along[1], along[0]])
    corners = [left * (distance + side) + along * far
               for far, side in ((0.3, -0.01), (4.0, -0.01), (4.0, 0.01), (0.3, 0.01))]
    points = (np.column_stack([corners, np.zeros(4)]) - POSITION) @ ROTATION @ MATRIX.T
    image = np.full((480, 640, 3), 110, np.uint8)
    cv2.fillPoly(image, [np.round(points[:, :2] / points[:, 2:]).astype(np.int32)], color)
    return image


@pytest.mark.parametrize('distance, angle', [(0.3, 0.0), (0.2, 0.08), (0.45, -0.08)])
def test_measures_distance_and_angle(distance, angle):
    """왼쪽 선까지의 거리는 1.5cm, 방향은 1도 안에서 맞아야 한다."""
    measured = measure_left_line(
        draw(distance, angle), MATRIX, np.zeros(5), ROTATION, POSITION)
    assert measured[0] == pytest.approx(distance, abs=0.015)
    assert measured[1] == pytest.approx(angle, abs=math.radians(1))


@pytest.mark.parametrize('distance, color', [(-0.3, (30, 30, 200)), (0.3, (230, 230, 230))])
def test_ignores_other_lines(distance, color):
    """오른쪽 선과 흰 선은 재지 않아야 한다."""
    image = draw(distance, 0.0, color)
    assert measure_left_line(image, MATRIX, np.zeros(5), ROTATION, POSITION) is None


@pytest.mark.parametrize('degrees', [-30, -15])
def test_finds_left_line_after_bad_turn(degrees):
    """로봇이 왼쪽으로 너무 돌아 선이 비스듬해도 재고, 서 있을 때만 위치를 고쳐야 한다."""
    angle = math.radians(degrees)
    measured = measure_left_line(
        draw(0.25, angle), MATRIX, np.zeros(5), ROTATION, POSITION)
    assert measured[0] == pytest.approx(0.25, abs=0.02)
    assert measured[1] == pytest.approx(angle, abs=math.radians(2))
    # 추정 방향은 0인데 실제로는 틀어져 있다.
    pose = (2.0, -0.25, 0.0)
    assert match_line(pose, measured, LINES) is None
    assert match_line(pose, measured, LINES, MAX_TURN_STILL)[1] == pytest.approx(
        -angle, abs=math.radians(2))


def test_measures_pale_tape():
    """실기 영상처럼 채도가 85쯤인 연한 테이프도 재야 한다."""
    image = draw(0.3, 0.0, (142, 142, 214))
    assert measure_left_line(image, MATRIX, np.zeros(5), ROTATION, POSITION) is not None


def test_combine_rotates_then_moves():
    """map->odom이 90도 돌아가 있으면 odom의 앞(+x)은 map의 +y가 되어야 한다."""
    assert combine((1.0, 2.0, math.pi / 2), (0.5, 0.0, 0.1)) == pytest.approx(
        (1.0, 2.5, math.pi / 2 + 0.1))


def test_relative_undoes_combine():
    """두 위치의 차이를 구해 다시 더하면 원래 위치가 나와야 한다."""
    start, end = (1.0, -2.0, 2.5), (1.4, -1.7, -3.0)
    assert combine(start, relative(start, end)) == pytest.approx(end)


def test_correction_restores_true_pose():
    """추정 위치가 틀렸을 때, 보정하면 실제 옆 간격과 방향이 나와야 한다."""
    # 실제: 선에서 30cm, 방향 +0.05. 추정: 선에서 38cm, 방향 0.
    shift, turn, heading = match_line((2.0, -0.38, 0.0), (0.30, -0.05), LINES)
    assert shift == pytest.approx(-0.08)
    assert turn == pytest.approx(0.05)
    assert heading == 0.0


@pytest.mark.parametrize('distance, expected', [(0.31, True), (0.36, False)])
def test_aligned_result_fits_in_message(distance, expected):
    """numpy 값이 메시지에 들어가면 노드가 통째로 죽으므로, 실제 측정값으로 확인한다."""
    measured = measure_left_line(draw(distance, 0.0), MATRIX, np.zeros(5), ROTATION, POSITION)
    assert Bool(data=is_aligned(match_line((2.0, -0.31, 0.0), measured, LINES))).data is expected


@pytest.mark.parametrize('pose, measured', [
    ((2.0, -0.30, 0.0), (0.60, 0.0)),       # 30cm 차이: 다른 빨간 물체
    ((2.0, -0.30, math.pi), (0.30, 0.0)),   # 반대 방향: 선이 오른쪽에 있어야 한다
    ((5.8, -0.30, 0.0), (0.30, 0.0)),       # 선이 끝난 뒤
])
def test_rejects_unlikely_match(pose, measured):
    """지도의 선과 맞지 않는 측정으로 위치를 옮기면 안 된다."""
    assert match_line(pose, measured, LINES) is None


def to_scores(labels, sure=0.99):
    """번호 영상을, 그 종류의 확률이 sure인 확률 배열로 바꾼다."""
    return np.where(np.arange(3)[:, None, None] == labels, sure, (1 - sure) / 2)


def draw_labels(distance, angle):
    """왼쪽 distance(m), 방향 angle(rad)인 선의 왼쪽은 도로, 오른쪽은 갓길인 번호 영상."""
    along = np.array([math.cos(angle), math.sin(angle)])
    left = np.array([-along[1], along[0]])
    # 모델의 경계는 폭 2cm 테이프의 갓길 쪽 가장자리에 생긴다.
    ends = np.array([left * (distance - 0.01) + along * far for far in (0.35, 3.0)])
    points = (np.column_stack([ends, np.zeros(2)]) - POSITION) @ ROTATION @ MATRIX.T
    (u1, v1), (u2, v2) = points[:, :2] / points[:, 2:]
    rows, columns = np.mgrid[0:480, 0:640]
    labels = np.where(columns < u1 + (rows - v1) * (u2 - u1) / (v2 - v1), ROAD, SHOULDER)
    labels[rows < v2] = 0
    return labels.astype(np.uint8)


@pytest.mark.parametrize('distance, angle', [(0.3, 0.0), (0.2, 0.08), (0.45, -0.08)])
def test_boundary_matches_tape_center(distance, angle):
    """모델 경계로 재도 빨간색으로 잴 때처럼 테이프 가운데까지의 거리가 나와야 한다."""
    measured = measure_left_boundary(
        to_scores(draw_labels(distance, angle)), MATRIX, np.zeros(5), ROTATION, POSITION)
    assert measured[0] == pytest.approx(distance, abs=0.01)
    assert measured[1] == pytest.approx(angle, abs=math.radians(1))


def test_boundary_ignores_wrong_side_and_gaps():
    """오른쪽이 도로이거나, 다른 로봇이 경계를 가렸거나, 갓길만 보이면 재지 않아야 한다."""
    labels = draw_labels(0.3, 0.0)
    swapped = np.choose(labels, [0, SHOULDER, ROAD]).astype(np.uint8)
    covered = cv2.morphologyEx(labels, cv2.MORPH_GRADIENT, np.ones((9, 9), np.uint8))
    covered = np.where(covered > 0, 0, labels).astype(np.uint8)
    for bad in (swapped, covered, np.full_like(labels, SHOULDER)):
        assert measure_left_boundary(
            to_scores(bad), MATRIX, np.zeros(5), ROTATION, POSITION) is None


def test_boundary_ignores_unsure_model():
    """모델이 확신하지 못하는 경계로 위치를 고치면 안 된다."""
    scores = to_scores(draw_labels(0.3, 0.0), sure=0.8)
    assert measure_left_boundary(scores, MATRIX, np.zeros(5), ROTATION, POSITION) is None


@pytest.mark.parametrize('shift, degrees, still, correctable, expected', [
    (0.01, 1, False, False, True),   # 이미 맞다
    (0.06, -7, True, True, True),    # 조금 어긋나 방금 고쳤다
    (0.04, -7, True, False, False),  # 고칠 수 없으면 맞을 때까지 기다린다
    (0.04, -7, False, True, False),  # 아직 움직이는 중이면 측정을 다 믿지 않는다
    (0.10, 0, True, True, False),    # 많이 어긋났으면 고쳐진 것을 확인한다
    (0.00, 12, True, True, False),
])
def test_leaves_corner_without_second_look(shift, degrees, still, correctable, expected):
    """모서리에서는 조금 어긋난 것만 다시 재지 않고 출발시켜야 한다."""
    result = can_leave((shift, np.radians(degrees), 0.0), still, correctable)
    assert result is expected
