"""
===============================================================================
[파일 역할]    빨간 갓길 선 검출과 왼쪽 판정 단위 시험
[소속 파트]    robot
[핵심 로직]    회색 바닥에 빨간 선을 그린 가상 영상으로 방향별 판정을 검사
[입출력 계약]  없음
[의존성/참고]  pytest, red_line.py
===============================================================================
"""

from amr_navigation.red_line import find_red_lines, line_on_left, to_bgr
import cv2
import numpy as np
import pytest
from sensor_msgs.msg import CompressedImage, Image


@pytest.mark.parametrize('start, end, color, expected', [
    ((60, 470), (300, 250), (30, 30, 200), True),     # 왼쪽에서 앞으로
    ((580, 470), (340, 250), (30, 30, 200), False),   # 오른쪽에서 앞으로
    ((20, 330), (620, 300), (30, 30, 200), False),    # 앞을 가로지름
    ((60, 470), (300, 250), (230, 230, 230), False),  # 흰 차선
])
def test_line_on_left(start, end, color, expected):
    """왼쪽에서 앞으로 뻗은 빨간 선만 인정해야 한다."""
    image = np.full((480, 640, 3), 110, np.uint8)
    cv2.line(image, start, end, color, 10)
    assert line_on_left(find_red_lines(image), 640) is expected


def test_red_box_is_not_a_line():
    """왼쪽에 있는 빨간 물체를 선으로 착각하면 안 된다."""
    image = np.full((480, 640, 3), 110, np.uint8)
    cv2.rectangle(image, (60, 250), (240, 430), (30, 30, 200), cv2.FILLED)
    assert not line_on_left(find_red_lines(image), 640)


def test_broken_frames_become_none():
    """잘리거나 깨진 프레임은 예외 없이 None, 정상 프레임(줄 끝 여백 포함)은 그대로여야 한다."""
    pixels = np.arange(2 * 8, dtype=np.uint8)  # 2줄, 줄마다 2픽셀 + 여백 2바이트
    good = Image(height=2, width=2, step=8, encoding='rgb8', data=pixels.tobytes())
    assert to_bgr(good).tolist() == [[[2, 1, 0], [5, 4, 3]], [[10, 9, 8], [13, 12, 11]]]
    for bad in ({'data': pixels.tobytes()[:-3]}, {'data': b''}, {'step': 4, 'height': 4},
                {'height': 0}):
        fields = {'height': 2, 'width': 2, 'step': 8, 'data': pixels.tobytes(), **bad}
        assert to_bgr(Image(encoding='rgb8', **fields)) is None
    assert to_bgr(CompressedImage(data=b'')) is None
    assert to_bgr(CompressedImage(data=b'broken')) is None
