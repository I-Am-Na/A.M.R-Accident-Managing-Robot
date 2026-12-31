"""
===============================================================================
[파일 역할]    라이다로 시작 위치를 찾는 계산 단위 시험
[소속 파트]    robot
[핵심 로직]    8m x 3m 가상 방에서 라이다 점을 계산해, 찾은 위치와 거부 조건을 검사
[입출력 계약]  없음 (임시 폴더만 사용)
[의존성/참고]  pytest, scan_match.py
===============================================================================
"""

import math

from amr_navigation.scan_match import ScanMatcher, ScanMatchError
import numpy as np
from PIL import Image
import pytest
import yaml


def make_matcher(folder, box):
    """벽으로 둘러싸인 방 지도를 만든다. box가 True면 한쪽에 상자를 둬 대칭을 깬다."""
    pixels = np.full((60, 160), 254, np.uint8)
    pixels[[0, -1], :] = 0
    pixels[:, [0, -1]] = 0
    if box:
        pixels[25:59, 100:130] = 0
    Image.fromarray(pixels).save(folder / 'room.png')
    (folder / 'room.yaml').write_text(yaml.safe_dump({
        'image': 'room.png', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}))
    return ScanMatcher(folder / 'room.yaml'), np.flipud(pixels) == 0


def scan(walls, x, y, yaw):
    """(x, y, yaw)에서 1도 간격으로 벽까지 뻗은 라이다 점을 로봇 기준으로 구한다."""
    points = []
    for angle in np.radians(np.arange(360)):
        far = np.arange(0.1, 9, 0.01)
        cols = ((x + far * math.cos(angle + yaw)) / 0.05).astype(int).clip(0, 159)
        rows = ((y + far * math.sin(angle + yaw)) / 0.05).astype(int).clip(0, 59)
        distance = far[walls[rows, cols].argmax()]
        points.append((distance * math.cos(angle), distance * math.sin(angle)))
    return np.array(points)


@pytest.mark.parametrize('pose', [(6.8, 2.2, 3.0), (3.0, 1.5, -1.6)])
def test_finds_pose(tmp_path, pose):
    """대칭이 아닌 방에서는 어디에 있든 5cm, 2도 안에서 찾아야 한다."""
    matcher, walls = make_matcher(tmp_path, box=True)
    score, x, y, yaw = matcher.locate(scan(walls, *pose))
    assert math.dist((x, y), pose[:2]) < 0.05
    assert abs(math.atan2(math.sin(yaw - pose[2]), math.cos(yaw - pose[2]))) < math.radians(2)
    assert score > 0.9


def test_similar_place_needs_dock_nearby(tmp_path):
    """반대쪽과 비슷한 자리는 도크 근처일 때만 인정하고, 도크가 멀면 거부해야 한다."""
    matcher, walls = make_matcher(tmp_path, box=True)
    points = scan(walls, 1.5, 0.8, 0.3)
    assert math.dist(matcher.locate(points, dock=(1.0, 0.8))[1:3], (1.5, 0.8)) < 0.05
    with pytest.raises(ScanMatchError, match='대칭'):
        matcher.locate(points, dock=(6.5, 2.2))


def test_refuses_when_not_sure(tmp_path):
    """대칭인 방, 지도와 다른 곳, 점 부족이면 추측하지 말고 실패해야 한다."""
    matcher, walls = make_matcher(tmp_path, box=False)
    with pytest.raises(ScanMatchError, match='대칭'):
        matcher.locate(scan(walls, 1.5, 0.8, 0.3))
    angle = np.radians(np.arange(360))
    with pytest.raises(ScanMatchError, match='일치'):
        matcher.locate(0.6 * np.column_stack([np.cos(angle), np.sin(angle)]))
    with pytest.raises(ScanMatchError, match='뿐'):
        matcher.locate(np.zeros((10, 2)))


def test_rotated_map_is_rejected(tmp_path):
    """원점이 회전된 지도는 틀린 위치를 내지 말고 거부해야 한다."""
    make_matcher(tmp_path, box=False)
    path = tmp_path / 'room.yaml'
    path.write_text(path.read_text().replace('- 0.0\n- 0.0\n- 0.0', '- 0.0\n- 0.0\n- 0.1'))
    with pytest.raises(ScanMatchError, match='회전'):
        ScanMatcher(path)
