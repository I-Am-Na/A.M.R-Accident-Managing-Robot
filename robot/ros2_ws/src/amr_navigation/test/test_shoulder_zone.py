"""
===============================================================================
[파일 역할]    갓길 구간 계산과 안팎 판정 단위 시험
[소속 파트]    robot
[핵심 로직]    4m x 2m 가상 지도에 y=0.8 선을 긋고 아래쪽을 갓길로 검사
[입출력 계약]  없음 (임시 폴더만 사용)
[의존성/참고]  pytest, shoulder_zone.py
===============================================================================
"""

import json

from amr_navigation.shoulder_zone import (
    load_patrol_plan, load_shoulder_zone, ROBOT_RADIUS, ShoulderZone, ShoulderZoneError,
    write_keepout_mask)
import numpy as np
from PIL import Image
import pytest
import yaml


def make_map(folder, line_y=0.8, gap=False, color=(0, 0, 0), inside=(1.0, 0.4), lane=(1.0, 1.5)):
    """갓길 선이 있는 가상 지도와 semantic_map.json을 만들고 json 경로를 반환한다."""
    pixels = np.full((40, 80, 3), 254, dtype=np.uint8)
    pixels[[0, -1], :] = 0
    pixels[:, [0, -1]] = 0
    row = 39 - round(line_y / 0.05)
    pixels[row, :] = color
    if gap:
        pixels[row, 30] = 254
    Image.fromarray(pixels).save(folder / 'lines.png')
    (folder / 'lines.yaml').write_text(yaml.safe_dump({
        'image': 'lines.png', 'resolution': 0.05, 'origin': [0.0, 0.0, 0.0],
        'negate': 0, 'occupied_thresh': 0.65, 'free_thresh': 0.196}))
    path = folder / 'semantic_map.json'
    path.write_text(json.dumps({'shoulder': {
        'line_map': 'lines.yaml', 'inside_point': inside, 'lane_point': lane}}))
    return path


@pytest.mark.parametrize('color', [(0, 0, 0), (255, 255, 0), (255, 0, 0)])
def test_inside_and_outside(tmp_path, color):
    """검정뿐 아니라 노란색·빨간색 선도 경계로 인식해야 한다."""
    zone = load_shoulder_zone(make_map(tmp_path, color=color))
    assert zone.contains(1.0, 0.4)
    assert not zone.contains(1.0, 1.5)
    assert not zone.contains(-1.0, 0.4)
    assert not zone.contains(float('nan'), 0.4)


def test_goal_near_line_does_not_fit(tmp_path):
    """중심은 갓길 안이어도 몸체가 선을 넘는 목표는 막아야 한다."""
    zone = load_shoulder_zone(make_map(tmp_path))
    assert zone.fits_robot(1.0, 0.42)
    assert zone.contains(1.0, 0.72)
    assert not zone.fits_robot(1.0, 0.72)


def test_clearance_is_measured_to_cell_border():
    """금지 칸의 중심이 아니라 테두리까지, 칸 안에서의 좌표까지 반영해 재야 한다."""
    allowed = np.ones((40, 40), dtype=bool)
    allowed[20:, :] = False  # y=1.0부터 금지
    zone = ShoulderZone(allowed, 0.05, (0.0, 0.0))
    assert zone.fits_robot(1.0, 1.0 - ROBOT_RADIUS - 0.002)
    assert not zone.fits_robot(1.0, 1.0 - ROBOT_RADIUS + 0.002)
    # 지도 바깥(x<0)도 금지다.
    assert zone.fits_robot(ROBOT_RADIUS + 0.002, 0.5)
    assert not zone.fits_robot(ROBOT_RADIUS - 0.002, 0.5)


@pytest.mark.parametrize('cells, expected', [(7, False), (9, True)])
def test_room_for_robot(cells, expected):
    """폭 35cm(지름 37.8cm보다 좁음)는 막고 45cm는 통과시켜야 한다."""
    allowed = np.zeros((20, 60), dtype=bool)
    allowed[5:5 + cells] = True
    assert ShoulderZone(allowed, 0.05, (0.0, 0.0)).has_room_for_robot() is expected


@pytest.mark.parametrize('options, message', [
    ({'gap': True}, '이어져'),
    ({'line_y': 0.25, 'inside': (1.0, 0.12)}, '좁습니다'),
    ({'inside': None}, 'inside_point'),
    ({'inside': (1.0, 0.82)}, '빈 공간'),
])
def test_bad_input_is_rejected(tmp_path, options, message):
    """구간을 믿을 수 없으면 반드시 오류로 멈춰야 한다."""
    with pytest.raises(ShoulderZoneError, match=message):
        load_shoulder_zone(make_map(tmp_path, **options))


def test_missing_line_map(tmp_path):
    """선 지도를 아직 받지 않은 상태를 분명히 알려야 한다."""
    path = make_map(tmp_path)
    (tmp_path / 'lines.yaml').unlink()
    with pytest.raises(ShoulderZoneError, match='지도가 없습니다'):
        load_shoulder_zone(path)


def test_mask_matches_zone(tmp_path):
    """저장한 금지구역 지도의 방향과 색이 구간과 일치해야 한다."""
    zone = load_shoulder_zone(make_map(tmp_path))
    write_keepout_mask(zone, tmp_path / 'mask.yaml')
    pixels = np.asarray(Image.open(tmp_path / 'mask.pgm'))
    assert np.array_equal(np.flipud(pixels) == 254, zone.allowed)
    assert pixels[-9, 20] == 254 and pixels[5, 20] == 0


def test_patrol_plan(tmp_path):
    """값이 없으면 빈 계획, 형식이 틀리면 오류여야 한다."""
    path = make_map(tmp_path)
    assert load_patrol_plan(path, 'robot11') == ([], 1, None)
    data = json.loads(path.read_text())
    good = {'patrol_points': [[1, 0.4], [3, 0.4]], 'patrol_laps': 2,
            'docks': {'robot11': [3.5, 0.4, 0]}}
    data['shoulder'].update(good)
    path.write_text(json.dumps(data))
    points = [(1.0, 0.4), (3.0, 0.4)]
    assert load_patrol_plan(path, 'robot11') == (points, 2, (3.5, 0.4, 0.0))
    assert load_patrol_plan(path, 'robot3') == (points, 2, None)
    for key, bad in (('patrol_points', [[1, 0.4]]), ('patrol_laps', 0),
                     ('docks', {'robot11': [3.5, 0.4]})):
        data['shoulder'].update({**good, key: bad})
        path.write_text(json.dumps(data))
        with pytest.raises(ShoulderZoneError):
            load_patrol_plan(path, 'robot11')


def test_wall_is_left_to_lidar_but_line_is_not(tmp_path):
    """바깥 벽 자리는 금지에서 풀고, 갓길 선과 차로는 금지로 남겨야 한다."""
    pixels = np.full((60, 80, 3), 254, dtype=np.uint8)
    pixels[[0, -1], :] = 0
    pixels[:, [0, -1]] = 0
    pixels[20:40, [20, 59]] = 0
    pixels[[20, 39], 20:60] = 0
    path = make_map(tmp_path, inside=(0.5, 0.5), lane=(2.0, 1.5))
    Image.fromarray(pixels).save(tmp_path / 'lines.png')
    zone = load_shoulder_zone(path)
    assert zone.wall_edge[zone.cell(2.0, 0.02)]
    # 벽 자리로 밀린 것은 이탈이 아니고, 선(y=1.0)·차로·지도 밖은 이탈이다.
    assert not zone.contains(2.0, 0.02) and not zone.has_left(2.0, 0.02)
    assert not zone.has_left(0.5, 0.5)
    assert zone.has_left(2.0, 1.02) and zone.has_left(2.0, 1.5) and zone.has_left(-1.0, 0.5)
    assert not zone.wall_edge[15:45, 15:65].any()
    write_keepout_mask(zone, tmp_path / 'mask.yaml')
    mask = np.asarray(Image.open(tmp_path / 'mask.pgm'))
    assert mask[20, 40] == 0 and mask[30, 40] == 0
    assert mask[0, 40] == 190 and mask[10, 40] == 254
