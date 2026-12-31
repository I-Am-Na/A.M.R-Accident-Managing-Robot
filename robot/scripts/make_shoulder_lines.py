#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    Gazebo 트랙 실측값의 빨간 실선을 SLAM 지도(AMR_Map) 위에 그려
               갓길 선 지도를 만들고 semantic_map.json의 좌표들을 채운다.
[소속 파트]    robot
[핵심 로직]    1) 트랙 치수로 빨간 사각형 계산 -> 2) fit.yaml로 지도 좌표 변환
               -> 3) 5배 확대한 지도에 선 그리기 -> 4) 갓길로 쓸 수 있는지 검사
               (도크 쪽 선은 실제 위치 대신 DOCK_SIDE_OPEN만큼 안쪽에 그린다)
[입출력 계약]  - Input : amr_gazebo의 track_dimensions.yaml, fit.yaml, robot/maps/AMR_Map.yaml
               - Output: robot/maps/shoulder_lines.png/yaml, semantic_map.json
[의존성/참고]  amr_navigation/shoulder_zone.py, amr_gazebo/TRACK.md
               실행: python3 robot/scripts/make_shoulder_lines.py
===============================================================================
"""

import json
import math
from pathlib import Path
import sys

from PIL import Image, ImageDraw
import yaml

ROBOT_DIR = Path(__file__).resolve().parents[1]
SRC = ROBOT_DIR / 'ros2_ws' / 'src'
GAZEBO = SRC / 'amr_gazebo'
MAPS = ROBOT_DIR / 'maps'
# 원본 5cm 격자로는 선 위치가 최대 2.5cm 어긋난다. 갓길이 60cm뿐이라 1cm로 그린다.
SCALE = 5
# 도크 쪽 빨간 선은 무시하기로 했다(팀 결정). 도크와 주차된 로봇이 갓길을 막아, 선을 지키면
# 한 바퀴를 돌 수 없기 때문이다. 다만 선을 아예 없애면 차로 전체가 열리므로, 비켜 갈 만큼만
# (주차된 로봇 옆으로 로봇 한 대 + 여유) 경계를 안쪽으로 옮긴다. 단위 m.
DOCK_SIDE_OPEN = 0.70
# 순찰 모서리. 갓길 폭의 가운데이며 트랙 중심 좌표(m)다. 이 순서로 한 바퀴 돈다.
PATROL_CORNERS = [(3.45, 1.175), (-3.60, 1.175), (-3.60, -1.20), (3.45, -1.20)]
# 가상 로봇이 주차하는 x 좌표(amr_gazebo/drive/prepare.py의 출발 위치와 같다).
PARK_BODY = 0.05 + 0.206


def main():
    """갓길 선 지도와 semantic_map.json을 갱신한다. 구간이 잘못되면 예외로 끝난다."""
    track = yaml.safe_load((GAZEBO / 'config/track_dimensions.yaml').read_text(encoding='utf-8'))
    fit = yaml.safe_load((GAZEBO / 'validation/fit.yaml').read_text(encoding='utf-8'))
    info = yaml.safe_load((MAPS / 'AMR_Map.yaml').read_text(encoding='utf-8'))

    # 트랙 중심 기준 빨간 선의 중심선. 갓길 폭은 벽에서 테이프 가장자리까지의 실측값이다.
    half = track['red'] / 2
    right = track['length'] / 2 - track['estimate']['red_end_from_wall']
    dock_side = right - DOCK_SIDE_OPEN
    top = track['width'] / 2 - track['three_lane_from_wall'][0] - half
    bottom = -track['width'] / 2 + track['two_lane_from_rail'][-1] + half

    center_x, center_y = fit['track_center_in_map_m']
    cos, sin = math.cos(fit['yaw_rad']), math.sin(fit['yaw_rad'])

    def to_map(x, y):
        """트랙 중심 좌표를 AMR_Map 좌표로 바꾼다(TRACK.md의 회전 후 평행이동)."""
        return [round(center_x + cos * x - sin * y, 3), round(center_y + sin * x + cos * y, 3)]

    with Image.open(MAPS / info['image']) as source:
        image = source.convert('RGB').resize(
            (source.width * SCALE, source.height * SCALE), Image.Resampling.NEAREST)
    resolution = info['resolution'] / SCALE

    def to_pixel(point):
        return ((point[0] - info['origin'][0]) / resolution,
                image.height - (point[1] - info['origin'][1]) / resolution)

    corners = [(-right, bottom), (dock_side, bottom), (dock_side, top), (-right, top)]
    pixels = [to_pixel(to_map(*corner)) for corner in corners]
    ImageDraw.Draw(image).line(
        pixels + pixels[:2], fill=(255, 0, 0), width=round(track['red'] / resolution) + 1)

    image.save(MAPS / 'shoulder_lines.png')
    (MAPS / 'shoulder_lines.yaml').write_text(
        '# 자동 생성 파일(robot/scripts/make_shoulder_lines.py). AMR_Map 좌표계 기준.\n'
        + yaml.safe_dump({**info, 'image': 'shoulder_lines.png', 'resolution': resolution}),
        encoding='utf-8')

    semantic_path = MAPS / 'semantic_map.json'
    semantic = json.loads(semantic_path.read_text(encoding='utf-8'))
    semantic['_설명'] = 'AMR_Map 좌표계(m). 갓길 선은 robot/scripts/make_shoulder_lines.py로 생성한다.'
    estimate = track['estimate']
    park_x = track['length'] / 2 - estimate['dock_back_clearance'] - PARK_BODY
    upper, lower = (estimate['dock_mid_y'] + side * track['dock_spacing'] / 2 for side in (1, -1))
    # 도킹한 로봇의 [x, y, 바라보는 방향(rad)].
    docks = {name: [*to_map(park_x, y), round(fit['yaw_rad'], 3)]
             for name, y in (('robot3', upper), ('robot11', lower))}
    semantic['shoulder'] = {
        'line_map': 'shoulder_lines.yaml',
        'inside_point': to_map(0.0, (-track['width'] / 2 + bottom) / 2),
        'lane_point': to_map(0.0, bottom + track['two_lane_from_rail'][1] / 2),
        'patrol_points': [to_map(*corner) for corner in PATROL_CORNERS],
        'patrol_laps': 1,
        'docks': docks,
        # 카메라 위치 보정용 실제 선. 로봇이 왼쪽에 두고 가는 방향(반시계)으로 적는다.
        # 도크 쪽 선은 무시하기로 했으므로 넣지 않는다.
        'red_lines': [
            [to_map(right, top), to_map(-right, top)],
            [to_map(-right, top), to_map(-right, bottom)],
            [to_map(-right, bottom), to_map(right, bottom)],
        ],
    }
    semantic_path.write_text(
        json.dumps(semantic, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')

    sys.path.insert(0, str(SRC / 'amr_navigation'))
    from amr_navigation.shoulder_zone import load_shoulder_zone
    zone = load_shoulder_zone(semantic_path)
    print(f'갓길 면적 {zone.allowed.sum() * resolution ** 2:.2f} m^2, 선 지도와 semantic_map.json 저장')


if __name__ == '__main__':
    main()
