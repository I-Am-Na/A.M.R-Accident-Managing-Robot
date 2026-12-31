"""
===============================================================================
[파일 역할]    갓길 선이 그려진 지도에서 갓길 구간을 구하고, Nav2 금지구역 지도로
               저장하며, 좌표가 갓길 안인지 판정한다. 순찰 지점도 읽는다. (ROS 통신 없음)
[소속 파트]    robot
[핵심 로직]    1) 선 지도에서 빈칸만 추출 -> 2) inside_point와 이어진 빈칸 = 갓길
               -> 3) 선 끊김/폭 부족 검사 -> 4) 차로와 선은 금지(검정),
               벽 자리는 '모름'(회색)으로 저장해 실제 벽은 라이다가 판단하게 함
[입출력 계약]  - Input : semantic_map.json, 갓길 선 지도(map_server 형식 yaml+이미지)
               - Output: keepout_mask.pgm/yaml (갓길 = 흰색, 벽 자리 = 회색, 나머지 = 검정)
[의존성/참고]  numpy, scipy, Pillow, PyYAML / SRD SR-F01~F08
===============================================================================
"""

import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

# TurtleBot4 외곽 반경(m). config/nav2_r2.yaml의 footprint와 같은 값이어야 한다.
ROBOT_RADIUS = 0.189
# SLAM 지도의 벽은 실제보다 안쪽에 두껍게 그려져, 그대로 막으면 60cm 갓길이 더 좁아진다.
# 갓길에 닿은 벽은 이 거리(m)까지만 금지를 풀고 라이다가 본 실제 벽에 맡긴다.
WALL_MARGIN = 0.10


class ShoulderZoneError(ValueError):
    """갓길 구간을 안전하게 정할 수 없을 때 발생. 호출자는 주행을 시작하면 안 된다."""


class ShoulderZone:
    """
    갓길 구간 격자.

    allowed: bool 2차원 배열. OccupancyGrid와 같이 0행이 지도 아래쪽(y 최소)이다.
    resolution: 한 칸 크기(m). origin: 지도 왼쪽 아래 모서리의 (x, y).
    """

    def __init__(self, allowed, resolution, origin):
        self.allowed = np.asarray(allowed, dtype=bool)
        self.resolution = float(resolution)
        self.origin = (float(origin[0]), float(origin[1]))
        # 라이다에 맡길 벽 자리. 구간을 만든 쪽에서 채운다.
        self.wall_edge = np.zeros_like(self.allowed)
        # 지도 바깥도 금지로 봐야 하므로 테두리를 금지 칸으로 두른 뒤 거리를 잰다.
        padded = np.pad(self.allowed, 1, constant_values=False)
        self._distance = ndimage.distance_transform_edt(padded)[1:-1, 1:-1]

    def cell(self, x, y):
        """좌표가 속한 (행, 열)을 반환. 지도 밖이거나 유한하지 않은 값이면 None."""
        if not (math.isfinite(x) and math.isfinite(y)):
            return None
        col = math.floor((x - self.origin[0]) / self.resolution)
        row = math.floor((y - self.origin[1]) / self.resolution)
        if 0 <= row < self.allowed.shape[0] and 0 <= col < self.allowed.shape[1]:
            return row, col
        return None

    def contains(self, x, y):
        """로봇 중심 좌표가 갓길 안이면 True. 지도 밖은 False."""
        cell = self.cell(x, y)
        return cell is not None and bool(self.allowed[cell])

    def has_left(self, x, y):
        """
        로봇 중심이 갓길 선을 넘었거나 지도 밖이면 True. 주행 중 이탈 판정에 쓴다.

        갓길에 닿은 벽 자리(wall_edge)는 이탈로 보지 않는다. 지도의 벽·도크 자국은 실제보다
        두껍고 위치 추정도 몇 cm 흔들려, 벽 옆에서 도는 것만으로 취소되기 때문이다. 벽 자리에
        갓길 선은 들어가지 않으며, 실제 벽과의 충돌은 라이다가 막는다.
        """
        cell = self.cell(x, y)
        return cell is None or not (self.allowed[cell] or self.wall_edge[cell])

    def fits_robot(self, x, y):
        """중심뿐 아니라 로봇 몸체 전체가 갓길 선을 넘지 않으면 True."""
        cell = self.cell(x, y)
        if cell is None or not self.allowed[cell]:
            return False
        # 칸 중심끼리의 거리(_distance)로 보면 선까지의 여유가 한 칸 가까이 부풀려진다. 몸체가
        # 닿을 수 있는 금지 칸마다 좌표에서 칸의 가장 가까운 테두리까지를 직접 잰다.
        reach = math.ceil(ROBOT_RADIUS / self.resolution) + 1
        # 지도 바깥도 금지로 봐야 하므로 한 칸 밖까지 포함해 자른다.
        rows = np.arange(max(cell[0] - reach, -1), min(cell[0] + reach, self.allowed.shape[0]) + 1)
        cols = np.arange(max(cell[1] - reach, -1), min(cell[1] + reach, self.allowed.shape[1]) + 1)
        blocked = ~np.pad(self.allowed, 1, constant_values=False)[np.ix_(rows + 1, cols + 1)]
        half = self.resolution / 2
        dy = np.abs(self.origin[1] + rows * self.resolution + half - y) - half
        dx = np.abs(self.origin[0] + cols * self.resolution + half - x) - half
        gap = np.hypot(dy.clip(0)[:, None], dx.clip(0)[None])
        return not (blocked & (gap < ROBOT_RADIUS)).any()

    def has_room_for_robot(self):
        """
        로봇이 들어갈 자리가 구간에 한 곳이라도 있으면 True.

        칸 중심에서 금지 칸의 테두리까지는 중심끼리의 거리보다 최대 반 대각선(0.71칸) 짧다.
        그만큼 빼서, 실제로 들어가지 않는 폭을 통과시키는 일이 없게 한다.
        """
        return bool(((self._distance - math.sqrt(0.5)) * self.resolution >= ROBOT_RADIUS).any())


def _load_free_cells(yaml_path):
    """map_server 형식 지도를 읽어 (빈칸 배열, 해상도, 원점)을 반환한다."""
    if not yaml_path.is_file():
        raise ShoulderZoneError(f'갓길 선 지도가 없습니다: {yaml_path}')
    info = yaml.safe_load(yaml_path.read_text(encoding='utf-8'))
    if abs(info['origin'][2]) > 1e-6:
        raise ShoulderZoneError('회전된 지도(origin yaw != 0)는 지원하지 않습니다.')
    # map_server처럼 RGB 평균을 쓴다. 일반 흑백 변환은 노란 선을 거의 흰색으로 만들어 놓친다.
    with Image.open(yaml_path.parent / info['image']) as image:
        gray = np.asarray(image.convert('RGB'), dtype=float).mean(axis=2)
    occupied = gray / 255.0 if info.get('negate', 0) else 1.0 - gray / 255.0
    # 벽, 선, 미탐색 영역은 모두 '빈칸 아님' = 경계로 취급한다.
    free = occupied < info['free_thresh']
    # 이미지는 0행이 위쪽이므로 지도 좌표(0행이 아래쪽)에 맞게 뒤집는다.
    return np.flipud(free), info['resolution'], info['origin'][:2]


def _read_point(shoulder, key):
    """semantic_map.json의 [x, y]를 읽는다. 비어 있으면 오류."""
    point = shoulder.get(key)
    if point is None:
        raise ShoulderZoneError(f'semantic_map.json의 shoulder.{key}가 비어 있습니다. [x, y]를 넣으세요.')
    if len(point) != 2:
        raise ShoulderZoneError(f'shoulder.{key}는 [x, y] 두 값이어야 합니다.')
    return float(point[0]), float(point[1])


def _find_wall_edge(free, allowed, lane, resolution):
    """
    갓길에 닿은 벽 자리(bool 배열)를 구한다. 갓길 선은 절대 포함하지 않는다.

    차로에도 닿아 있는 덩어리는 갓길 선으로 본다. 선이 벽과 붙어 있으면 벽까지 통째로
    금지로 남는데, 차로 진입을 허용하는 쪽으로 틀리지 않기 위해서다.
    """
    around = np.ones((3, 3), dtype=bool)
    barriers, _ = ndimage.label(~free, structure=around)
    lines = np.unique(barriers[ndimage.binary_dilation(lane, structure=around)])
    wall = ~free & ~np.isin(barriers, lines)
    return wall & (ndimage.distance_transform_edt(~allowed) * resolution <= WALL_MARGIN)


def load_shoulder_zone(semantic_map_path):
    """
    semantic_map.json과 갓길 선 지도에서 ShoulderZone을 만든다.

    선 끊김, 점 위치 오류, 폭 부족이면 ShoulderZoneError를 던진다.
    추측한 구간으로 주행하는 것보다 출발하지 않는 편이 안전하기 때문이다.
    """
    semantic_map_path = Path(semantic_map_path)
    shoulder = json.loads(semantic_map_path.read_text(encoding='utf-8'))['shoulder']
    inside = _read_point(shoulder, 'inside_point')
    lane = _read_point(shoulder, 'lane_point')
    free, resolution, origin = _load_free_cells(semantic_map_path.parent / shoulder['line_map'])

    free_zone = ShoulderZone(free, resolution, origin)
    for key, point in (('inside_point', inside), ('lane_point', lane)):
        if not free_zone.contains(*point):
            raise ShoulderZoneError(f'shoulder.{key} {point}가 빈 공간이 아닙니다(벽/선/지도 밖).')

    # 상하좌우로만 잇는다. 대각선까지 이으면 1픽셀 두께의 사선을 뚫고 샌다.
    labels, _ = ndimage.label(free)
    allowed = labels == labels[free_zone.cell(*inside)]
    # 차로 쪽 점까지 이어졌다면 선이 끊긴 것이다. 그대로 쓰면 차로 주행이 허용된다.
    if allowed[free_zone.cell(*lane)]:
        raise ShoulderZoneError('갓길과 차로가 이어져 있습니다. 갓길 선이 끊겼거나 두 점이 같은 쪽입니다.')

    zone = ShoulderZone(allowed, resolution, origin)
    if not zone.has_room_for_robot():
        raise ShoulderZoneError(f'갓길이 로봇(반경 {ROBOT_RADIUS}m)보다 좁습니다.')
    zone.wall_edge = _find_wall_edge(free, allowed, labels == labels[free_zone.cell(*lane)],
                                     resolution)
    return zone


def load_patrol_plan(semantic_map_path, robot):
    """
    semantic_map.json에서 (순찰 지점 [(x, y), ...], 바퀴 수, robot의 도크 (x, y, yaw))를 읽는다.

    순찰 지점이 없으면 빈 목록, 그 로봇의 도크가 없으면 None이다. 지점이 갓길 안인지는
    순찰을 시작할 때 실제 금지구역 지도로 검사한다.
    """
    shoulder = json.loads(Path(semantic_map_path).read_text(encoding='utf-8'))['shoulder']
    points = shoulder.get('patrol_points') or []
    laps = shoulder.get('patrol_laps', 1)
    dock = shoulder.get('docks', {}).get(robot)
    if len(points) == 1 or any(len(point) != 2 for point in points):
        raise ShoulderZoneError('shoulder.patrol_points는 [x, y]를 두 개 이상 넣어야 합니다.')
    if not isinstance(laps, int) or laps < 1:
        raise ShoulderZoneError('shoulder.patrol_laps는 1 이상의 정수여야 합니다.')
    if dock is not None and len(dock) != 3:
        raise ShoulderZoneError(f'shoulder.docks.{robot}는 [x, y, yaw]여야 합니다.')
    return ([(float(x), float(y)) for x, y in points], laps,
            None if dock is None else tuple(float(value) for value in dock))


def write_keepout_mask(zone, output_yaml):
    """zone을 Nav2 KeepoutFilter용 지도로 저장한다. 차로와 선이 100(진입 금지)이 된다."""
    output_yaml = Path(output_yaml)
    image_path = output_yaml.with_suffix('.pgm')
    # 190은 두 임계값 사이라 -1(모름)로 읽힌다. KeepoutFilter는 -1인 칸을 건드리지 않는다.
    pixels = np.select([zone.allowed, zone.wall_edge], [254, 190], 0)
    pixels = np.flipud(pixels).astype(np.uint8)
    Image.fromarray(pixels).save(image_path)
    header = '# 자동 생성 파일(shoulder_zone.py). 직접 고치지 말고 갓길 선 지도를 수정한다.\n'
    output_yaml.write_text(header + yaml.safe_dump({
        'image': image_path.name,
        'mode': 'trinary',
        'resolution': zone.resolution,
        'origin': [*zone.origin, 0.0],
        'negate': 0,
        'occupied_thresh': 0.65,
        'free_thresh': 0.196,
    }), encoding='utf-8')


def load_red_lines(semantic_map_path):
    """
    실제 빨간 선의 중심선 [((x, y), (x, y)), ...]을 읽는다. 없으면 빈 목록.

    각 선분은 로봇이 선을 왼쪽에 두고 가는 방향으로 적는다. 카메라 위치 보정에만 쓰며,
    갓길 구간 판정에는 쓰지 않는다.
    """
    shoulder = json.loads(Path(semantic_map_path).read_text(encoding='utf-8'))['shoulder']
    return [tuple((float(x), float(y)) for x, y in line)
            for line in shoulder.get('red_lines') or []]
