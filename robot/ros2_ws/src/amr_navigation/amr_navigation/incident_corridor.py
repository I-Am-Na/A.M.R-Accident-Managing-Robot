"""
===============================================================================
[파일 역할] 교육장 R1 비상 배치 동안만 갓길에서 관제 목표까지 국소 통로를 허용한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 지도·진입 구간 검증 → 임시 마스크 로드 → 비용 반영 확인 → 원본 복구 확인
[입출력 계약] 입력은 map 좌표(m)와 /keepout_filter_mask, global_costmap/costmap이다.
             /keepout_mask_server/load_map만 사용하며 원본 파일과 라이다 설정은 보존한다.
[의존성/참고] SDD S-02, Nav2 LoadMap, 팀 갓길 지도, field3의 교육장 실측 구간
[실행 조건] 단독 마스크 서버에서만 허용한다. 미확인 지도·요청 실패 시 출발을 차단한다.
===============================================================================
"""
import hashlib
import math
from pathlib import Path
from tempfile import TemporaryDirectory

from nav2_msgs.srv import LoadMap
from nav_msgs.msg import OccupancyGrid
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile

from amr_navigation.shoulder_zone import (
    ShoulderZone, _load_free_cells, load_shoulder_zone, write_keepout_mask)


def track(x, y):
    """AMR_Map의 map 좌표를 직선 차로 기준 교육장 좌표(m)로 바꾼다."""
    c, s = math.cos(-0.09619039), math.sin(-0.09619039)
    x, y = x + 3.701866, y - 0.2541
    return c*x + s*y, -s*x + c*y


def segment(zone, start, target):
    """관제 요청과 실제 정지 위치에서 각각 교육장 직선 구간과 거리 한계를 검사한다."""
    sx, sy = track(*start)
    tx, ty = track(*target[:2])
    if not (zone.contains(*start) and 0.85 < sy < 1.50 and abs(sx) < 3
            and abs(tx) < 2.35 and (0.54 < ty < 0.83 or 0.235 < ty < 0.515)
            and math.hypot(tx-sx, ty-sy) < 2.5):
        raise ValueError('배치 허용 구간 밖')
    return sx, sy, tx, ty


def passage(zone, free_map, start, target):
    """검증된 2·3차로 안에서 정적 지도상 빈 셀만 열고 나머지 영역은 보존한다."""
    sx, sy, tx, ty = segment(zone, start, target)
    dx, dy = tx-sx, ty-sy
    rows, cols = np.ogrid[:zone.allowed.shape[0], :zone.allowed.shape[1]]
    x = zone.origin[0] + (cols + 0.5)*zone.resolution
    y = zone.origin[1] + (rows + 0.5)*zone.resolution
    u, v = track(x, y)
    t = np.clip(((u-sx)*dx + (v-sy)*dy)/(dx*dx + dy*dy), 0, 1)
    # 실험 구간 폭을 유지하고 인접 차로 전체 또는 미탐색·장애물 셀은 열지 않는다.
    cells = ((u-sx-t*dx)**2 + (v-sy-t*dy)**2 <= 0.40**2) & (v >= ty-0.30) & (v < 1.3)
    free, res, origin = free_map
    i = np.floor((y-origin[1])/res).astype(int)
    j = np.floor((x-origin[0])/res).astype(int)
    h, w = free.shape
    cells &= (i >= 0) & (i < h) & (j >= 0) & (j < w)
    cells &= free[i.clip(0, h-1), j.clip(0, w-1)] & ~zone.wall_edge
    opened = ShoulderZone(zone.allowed | cells, zone.resolution, zone.origin)
    opened.wall_edge = zone.wall_edge
    if not opened.fits_robot(*target[:2]) or not (cells & ~zone.allowed).any():
        raise ValueError('배치 여유 공간 부족')
    return opened


def matches(grid, zone):
    """좌표계와 해상도, 원점, 모든 셀이 요청한 금지 지도와 같은지 확인한다."""
    if grid is None:
        return False
    info = grid.info
    pos = info.origin.position
    return (grid.header.frame_id == 'map' and abs(info.origin.orientation.w) > 0.999999
            and (info.height, info.width) == zone.allowed.shape
            and abs(info.resolution-zone.resolution) < 1e-6
            and math.dist((pos.x, pos.y), zone.origin) < 1e-5
            and np.array_equal(np.asarray(grid.data, dtype=np.int8),
                               np.where(zone.allowed, 0, np.where(zone.wall_edge, -1, 100)).ravel()))


class IncidentCorridor:
    """R1 전용 임시 지도의 요청과 복원 순서를 관리한다. 동시에 두 요청을 보내지 않는다."""

    def __init__(self, node, semantic):
        """기준 지도와 비용지도를 준비한다. 다른 트랙에는 교육장 보정값을 적용하지 않는다."""
        path = Path(semantic)
        maps = path.parent
        # field3에서 검증한 실측 좌표의 적용 범위를 해당 지도 묶음으로 제한한다.
        fingerprints = {
            'AMR_Map.pgm': 'cdda7dfb5ad115d44e30d7720752ab07ebeb1ed9527296a554546590850676a7',
            'AMR_Map.yaml': 'bb76e7a830ffcedc8310f815221e70c3bc04885f217e0166e445ed759563feb8',
            'semantic_map.json': '5938945bd2244e20372686c0b5d4580aa300a2fb582c6fa0fe25d14f619a7dad',
            'shoulder_lines.png': '81c35196081b2536c5807fe7849b195bf0a89bb401a118f7aea753dd517bb497',
            'shoulder_lines.yaml': '3844cd13f7bc3b6f7e5612c46155dad1da7f671788e314c630626b850e33e1d8',
        }
        if path.name != 'semantic_map.json' or any(
                hashlib.sha256((maps/name).read_bytes()).hexdigest() != digest
                for name, digest in fingerprints.items()):
            raise ValueError('교육장 보정 지도와 불일치')
        self.base = load_shoulder_zone(path)
        self.free = _load_free_cells(maps/'AMR_Map.yaml')
        self.loader = node.create_client(LoadMap, '/keepout_mask_server/load_map')
        self.temp = TemporaryDirectory(prefix='amr_corridor_')
        self.root = Path(self.temp.name)
        write_keepout_mask(self.base, self.root/'base.yaml')
        self.mask = self.cost = self.pending = self.opened = None
        self.original = False
        self.restoring = False
        # Nav2의 마지막 지도도 받되 교체 시에는 새 비용지도 수신을 다시 요구한다.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, 'global_costmap/costmap', self._cost, qos)

    def observe(self, grid):
        """시작 시 이전 실행의 임시 통로가 남아 있으면 순찰 지도로 받아들이지 않는다."""
        self.mask = grid
        self.original = matches(grid, self.base)
        return self.original and self.opened is None

    def _cost(self, msg):
        """목표 셀의 금지 비용이 실제로 바뀌었는지 확인할 최신 지도를 보관한다."""
        self.cost = msg

    def _value(self, target):
        """map 기준 목표 비용을 반환한다. 지도 밖과 미수신 상태는 미확인이다."""
        if not self.cost or self.cost.header.frame_id != 'map':
            return -1
        info = self.cost.info
        pos = info.origin.position
        if info.resolution <= 0 or abs(info.origin.orientation.w) < 0.999999:
            return -1
        x = math.floor((target[0]-pos.x)/info.resolution)
        y = math.floor((target[1]-pos.y)/info.resolution)
        if 0 <= x < info.width and 0 <= y < info.height:
            return self.cost.data[y*info.width+x]
        return -1

    def _load(self, name):
        """별도 파일을 비동기 로드한다. 응답 및 비용 확인 전에는 목표를 보내지 않는다."""
        self.cost = None
        self.pending = self.loader.call_async(LoadMap.Request(map_url=str(self.root/name)))

    def _confirmed(self, zone):
        """서버 응답과 구독 결과 양쪽에서 일치해야 전환 완료로 본다."""
        if not self.pending.done():
            return False
        reply = self.pending.result()
        if reply.result != 0 or not matches(reply.map, zone):
            raise RuntimeError('금지 지도 로드 확인 실패')
        return matches(self.mask, zone)

    def open(self, start, target):
        """순찰 취소 후 한 번만 통로를 열고 비용 반영 전에는 False를 반환한다."""
        if self.opened is None:
            if not (self.loader.service_is_ready() and matches(self.mask, self.base)
                    and self._value(target) == 100):
                raise ValueError('원본 금지 지도 또는 목표 비용 불일치')
            self.target = target
            zone = passage(self.base, self.free, start, target)
            write_keepout_mask(zone, self.root/'incident.yaml')
            self._load('incident.yaml')
            self.opened = zone
        return self._confirmed(self.opened) and 0 <= self._value(target) < 100

    def restore(self):
        """늦은 개방 응답 뒤 원본을 복원하고 목표 비용 100까지 확인한다."""
        if not self.pending.done():
            return False
        if not self.restoring:
            self._load('base.yaml')
            self.restoring = True
            return False
        if not self._confirmed(self.base) or self._value(self.target) != 100:
            return False
        self.opened = self.pending = None
        self.restoring = False
        return True
