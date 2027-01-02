"""
===============================================================================
[파일 역할]    라이다 한 바퀴의 모양을 지도와 맞춰 로봇의 현재 위치를 찾는다. (ROS 통신 없음)
[소속 파트]    robot
[핵심 로직]    1) 지도에서 '벽까지의 거리' 계산 -> 2) 빈 공간 전체와 모든 방향을 듬성듬성 비교
               -> 3) 잘 맞는 후보를 촘촘히 다듬기 -> 4) 반대쪽 자리와
               헷갈리면, 가장 잘 맞는 자리가 도크 근처일 때만 인정하고 아니면 실패
[입출력 계약]  - Input : SLAM 지도 yaml, 라이다 점(로봇 기준 x, y), 도크 위치
               - Output: (x, y, yaw), 일치율 0~1
[의존성/참고]  numpy, scipy, shoulder_zone.py / scripts/set_initial_pose.py가 사용
===============================================================================
"""

import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

# 라이다 점이 벽에서 이만큼(m) 떨어지면 일치도가 크게 떨어진다. 지도 벽이 실제보다 6cm쯤
# 안쪽에 그려져 있어 그보다 넉넉히 잡는다.
SIGMA = 0.10
# 일치율이 이보다 낮으면 지도와 다른 곳이거나 주변이 가려진 것이므로 믿지 않는다.
MIN_SCORE = 0.60
# 가장 잘 맞는 자리와 일치율 차이가 이보다 작은 다른 자리가 있으면 헷갈리는 것으로 본다.
# 트랙이 직사각형이라 180도 돌린 자리도 꽤 잘 맞는다.
MIN_MARGIN = 0.08
# 헷갈리더라도 가장 잘 맞는 자리가 도크에서 이 거리(m) 안이면 인정한다. 보통 도크에서 막
# 나와 출발하기 때문이다.
NEAR_DOCK = 1.2


class ScanMatchError(RuntimeError):
    """위치를 믿을 만하게 정할 수 없을 때 발생. 사람이 직접 지정해야 한다."""


class ScanMatcher:
    """SLAM 지도 하나에 대해 라이다 점의 위치를 찾는다."""

    def __init__(self, map_yaml):
        """map_yaml: map_server 형식 지도(yaml) 경로. 회전된 지도면 ScanMatchError."""
        path = Path(map_yaml)
        info = yaml.safe_load(path.read_text(encoding='utf-8'))
        # 원점 회전은 계산에 넣지 않으므로, 무시하고 틀린 위치를 내는 대신 거부한다.
        if abs(info['origin'][2]) > 1e-6:
            raise ScanMatchError('회전된 지도(origin yaw != 0)는 지원하지 않습니다.')
        with Image.open(path.parent / info['image']) as image:
            gray = np.flipud(np.asarray(image.convert('L'), dtype=float)) / 255
        dark = gray if info.get('negate', 0) else 1 - gray
        self._resolution = info['resolution']
        self._origin = np.array(info['origin'][:2], dtype=float)
        self._free = dark < info['free_thresh']
        distance = ndimage.distance_transform_edt(dark <= info['occupied_thresh'])
        self._fit = np.exp(-0.5 * (distance * self._resolution / SIGMA) ** 2)

    def _scores(self, points, xy, yaws):
        """위치 후보 xy(N x 2)와 방향 후보 yaws(M)의 일치율을 N x M 배열로 구한다."""
        result = np.empty((len(xy), len(yaws)))
        rows, cols = self._fit.shape
        for index, yaw in enumerate(yaws):
            cos, sin = math.cos(yaw), math.sin(yaw)
            turned = points @ np.array([[cos, sin], [-sin, cos]])
            cells = np.floor(
                (xy[:, None] + turned[None] - self._origin) / self._resolution).astype(int)
            col, row = cells[..., 0], cells[..., 1]
            inside = (col >= 0) & (col < cols) & (row >= 0) & (row < rows)
            fit = self._fit[row.clip(0, rows - 1), col.clip(0, cols - 1)]
            result[:, index] = np.where(inside, fit, 0.0).mean(axis=1)
        return result

    def _refine(self, points, pose):
        """후보 하나를 점점 촘촘한 간격으로 다듬어 (일치율, x, y, yaw)를 반환한다."""
        score = 0.0
        for step, turn in ((0.05, math.radians(2)), (0.02, math.radians(0.7))):
            offsets = np.arange(-3, 4)
            grid = np.stack(np.meshgrid(offsets, offsets), -1).reshape(-1, 2) * step
            xy, yaws = grid + pose[:2], pose[2] + offsets * turn
            scores = self._scores(points, xy, yaws)
            i, j = np.unravel_index(scores.argmax(), scores.shape)
            score, pose = scores[i, j], (xy[i, 0], xy[i, 1], yaws[j])
        return (float(score), *map(float, pose))

    def candidates(self, points):
        """잘 맞는 서로 다른 자리를 일치율 순으로 최대 5개 [(일치율, x, y, yaw), ...] 반환한다."""
        step = max(1, round(0.10 / self._resolution))
        row, col = np.nonzero(self._free)
        keep = (row % step == 0) & (col % step == 0)
        xy = (np.column_stack([col[keep], row[keep]]) + 0.5) * self._resolution + self._origin
        yaws = np.radians(np.arange(0, 360, 5))
        # 듬성듬성 찾을 때는 점을 줄여도 결과가 같고 몇 배 빠르다.
        scores = self._scores(points[::max(1, len(points) // 90)], xy, yaws)
        found = []
        for index in np.argsort(scores, axis=None)[::-1]:
            i, j = np.unravel_index(index, scores.shape)
            if all(math.dist(xy[i], f[1:3]) > 0.4 or abs(_wrap(yaws[j] - f[3])) > 0.4
                   for f in found):
                found.append(self._refine(points, (*xy[i], yaws[j])))
                if len(found) == 5:
                    break
        return sorted(found, reverse=True)

    def locate(self, points, dock=None):
        """
        라이다 점(로봇 기준 N x 2, m)으로 (일치율, x, y, yaw)를 찾는다.

        dock: 도크 위치 (x, y, ...). 반대쪽과 헷갈릴 때만 쓴다.
        확신할 수 없으면 ScanMatchError. 틀린 위치로 출발하는 것이 더 위험하기 때문이다.
        """
        if len(points) < 60:
            raise ScanMatchError(f'라이다 점이 {len(points)}개뿐입니다.')
        found = self.candidates(points)
        best = found[0]
        if best[0] < MIN_SCORE:
            raise ScanMatchError(f'지도와 {best[0]:.0%}만 일치합니다.')
        margin = best[0] - max((f[0] for f in found[1:]), default=0.0)
        near_dock = dock is not None and math.dist(best[1:3], dock[:2]) < NEAR_DOCK
        # 도크 근처라는 이유로 2등을 고르지는 않는다. 그러면 180도 뒤집힌 자리를 고를 수 있다.
        if margin < MIN_MARGIN and not near_dock:
            raise ScanMatchError('트랙이 대칭이라 반대쪽 자리와 구분되지 않습니다.')
        return best


def _wrap(angle):
    """각도를 -pi ~ pi로 맞춘다."""
    return math.atan2(math.sin(angle), math.cos(angle))
