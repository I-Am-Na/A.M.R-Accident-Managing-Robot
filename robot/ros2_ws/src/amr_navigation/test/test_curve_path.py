"""
===============================================================================
[파일 역할]    곡선 길 계산(curve_path.py) 단위 시험
[소속 파트]    robot
[핵심 로직]    왼쪽/오른쪽 90도 모서리의 모양, 점 간격, 짧은 구간과 잘못된 입력을 검사
[입출력 계약]  없음
[의존성/참고]  pytest
===============================================================================
"""

import math

from amr_navigation.curve_path import round_path, STEP, turn_early, wall_ahead
import pytest


@pytest.mark.parametrize('side', [1, -1])
def test_rounds_corner(side):
    """90도 모서리는 직선과 이어지는 원호가 되고, 방향이 급하게 바뀌지 않아야 한다."""
    path = round_path([(0, 0), (2, 0), (2, 2 * side)], radius=0.3)
    assert path[0] == pytest.approx((0, 0, 0))
    assert path[-1] == pytest.approx((2, 2 * side, side * math.pi / 2))
    center = (1.7, 0.3 * side)
    arc = [p for p in path if p[0] > 1.7 and abs(p[1]) < 0.3]
    assert arc and all(math.dist(p[:2], center) == pytest.approx(0.3, abs=0.002) for p in arc)
    for a, b in zip(path, path[1:]):
        assert math.dist(a[:2], b[:2]) <= STEP + 1e-6
        assert abs(b[2] - a[2]) < 0.2


def test_short_side_and_bad_input():
    """직선이 짧으면 원호를 줄이고, 점이 모자라면 빈 길이어야 한다."""
    path = round_path([(0, 0), (0.2, 0), (0.2, 2)], radius=0.5)
    assert all(-1e-6 <= x <= 0.2 + 1e-6 and y >= -1e-6 for x, y, _ in path)
    assert round_path([]) == [] and round_path([(1, 1), (1, 1)]) == []


def test_turn_early_keeps_ends_and_returns():
    """모서리만 일찍 돌고, 양 끝과 짧은 구간은 그대로여야 한다."""
    moved = turn_early([(0, 0), (3, 0), (3, 3)], early=0.1, back=1.0)
    assert moved == [(0, 0), pytest.approx((2.9, 0)), pytest.approx((3, 1)), (3, 3)]
    straight = [(0, 0), (2, 0), (4, 0.1)]
    assert turn_early(straight, 0.1) == straight
    assert turn_early([(0, 0), (2, 0), (2, 0.5)], 0.1) == [(0, 0), (2, 0), (2, 0.5)]
    assert turn_early([(0, 0), (1, 0)], 0.1) == [(0, 0), (1, 0)]


def test_first_corner_turns_earlier():
    """first_extra는 첫 모서리에만 더해져야 한다."""
    moved = turn_early([(0, 0), (3, 0), (3, 3), (0, 3)], 0.1, 0.2, back=1.0)
    assert moved[1] == pytest.approx((2.7, 0)) and moved[3] == pytest.approx((3, 2.9))


@pytest.mark.parametrize('obstacle, expected', [(False, 1.0), (True, None)])
def test_wall_ahead(obstacle, expected):
    """라이다가 돌아간 채 달려 있어도 정면 벽을 재고, 앞에 다른 물체가 섞이면 버려야 한다."""
    step = math.radians(1)
    angles = [-math.pi + step * i for i in range(360)]
    heading = -math.pi / 2
    ranges = [1.0 / c if (c := math.cos(a - heading)) > 0.3 else math.inf for a in angles]
    if obstacle:
        ranges = [0.6 if -0.1 < a - heading < 0.02 else r for a, r in zip(angles, ranges)]
    found = wall_ahead(ranges, angles[0], step, heading)
    assert found == (expected if expected is None else pytest.approx(expected, abs=0.01))
