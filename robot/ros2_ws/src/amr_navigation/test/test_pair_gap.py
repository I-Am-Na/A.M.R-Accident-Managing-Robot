"""
===============================================================================
[파일 역할]    2대 순찰의 간격 계산, 속도 결정, 상태 메시지, 라이다에서 상대 지우기 단위 시험
[소속 파트]    robot
[핵심 로직]    8m x 2m 직사각형 고리에서 간격을 계산하고 경계값에서의 판단을 검사
[입출력 계약]  없음
[의존성/참고]  pytest, pair_gap.py, peer_scan_filter_node.py
===============================================================================
"""

import json
import math

from amr_navigation.pair_gap import (
    GapGate, LoopPath, make_status, MIN_SPEED, read_status, RESTART, SLOWEST, STOP, TARGET_GAP)
from amr_navigation.peer_scan_filter_node import erase_peer
import numpy as np
import pytest

# 오른쪽 위에서 출발해 반시계 방향으로 도는 고리. 둘레 20m.
LOOP = LoopPath([(8, 2), (0, 2), (0, 0), (8, 0)])


@pytest.mark.parametrize('front, rear, gap', [
    ((3, 2), (5, 2), 2.0),       # 위쪽 직선
    ((0, 1), (1, 2), 2.0),       # 모서리를 사이에 둠
    ((7.5, 2), (8, 0.5), 2.0),   # 고리의 시작점을 사이에 둠
    ((3, 1.9), (5, 2.1), 2.0),   # 경로에서 조금 벗어남
    ((5, 2), (3, 2), -2.0),      # 앞뒤가 바뀜
])
def test_gap_along_path(front, rear, gap):
    """직선거리가 아니라 도는 방향으로 경로를 따라 재야 한다."""
    assert LOOP.gap(front, rear) == pytest.approx(gap)


def test_next_point_is_ahead():
    """더 가까운 지점이 뒤에 있어도 앞쪽 지점을 골라야 한다."""
    assert LOOP.next_point(8, 0.3) == 0
    assert LOOP.next_point(7.5, 2) == 1


@pytest.mark.parametrize('role, bad', [('leader', 1), ('follower', -1)])
def test_gate(role, bad):
    """나쁜 쪽으로 벌어진 만큼만 느려지고, 멈춘 뒤에는 충분히 좋아져야 다시 간다."""
    gate = GapGate(role)
    assert gate.update(TARGET_GAP) == 1.0
    assert gate.update(TARGET_GAP - bad * 0.5) == 1.0, '좋은 쪽 오차로 느려지면 안 된다'
    assert MIN_SPEED < gate.update(TARGET_GAP + bad * (SLOWEST - 0.02)) < 1.0
    assert gate.update(TARGET_GAP + bad * (STOP - 0.01)) == pytest.approx(MIN_SPEED)
    assert gate.update(TARGET_GAP + bad * (STOP + 0.01)) == 0.0
    assert gate.update(TARGET_GAP + bad * (STOP - 0.01)) == 0.0, '경계에서 바로 출발하면 안 된다'
    assert gate.update(TARGET_GAP + bad * (RESTART - 0.01)) > 0.0


@pytest.mark.parametrize('role', ['leader', 'follower'])
def test_reversed_order_stops_both(role):
    """앞뒤가 바뀌었으면 어느 쪽도 움직이면 안 된다."""
    assert GapGate(role).update(-0.5) == 0.0


def test_status_round_trip():
    """보낸 상태를 그대로 읽고, 믿을 수 없는 상태는 모두 거부해야 한다."""
    text = make_status('leader', 1000.5, (1.0, 2.0, 0.3), 'PATROL', False, True)
    assert read_status(text, 'leader') == {
        'seconds': 1000.5, 'xy': (1.0, 2.0), 'state': 'PATROL', 'is_docked': False}
    assert read_status(text, 'follower') is None
    for change in ({'localization_ok': False}, {'timestamp': '2027-01-02T10:00:00'},
                   {'map_position': {'x': math.nan, 'y': 0}}, {'map_position': None},
                   {'type': 'mission_ack'}):
        assert read_status(json.dumps({**json.loads(text), **change}), 'leader') is None
    assert read_status('broken', 'leader') is None
    assert read_status('[]', 'leader') is None


def test_only_peer_is_erased():
    """2m 앞의 상대만 지우고, 벽과 상대가 아닌 물체, 바로 앞의 상대는 남겨야 한다."""
    step = math.radians(1)
    ranges = np.full(360, 3.0)
    ranges[88:93] = 1.85   # 90도 방향 2m의 상대 표면
    ranges[178:183] = 1.5  # 다른 장애물
    ranges[0] = np.inf
    result = erase_peer(ranges, 0.0, step, (0.0, 2.0))
    assert np.isinf(result[88:93]).all()
    assert np.array_equal(np.delete(result, range(88, 93)), np.delete(ranges, range(88, 93)))
    near = np.full(360, 0.3)
    assert np.isfinite(erase_peer(near, 0.0, step, (0.0, 0.5))).all()
