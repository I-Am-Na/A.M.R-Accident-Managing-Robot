"""
===============================================================================
[파일 역할]    차로 계산과 road_observation 내용 단위 시험
[소속 파트]    vision
[핵심 로직]    가상 도로 그림으로 차로 번호를 검사하고, 믿을 수 없을 때 valid=false인지 확인.
               모델과 로봇은 쓰지 않는다.
[입출력 계약]  없음
[의존성/참고]  pytest, rclpy(ROS를 source한 터미널), lane_lines.py, road_observation_node.py
===============================================================================
"""

from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/vision_r1"))
from vision_r1 import lane_lines as L  # noqa: E402


def road_picture(truth):
    """truth(Lanes)대로 빨간 선과 점선을 그린 가상 영상"""
    img = np.full((L.H, L.W, 3), 130, np.uint8)
    for y in range(int(L.HORIZON) + 20, L.H):
        w = max(1, (y - L.HORIZON) * 0.05)
        for k in range(truth.n):
            if k == 0 or (100 / (y - L.HORIZON)) % 1 < 0.5:
                x = truth.line(k, y)
                cv2.line(img, (int(x - w), y), (int(x + w), y), (50, 40, 220) if k == 0 else (235, 235, 235), 1)
    return img


def test_three_lanes_with_red_line():
    """빨간 선이 보이면 갓길(0)과 1~3차로를 맞혀야 한다."""
    truth = L.Lanes(True, 420.0, 0.9, -1)
    found = L.find_lanes(road_picture(truth))
    assert found.ok and found.red_seen
    assert [found.lane(truth.line(k, 400), 400) for k in (-0.5, 0.5, 1.5, 2.5)] == [0, 3, 2, 1]


def test_hidden_car_is_unknown():
    """앞 물체에 많이 가려진 차는 바닥에 닿은 곳이 안 보이므로 번호를 말하지 않아야 한다."""
    found = L.find_lanes(road_picture(L.Lanes(True, 420.0, 0.9, -1)))
    car = (300, 300, 400, 380)
    assert found.car_lane(car)
    assert found.car_lane(car, [(290, 320, 390, 420)]) is None


def test_count_from_wall_without_red_line():
    """벽을 바로 보고 있어 빨간 선이 없으면 벽에서부터 점선을 세야 한다."""
    truth = L.Lanes(True, 5000.0, -1.6, -1)
    img, seg = np.full((L.H, L.W, 3), 130, np.uint8), np.ones((L.H, L.W), np.uint8)
    ys = np.arange(L.H)
    for x in range(L.W):
        k = np.where(ys > L.HORIZON + 8, truth.offset(x, np.maximum(ys, L.HORIZON + 8)), 99)
        seg[k > L.WALL[3], x] = 0
        if x % 200 < 120:
            img[(abs(k - 1) < 0.04) | (abs(k - 2) < 0.04), x] = 235
    img[seg == 0] = (90, 130, 170)      # 갈색 벽
    found = L.from_wall(img, *L.wall_edge(img, seg))
    assert found.ok and [found.lane(300, y) for y in (350, 400, 470)] == [truth.lane(300, y) for y in (350, 400, 470)]


def test_empty_floor_and_two_lane_numbers():
    """선이 없으면 답하지 않고, 2차로 구간은 벽 쪽이 1차로여야 한다."""
    assert not L.find_lanes(np.full((L.H, L.W, 3), 130, np.uint8)).ok
    assert [L.Lanes(n=2).number(k) for k in (-0.5, 0.5, 1.5, 3)] == [0, 2, 1, None]


def test_message_is_safe_when_unsure():
    """차로를 모르면 lane_count는 null, 판단을 못 했으면 valid는 false여야 한다."""
    pytest.importorskip("rclpy")
    from vision_r1.road_observation_node import message
    seg = np.ones((480, 640), np.uint8)
    seg[:, 300:] = 2
    ok = message("R1", 10.0, 10.05, "OK", seg, SimpleNamespace(n=2))
    assert ok["valid"] and ok["lane_count"] == 2 and ok["road_visible"] and ok["shoulder_visible"] and ok["latency_ms"] == 50.0
    unsure = message("R1", 10.0, 10.05, "SEG_ONLY", seg, SimpleNamespace(n=3))
    assert unsure["valid"] and unsure["lane_count"] is None
    lost = message("R1", 0.0, 10.0, fault="no_image")
    assert not lost["valid"] and lost["reason"] == "no_image" and not lost["road_visible"]


def test_regions_match_lanes_and_hide_when_unsure():
    """차로 영역이 차로 번호와 맞고, 차로를 모르면 도로와 갓길만 나와야 한다."""
    pytest.importorskip("torch")
    from vision_r1.road_perception import regions
    truth = L.Lanes(True, 420.0, 0.9, -1)
    yy, xx = np.mgrid[:L.H, :L.W]
    k = truth.offset(xx, np.maximum(yy, L.HORIZON + 9))
    seg = np.where(yy < 260, 0, np.where(k >= 0, 1, 2))
    got = regions("OK", seg, truth)
    assert set(got) == {"road", "shoulder", "lane_1", "lane_2", "lane_3"}
    for i, name in ((0.5, "lane_3"), (1.5, "lane_2")):
        assert cv2.pointPolygonTest(np.array(got[name]), (float(truth.line(i, 400)), 400.0), False) > 0
    assert set(regions("SEG_ONLY", seg, truth)) == {"road", "shoulder"}
    assert regions("UNKNOWN", seg, truth) == {}
