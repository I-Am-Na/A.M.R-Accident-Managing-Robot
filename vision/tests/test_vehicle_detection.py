"""
===============================================================================
[파일 역할]    차량·사람 탐지의 해석, 중복 제거와 내보내는 내용 단위 시험
[소속 파트]    vision
[핵심 로직]    가짜 모델 출력으로 네모 해석과 중복 제거를 검사하고, 믿을 수 없을 때 valid=false인지 확인.
               학습된 모델과 로봇은 쓰지 않는다.
[입출력 계약]  없음
[의존성/참고]  pytest, torch, rclpy(ROS를 source한 터미널), vehicle_detector.py, vehicle_detection_node.py
===============================================================================
"""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/vision_common"))
from vision_common.vehicle_detector import decode, dedupe  # noqa: E402


def test_decode_scales_box_and_drops_low_confidence():
    """0~1 좌표를 화면 좌표로 바꾸고, 확신이 낮은 후보는 버려야 한다."""
    torch = pytest.importorskip("torch")
    logits = torch.tensor([[-9.0, 3.0, -9.0, -9.0], [-9.0, -9.0, -9.0, -2.0]])
    boxes = torch.tensor([[0.5, 0.5, 0.5, 0.5], [0.1, 0.1, 0.1, 0.1]])
    got = decode(logits, boxes, 640, 480, 0.4)
    assert len(got) == 1 and got[0][0] == 1
    assert got[0][2] == pytest.approx((160, 120, 480, 360))


def test_dedupe_keeps_one_label_per_car_but_not_person():
    """같은 차를 두 종류로 잡으면 확신이 높은 쪽만 남기고, 겹친 사람은 지우지 않아야 한다."""
    box = (100, 100, 200, 200)
    got = dedupe([(0, 0.5, box), (1, 0.8, box), (3, 0.6, box)])
    assert sorted(d[0] for d in got) == [1, 3]


def test_message_is_safe_when_unsure():
    """영상이 없으면 valid가 false여야 하고, 계산하지 않은 실제 위치는 null이어야 한다."""
    pytest.importorskip("rclpy")
    from vision_common.vehicle_detection_node import message
    ok = message("R1", 10.0, 10.05, [(7, 1, 0.91, (1, 2, 3, 4)), (None, 3, 0.5, (5, 6, 7, 8))])
    assert ok["valid"] and ok["latency_ms"] == 50.0
    assert [(t["track_id"], t["class"], t["position_m"]) for t in ok["tracks"]] == [(7, "vehicle_crash", None), (None, "person", None)]
    lost = message("R1", 0.0, 10.0, fault="no_image")
    assert not lost["valid"] and lost["reason"] == "no_image" and lost["tracks"] == []
