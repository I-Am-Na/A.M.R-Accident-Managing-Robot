"""
===============================================================================
[파일 역할] 사고 차량 기준 앞뒤 배치와 정차 방향을 주행 없이 검증한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 진행축과 차체 길이 변화 → 위치 투영 → R1 시선과 R2 후방 확인
[입출력 계약] 입력은 회전·평행 이동한 사고 차량 자세, 출력은 pytest 판정이다.
             계약 V1.1 §3.1의 target_pose에 맞는지 확인한다.
[의존성/참고] pytest, math, SDD의 후단 2.00±0.10 m
[실행 조건] ROS 2와 Gazebo 없이도 실행된다.
===============================================================================
"""

import math

import pytest

from amr_navigation.incident_targets import incident_targets


@pytest.mark.parametrize("yaw", [0, math.pi / 2, math.pi, -math.pi / 2, 3.0454])
@pytest.mark.parametrize("length,offset", [(0.6, -0.35), (1.2, 0.25)])
def test_heading(yaw, length, offset):
    """R1은 차량 중심, R2는 후속 차량 방향을 본다. 기준 거리는 앞단과 후단에서 잰다."""
    poses = incident_targets(3, -2, yaw, length, offset, 1.5)
    for robot, p in poses.items():
        dx, dy = p["x"] - 3, p["y"] + 2
        along = dx * math.cos(yaw) + dy * math.sin(yaw)
        assert along == pytest.approx(length / 2 + 1.5 if robot == "R1" else -length / 2 - 2)
        assert dy * math.cos(yaw) - dx * math.sin(yaw) == pytest.approx(offset)
        angle = math.atan2(-dy, -dx) if robot == "R1" else yaw + math.pi
        assert math.remainder(p["yaw"] - angle, math.tau) == pytest.approx(0)


@pytest.mark.parametrize("length", [0, -1, math.nan, True])
def test_bad_vehicle(length):
    """길이를 신뢰할 수 없는 차량은 배치 계산에서 배제한다."""
    with pytest.raises(ValueError):
        incident_targets(0, 0, 0, length, 0, 1)
