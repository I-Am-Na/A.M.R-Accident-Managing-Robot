"""
===============================================================================
[파일 역할] 주행·경고 노드가 공유 객체 없이 내부 메시지만으로 연결되는지 확인한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 모의 응답 발행 → JSON 역직렬화 → 경고 시작과 승인 처리
[입출력 계약] 입력은 도착 알림과 종료 승인, 출력은 모의 발행기 호출이다.
             잘못된 도착 알림이나 실패 응답에서 후방 경고를 시작하지 않는다.
[의존성/참고] pytest, Jazzy, 계약 V1.1 §3.1
[실행 조건] 실제 로봇, ROS 네트워크와 액션 서버에 연결하지 않는다.
===============================================================================
"""

import json
from unittest.mock import Mock

import pytest
from std_msgs.msg import String

from patrol_and_deploy_node import PatrolAndDeploy
from r2_warning_node import WarningNode


@pytest.mark.parametrize("status", ["ACCEPTED", "FAILED"])
def test_no_arrival_for_intermediate_or_failed_goal(status):
    """도착 전과 실패 시 브리지 응답만 전달된다."""
    drive = Mock()
    drive.switch.ack.return_value = {"status": status}
    PatrolAndDeploy.report(drive, status, "test")
    drive.ack.publish.assert_called_once()
    drive.arrived.publish.assert_not_called()


def test_independent_callbacks():
    """도착을 별도 프로세스에 전달할 수 있도록 두 콜백 사이에 JSON 메시지만 둔다."""
    drive, alert = Mock(), Mock()
    command = {"type": "dispatch_emergency", "event_id": "E1"}
    ack = {"status": "ARRIVED", "event_id": "E1"}
    drive.switch.command = command
    drive.switch.ack.return_value = ack
    PatrolAndDeploy.report(drive, "ARRIVED", "test")
    packet = drive.arrived.publish.call_args.args[0]
    WarningNode.arrive(alert, packet)
    alert.warning.start.assert_called_once_with(command, ack)
    assert alert.warning.start.call_args.args[0] is not command


def test_bad_input_and_approval():
    """잘못된 입력과 승인 거절은 정지 통지로 이어지지 않는다."""
    alert = Mock()
    WarningNode.arrive(alert, String(data="{}"))
    alert.warning.start.assert_not_called()
    msg = String(data=json.dumps({"type": "return_dock"}))
    alert.warning.approve.return_value = False
    WarningNode.approve(alert, msg)
    alert.stopped.publish.assert_not_called()
    alert.warning.approve.return_value = True
    WarningNode.approve(alert, msg)
    alert.stopped.publish.assert_called_once_with(msg)
