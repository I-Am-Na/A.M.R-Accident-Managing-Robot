"""
===============================================================================
[파일 역할] 실물 명령·응답 전달과 Gazebo 전용 메시지의 분리를 확인한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 도메인 확인 → 직접 응답과 시험용 발행 구분 → 도착·승인 검증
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
from lab_warning import WarningNode
from lab_drive import LabDrive


@pytest.mark.parametrize("status", ["ACCEPTED", "FAILED"])
def test_no_arrival_for_intermediate_or_failed_goal(status):
    """도착 전과 실패 시 브리지 응답만 전달된다."""
    drive = Mock()
    drive.switch.ack.return_value = {"status": status}
    PatrolAndDeploy.report(drive, status, "test")
    drive.send_ack.assert_called_once_with({"status": status})
    drive.warning.start.assert_not_called()


def test_independent_callbacks():
    """도착을 별도 프로세스에 전달할 수 있도록 두 콜백 사이에 JSON 메시지만 둔다."""
    drive, alert = Mock(), Mock()
    command = {"type": "dispatch_emergency", "event_id": "E1"}
    ack = {"status": "ARRIVED", "event_id": "E1"}
    drive.switch.command = command
    drive.switch.ack.return_value = ack
    LabDrive.record(drive, ack)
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


def test_arrived_direct():
    """같은 사건의 명령과 ACK를 R2에 직접 넘기고 브리지에는 ACK만 전달한다."""
    drive = Mock()
    PatrolAndDeploy.report(drive, "ARRIVED", "nav2_goal_reached")
    ack = drive.switch.ack.return_value
    drive.warning.start.assert_called_once_with(drive.switch.command, ack)
    drive.send_ack.assert_called_once_with(ack)


@pytest.mark.parametrize("robot,domain", [("R1", 3), ("R2", 4)])
def test_domain_separation(robot, domain, monkeypatch):
    """실물과 가상 노드는 서로의 환경에서 구동할 수 없다."""
    node = Mock(robot=robot, role="REAR_GUARD" if robot == "R2" else "FRONT")
    node.context.get_domain_id.return_value = domain
    node.get_parameter.return_value.value = False
    PatrolAndDeploy._check_environment(node)
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.delenv("ROS_DISCOVERY_SERVER", raising=False)
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    node.get_parameter.return_value.value = True
    with pytest.raises(RuntimeError):
        LabDrive._check_environment(node)
    node.context.get_domain_id.return_value = domain + 79
    LabDrive._check_environment(node)
    with pytest.raises(ValueError):
        PatrolAndDeploy._check_environment(node)


def test_ros_contract():
    """실물 모듈의 ROS 이름을 SDD의 지도와 계약 §2의 제어 인터페이스로 제한한다."""
    import ast
    from pathlib import Path

    endpoints = set()
    for path in Path(__file__).resolve().parents[1].glob("*.py"):
        for call in ast.walk(ast.parse(path.read_text())):
            if not isinstance(call, ast.Call):
                continue
            name = ast.unparse(call.func).split(".")[-1]
            if name in ("create_subscription", "create_publisher", "ActionClient"):
                index = 2 if name == "ActionClient" else 1
                endpoints.add((name, ast.literal_eval(call.args[index])))
    assert endpoints == {
        ("create_subscription", "/map"),
        ("create_publisher", "/cmd_vel"),
        ("create_publisher", "/cmd_audio"),
        ("ActionClient", "/navigate_to_pose"),
    }


def test_bridge_failure_stops():
    """응답 큐가 끊겨도 목표 취소와 정지 요청을 빠뜨리지 않는다."""
    drive = Mock()
    drive.send_ack.side_effect = ConnectionError("offline")
    drive._stop = lambda reason: PatrolAndDeploy._stop(drive, reason)
    drive.switch.handle = None
    PatrolAndDeploy.report(drive, "ACCEPTED", "cancel_patrol_requested")
    assert drive.hold is True
    drive.brake.publish.assert_called_once()
    drive.patrol.cancel_goal_async.assert_called_once()


def test_contract_round_trip():
    """계약 원문의 배치 명령을 사용해 응답 키, 직접 부저 전환 및 승인 종료까지 검증한다."""
    import re
    from pathlib import Path
    from emergency_dispatch import EmergencyDispatch
    from r2_warning import R2Warning
    from builtin_interfaces.msg import Time

    spec = (Path(__file__).resolve().parents[5] / "docs/interface-contract-v1.md").read_text()
    messages = {}
    for block in re.findall(r"^```json\n(.*?)\n```", spec, re.S | re.M):
        while block.strip():
            message, end = json.JSONDecoder().raw_decode(block.lstrip())
            messages[message["type"]] = message
            block = block.lstrip()[end:]
    drive = Mock(robot="R2", role="REAR_GUARD", hold=False, switch=None, via=())
    drive.get_clock.return_value.now.return_value.to_msg.return_value = Time()
    drive.result.done.return_value = False
    drive.warning = R2Warning(drive)
    drive.report = lambda *args: PatrolAndDeploy.report(drive, *args)
    PatrolAndDeploy.dispatch(drive, messages["dispatch_emergency"])
    assert isinstance(drive.switch, EmergencyDispatch)
    drive.report("ARRIVED", "nav2_goal_reached")
    accepted, arrived = [c.args[0] for c in drive.send_ack.call_args_list]
    assert [accepted["status"], arrived["status"]] == ["ACCEPTED", "ARRIVED"]
    assert set(arrived) == set(messages["mission_ack"])
    assert drive.warning.timer is not None
    assert drive.warning.escalate(dict(messages["evade_signal"], timestamp=arrived["timestamp"]))
    assert drive.warning.approve(dict(messages["return_dock"], timestamp=arrived["timestamp"]))
    assert drive.warning.timer is None
