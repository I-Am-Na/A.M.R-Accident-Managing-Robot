"""
===============================================================================
[파일 역할] 비상 명령 검증과 순찰 취소 순서를 실제 로봇 없이 재현한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 순찰 취소와 R1 경유 성공·실패·지연에 따른 목표 요청 순서를 검사한다.
[입출력 계약] 입력은 R1·R2 모의 배치 명령, 가상 시각, Nav2 응답이다.
             출력은 pytest 판정이며 ROS 통신이나 로봇 구동은 하지 않는다.
[의존성/참고] Jazzy 액션 메시지, pytest, SDD §3.1.2·4.3, 계약 §3.1
[실행 조건] ROS 2 Jazzy 환경을 불러온 뒤 setup.py가 있는 폴더에서 python3 -m pytest로 실행한다.
===============================================================================
"""

from concurrent.futures import Future
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time

from amr_navigation.emergency_dispatch import EmergencyDispatch, validate_dispatch

CMD = {
    "type": "dispatch_emergency",
    "event_id": "TEST-01",
    "target_robot": "R2",
    "role": "REAR_GUARD",
    "target_pose": {"x": -1.1, "y": 0.94, "yaw": 0},
    "enable_warning": True,
}


@pytest.mark.parametrize(
    "change",
    [
        {"type": "incident_detected"},
        {"target_robot": "R1"},
        {"role": "other"},
        {"event_id": "   "},
        {"enable_warning": 1},
        {"target_pose": {}},
        {"target_pose": {"x": True, "y": 1, "yaw": 0}},
        {"target_pose": {"x": float("nan"), "y": 1, "yaw": 0}},
    ],
)
def test_reject_command(change):
    """필드 하나가 잘못된 명령은 취소 요청 전에 거절한다."""
    with pytest.raises(ValueError):
        validate_dispatch(CMD | change, "R2", "REAR_GUARD")


@pytest.fixture
def mission():
    """시각을 직접 제어할 수 있는 순찰 목표와 아직 도착하지 않은 취소 응답을 만든다."""
    nav, clock, patrol = Mock(), Mock(), Mock()
    clock.now.return_value.nanoseconds = 0
    clock.now.return_value.to_msg.return_value = Time()
    patrol.goal_id = "A"
    patrol.cancel_goal_async.return_value = Future()
    nav.send_goal_async.return_value = Future()
    return EmergencyDispatch(
        nav, clock, patrol, Future(), CMD, validate_dispatch(CMD, "R2", "REAR_GUARD")
    )


def canceled(mission, status=GoalStatus.STATUS_CANCELED):
    """취소 접수와 기존 목표의 실제 종료 상태를 따로 설정한다."""
    mission.cancel.set_result(Obj(return_code=0, goals_canceling=[Obj(goal_id="A")]))
    assert not mission.poll()
    mission.nav.send_goal_async.assert_not_called()
    mission.patrol_result.set_result(Obj(status=status))


def test_one_new_goal_after_cancel(mission):
    """CANCELED 이후에만 B를 한 번 보내고, 동일 사건의 응답을 만든다."""
    assert not mission.poll()
    canceled(mission)
    assert not mission.poll()
    assert not mission.poll()
    mission.nav.send_goal_async.assert_called_once()
    pose = mission.nav.send_goal_async.call_args.args[0].pose
    assert pose.header.frame_id == "map"
    assert (pose.pose.position.x, pose.pose.position.y, pose.pose.orientation.w) == (
        -1.1,
        0.94,
        1.0,
    )
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    mission.request.set_result(handle)
    assert not mission.poll()
    mission.result.set_result(Obj(status=GoalStatus.STATUS_SUCCEEDED, result=Obj(error_code=0)))
    assert mission.poll()
    assert mission.ack("ARRIVED", "ok")["event_id"] == CMD["event_id"]


@pytest.mark.parametrize("code,goal", [(1, "A"), (0, "다른 목표")])
def test_wrong_cancel(mission, code, goal):
    """취소 거절이나 목표 ID 불일치 시 새 목표를 차단한다."""
    mission.cancel.set_result(Obj(return_code=code, goals_canceling=[Obj(goal_id=goal)]))
    with pytest.raises(RuntimeError):
        mission.poll()
    mission.nav.send_goal_async.assert_not_called()


def test_arrival_race(mission):
    """취소와 동시에 기존 목표가 성공한 경우 취소 성공으로 간주하지 않는다."""
    canceled(mission, GoalStatus.STATUS_SUCCEEDED)
    with pytest.raises(RuntimeError):
        mission.poll()
    mission.nav.send_goal_async.assert_not_called()


def test_cancel_timeout(mission):
    """취소 응답 지연 시 뒤늦은 비상 목표 실행을 차단한다."""
    mission.clock.now.return_value.nanoseconds = 2_000_000_001
    with pytest.raises(TimeoutError):
        mission.poll()
    mission.nav.send_goal_async.assert_not_called()


def test_rejected_goal(mission):
    """거절된 비상 목표를 도착으로 처리하지 않는다."""
    canceled(mission)
    assert not mission.poll()
    mission.request.set_result(Obj(accepted=False))
    with pytest.raises(RuntimeError):
        mission.poll()


def test_deployment_timeout(mission):
    """기존 목표 취소에 걸린 시간을 포함해 배치 20초 초과를 판정한다."""
    canceled(mission)
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    mission.nav.send_goal_async.return_value.set_result(handle)
    assert not mission.poll()
    mission.clock.now.return_value.nanoseconds = 20_000_000_001
    with pytest.raises(TimeoutError):
        mission.poll()


@pytest.mark.parametrize("outcome", ["arrived", "blocked", "timeout"])
def test_shoulder_then_lane(mission, outcome):
    """R1의 갓길 경유는 배치 완료가 아니다. 실패하면 차선에 진입하지 않고 총 20초 제한을 유지한다."""
    mission.command = CMD | {"target_robot": "R1", "role": "LAB_FRONT", "enable_warning": False}
    mission.target = (3.05, 0.0, 3.141592653589793)
    mission.via = (1.70, -0.94, 0.0)
    first, second = Future(), Future()
    mission.nav.send_goal_async.side_effect = [first, second]
    canceled(mission)
    assert not mission.poll()
    assert mission.nav.send_goal_async.call_args.args[0].pose.pose.position.y == -0.94
    via_result = Future()
    first.set_result(Obj(accepted=True, get_result_async=lambda: via_result))
    assert not mission.poll()
    mission.clock.now.return_value.nanoseconds = 9_000_000_000
    status = GoalStatus.STATUS_ABORTED if outcome == "blocked" else GoalStatus.STATUS_SUCCEEDED
    via_result.set_result(Obj(status=status, result=Obj(error_code=0)))
    if outcome == "blocked":
        with pytest.raises(RuntimeError):
            mission.poll()
        assert mission.nav.send_goal_async.call_count == 1
        return
    assert not mission.poll()
    assert mission.nav.send_goal_async.call_count == 2
    assert mission.nav.send_goal_async.call_args.args[0].pose.pose.position.x == 3.05
    final = Future()
    second.set_result(Obj(accepted=True, get_result_async=lambda: final))
    assert not mission.poll()
    if outcome == "timeout":
        mission.clock.now.return_value.nanoseconds = 20_000_000_001
        with pytest.raises(TimeoutError):
            mission.poll()
        return
    final.set_result(Obj(status=GoalStatus.STATUS_SUCCEEDED, result=Obj(error_code=0)))
    assert mission.poll()
