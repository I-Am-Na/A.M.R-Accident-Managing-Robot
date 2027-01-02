"""
===============================================================================
[파일 역할] R2 후방 경고의 시작·격상·반복·종료 조건을 로봇 없이 검증한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 배치와 도착 응답 조합 → 위험 신호 검사 → 모의 타이머 실행 → 관제 승인 전후 발행 수 비교
[입출력 계약] 입력은 계약 §3.1의 배치·도착·위험·종료 메시지다.
             출력은 /cmd_audio에 보낼 실제 메시지와 타이머 호출에 대한 pytest 판정이다.
[의존성/참고] ROS 2 Jazzy, pytest, 계약 V1.1 §2·3.1
[실행 조건] ROS 통신과 실제 소리 출력 없이 단일 실행기의 콜백 순서를 재현한다.
===============================================================================
"""

from unittest.mock import Mock

import pytest
from builtin_interfaces.msg import Time
from irobot_create_msgs.msg import AudioNoteVector

from amr_navigation.r2_warning import R2Warning

DISPATCH = {
    "type": "dispatch_emergency",
    "event_id": "E1",
    "target_robot": "R2",
    "role": "REAR_GUARD",
    "enable_warning": True,
    "target_pose": {"x": 1, "y": 0, "yaw": 0},
}
ACK = {
    "type": "mission_ack",
    "mission": "DISPATCH_EMERGENCY",
    "event_id": "E1",
    "robot_id": "R2",
    "status": "ARRIVED",
    "timestamp": "2026-12-30T01:00:00.000Z",
}
APPROVAL = {
    "type": "return_dock",
    "event_id": "E1",
    "operator_id": "op_01",
    "timestamp": "2026-12-30T10:01:00+09:00",
}


@pytest.fixture
def warning():
    """모의 노드의 시각만 고정하고 실제 부저 메시지 자료형을 사용한다."""
    node = Mock()
    node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=20)
    return R2Warning(node)


@pytest.mark.parametrize(
    "cmd, ack",
    [
        ({"enable_warning": False}, {}),
        ({"target_robot": "R1"}, {"robot_id": "R1"}),
        ({"role": "FRONT"}, {}),
        ({}, {"status": "ACCEPTED"}),
        ({}, {"status": "FAILED"}),
        ({}, {"mission": "RETURN_DOCK"}),
        ({}, {"event_id": "E2"}),
        ({}, {"robot_id": "R1"}),
    ],
)
def test_requires_r2_arrival(warning, cmd, ack):
    """잘못된 대상·사건·임무·상태에서는 첫 소리와 반복 예약을 모두 차단한다."""
    assert not warning.start(DISPATCH | cmd, ACK | ack)
    warning.audio.publish.assert_not_called()
    warning.node.create_timer.assert_not_called()


@pytest.mark.parametrize(
    "bad",
    [
        None,
        {},
        APPROVAL | {"type": "safe_hold"},
        APPROVAL | {"event_id": "E2"},
        APPROVAL | {"operator_id": " "},
        APPROVAL | {"operator_id": 1},
        APPROVAL | {"timestamp": None},
        APPROVAL | {"timestamp": "invalid"},
        APPROVAL | {"timestamp": "2026-12-30T10:01:00"},
        APPROVAL | {"timestamp": "2026-12-30T09:59:59+09:00"},
    ],
)
def test_invalid_approval_keeps_warning(warning, bad):
    """승인 누락·오류와 도착 전 발송된 명령은 다음 경고음을 막지 못한다."""
    assert warning.start(DISPATCH, ACK)
    assert not warning.approve(bad)
    warning.node.create_timer.call_args.args[1]()
    assert warning.audio.publish.call_count == 2
    warning.node.destroy_timer.assert_not_called()


def test_repeat_until_approved(warning):
    """동일 사건 재전송과 타이머 지연 호출에도 한 번만 시작하고 승인 뒤에는 발행하지 않는다."""
    assert not warning.approve(APPROVAL)
    assert warning.start(DISPATCH, ACK)
    assert not warning.start(DISPATCH, ACK)
    warning.node.create_publisher.assert_called_once_with(AudioNoteVector, "/cmd_audio", 1)
    warning.node.create_timer.assert_called_once()
    interval, tick = warning.node.create_timer.call_args.args
    assert interval == 0.65
    assert warning.audio.publish.call_count == 1
    msg = warning.audio.publish.call_args.args[0]
    assert not msg.append and len(msg.notes) == 2
    assert [n.frequency for n in msg.notes] == [1040, 680]
    assert all(n.max_runtime.nanosec == 280_000_000 for n in msg.notes)
    for _ in range(60):
        tick()
    assert warning.approve(APPROVAL)
    warning.node.destroy_timer.assert_called_once_with(warning.node.create_timer.return_value)
    assert not warning.approve(APPROVAL)
    assert not warning.start(DISPATCH, ACK)
    tick()
    assert warning.audio.publish.call_count == 61


@pytest.mark.parametrize("stamp", [None, "2026-12-30", "invalid"])
def test_invalid_arrival_does_not_block_retry(warning, stamp):
    """도착 시각이 잘못된 알림 뒤에도 같은 사건의 정상 도착과 승인을 처리한다."""
    assert not warning.start(DISPATCH, ACK | {"timestamp": stamp})
    warning.audio.publish.assert_not_called()
    assert warning.start(DISPATCH, ACK)
    assert warning.approve(APPROVAL)


RISK = {
    "type": "evade_signal",
    "robot_id": "R2",
    "event_id": "E1",
    "timestamp": "2026-12-30T01:00:02.000Z",
    "ttc_sec": 3.0,
    "tte_sec": 6.0,
    "approach_speed_mps": 0.5,
    "confidence": 0.96,
}


@pytest.mark.parametrize("patch", [{}, {"ttc_sec": 3.4, "tte_sec": 5.5}])
def test_immediate_siren_until_approved(warning, patch):
    """두 임계값에서 즉시 덮어쓰고 반복 신호가 와도 타이머를 중복 등록하지 않는다."""
    assert not warning.escalate(RISK)
    assert warning.start(DISPATCH, ACK)
    tick = warning.node.create_timer.call_args.args[1]
    assert warning.escalate(RISK | patch)
    assert not warning.escalate(RISK)
    warning.timer.reset.assert_called_once()
    warning.node.create_timer.assert_called_once()
    assert warning.audio.publish.call_count == 2
    assert not warning.approve(APPROVAL | {"event_id": "WRONG"})
    for _ in range(4):
        tick()
    for call in warning.audio.publish.call_args_list[1:]:
        vector = call.args[0]
        assert not vector.append
        assert [n.frequency for n in vector.notes] == [
            760,
            875,
            990,
            1105,
            1220,
            1335,
            1450,
            1565,
            1680,
            1565,
            1450,
            1335,
            1220,
            1105,
            990,
            875,
        ]
        assert all(n.max_runtime.nanosec == 40_000_000 for n in vector.notes)
    assert warning.approve(APPROVAL)
    tick()
    assert not warning.escalate(RISK)
    assert warning.audio.publish.call_count == 6


@pytest.mark.parametrize(
    "bad",
    [
        None,
        {},
        {"type": "evade_command"},
        {"robot_id": "R1"},
        {"event_id": "E2"},
        {"timestamp": "2026-12-30T00:59:59Z"},
        {"timestamp": "2026-12-30T01:00:02"},
        {"ttc_sec": 3.01, "tte_sec": 5.51},
        {"ttc_sec": False},
        {"ttc_sec": -1},
        {"tte_sec": float("inf")},
        {"confidence": 0},
        {"approach_speed_mps": 0},
    ],
)
def test_invalid_risk_stays_normal(warning, bad):
    """다른 사건·로봇·불완전한 자료·기준 미달은 주의음에 영향을 주지 않는다."""
    assert warning.start(DISPATCH, ACK)
    assert not warning.escalate(RISK | bad if bad else bad)
    warning.timer.reset.assert_not_called()
    warning.node.create_timer.call_args.args[1]()
    assert [n.frequency for n in warning.audio.publish.call_args.args[0].notes] == [1040, 680]
