"""
===============================================================================
[파일 역할] R2가 비상 배치에 성공하면 후방 주의음을 시작하고 위험 감지 시 긴급 사이렌으로 바꾼다.
[소속 파트] robot / amr_navigation, 사건 한 건의 후방 경고 제어
[핵심 로직] 도착 확인 → 주의음 반복 → 동일 사건의 위험 신호로 즉시 격상 → 승인 시 종료
[입출력 계약] 입력은 검증된 dispatch_emergency, 자체 mission_ack, R2 evade_signal 및
             인증된 관제 브리지가 전달한 return_dock이다. 출력은 /cmd_audio다.
[의존성/참고] ROS 2 Jazzy, irobot_create_msgs, SDD §3, 계약 V1.1 §2·3.1
[실행 조건] 주행 또는 시험 노드의 단일 실행기에서 호출한다. 전체 FSM과 복귀 주행은 호출자가 관리한다.
===============================================================================
"""

import math
from datetime import datetime

from builtin_interfaces.msg import Duration
from irobot_create_msgs.msg import AudioNote, AudioNoteVector


class R2Warning:
    """한 사건의 경고를 관리한다. 승인 누락이나 잘못된 명령으로 자동 종료하지 않는다."""

    def __init__(self, node):
        """경고 노드에 발행기를 미리 등록한다. ROS 초기화 오류는 호출자에게 전달한다."""
        self.node = node
        # RELIABLE·VOLATILE, 깊이 1로 이전 경고가 재연결 시 쌓여 울리지 않게 한다.
        self.audio = node.create_publisher(AudioNoteVector, "/cmd_audio", 1)
        self.emergency = False
        self.event_id = None
        self.timer = None

    def start(self, command, ack):
        """검증된 배치와 자체 도착 응답이 일치할 때 한 번만 시작하고 성공 여부를 돌려준다."""
        if (
            self.timer is not None
            or not isinstance(command, dict)
            or command.get("event_id") == self.event_id
            or not isinstance(ack, dict)
            or command.get("type") != "dispatch_emergency"
            or not isinstance(command.get("event_id"), str)
            or not command["event_id"].strip()
            or command.get("target_robot") != "R2"
            or command.get("role") != "REAR_GUARD"
            or command.get("enable_warning") is not True
            or ack.get("type") != "mission_ack"
            or ack.get("robot_id") != "R2"
            or ack.get("event_id") != command["event_id"]
            or ack.get("mission") != "DISPATCH_EMERGENCY"
            or ack.get("status") != "ARRIVED"
        ):
            return False
        # 분리된 노드로 넘어온 알림을 모두 검증한 후에만 사건을 점유한다.
        try:
            arrival = datetime.fromisoformat(ack.get("timestamp"))
        except (TypeError, ValueError):
            return False
        if arrival.tzinfo is None:
            return False
        # 이전 사건의 긴급 패턴을 다음 사건으로 넘기지 않는다.
        self.emergency = False
        self.arrived_at = arrival
        self.event_id = command["event_id"]
        # 계약 §2의 최대 간격 3초에 여유를 둔다. Gazebo에서는 노드의 /clock을 따른다.
        self.timer = self.node.create_timer(0.65, self._beep)
        self._beep()
        return True

    def escalate(self, signal):
        """같은 사건의 유효한 R2 접근 경보만 한 번 격상한다. 중복과 승인 후 입력은 무시한다."""
        if (
            self.timer is None
            or self.emergency
            or not isinstance(signal, dict)
            or signal.get("type") != "evade_signal"
            or signal.get("robot_id") != "R2"
            or signal.get("event_id") != self.event_id
        ):
            return False
        try:
            observed = datetime.fromisoformat(signal["timestamp"])
            if observed.tzinfo is None or observed < self.arrived_at:
                return False
            fields = ("ttc_sec", "tte_sec", "approach_speed_mps", "confidence")
            if not all(
                type(signal[k]) in (float, int) and math.isfinite(signal[k]) and signal[k] >= 0
                for k in fields
            ):
                return False
            if signal["approach_speed_mps"] <= 0 or not 0 < signal["confidence"] <= 1:
                return False
            # SDD §3의 두 위험 조건 중 하나라도 충족하면 즉시 전환한다.
            if signal["ttc_sec"] > 3.0 and signal["tte_sec"] > 5.5:
                return False
        except (KeyError, TypeError, ValueError, OverflowError):
            return False
        self.emergency = True
        # 기존 타이머 한 개만 재사용해 다음 주의음 발행과 겹치지 않게 한다.
        self.timer.reset()
        self._beep()
        return True

    def _beep(self):
        """현재 단계의 한 주기를 덮어쓴다. 승인 이후 대기 중인 콜백은 발행하지 않는다."""
        if self.timer is None:
            return
        if self.emergency:
            # Create 3 부저의 이산 주파수로 640 ms 동안 상승·하강하는 사이렌을 만든다.
            frequencies = (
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
            )
            duration_ns = 40_000_000
        else:
            frequencies = (1040, 680)
            duration_ns = 280_000_000
        notes = [
            AudioNote(frequency=hz, max_runtime=Duration(nanosec=duration_ns)) for hz in frequencies
        ]
        msg = AudioNoteVector(notes=notes, append=False)
        msg.header.stamp = self.node.get_clock().now().to_msg()
        self.audio.publish(msg)

    def approve(self, command):
        """관제의 동일 사건 종료 승인이면 True를 반환한다. 조기·중복·불완전 승인은 무시한다."""
        if self.timer is None or not isinstance(command, dict):
            return False
        operator = command.get("operator_id")
        if (
            command.get("type") != "return_dock"
            or command.get("event_id") != self.event_id
            or not isinstance(operator, str)
            or not operator.strip()
        ):
            return False
        # WS의 절대 시각끼리 비교한다. 주행 중 보낸 승인이 지연 도착해도 경고를 유지한다.
        try:
            approved_at = datetime.fromisoformat(command.get("timestamp"))
        except (TypeError, ValueError):
            return False
        if approved_at.tzinfo is None or approved_at < self.arrived_at:
            return False
        self.node.destroy_timer(self.timer)
        self.timer = None
        return True
