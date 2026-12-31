"""
===============================================================================
[파일 역할] Gazebo의 모의 도착·위험·승인 메시지를 경고 로직에 전달한다.
[소속 파트] robot / amr_navigation, 시험 전용, 실물에서 실행 금지
[핵심 로직] 내부 도착 알림 검사 → 주의음 → 긴급 사이렌 → 관제 종료 승인 시 해제
[입출력 계약] 내부 ~/arrived, ~/evade_signal, ~/return_dock은 String JSON이다.
             출력은 /cmd_audio(AudioNoteVector)와 내부 ~/stopped(String)다.
[의존성/참고] r2_warning.py, 계약 V1.1 §2·3.1 및 SDD의 HANDOVER 조건
[실행 조건] 로컬 도메인 83에서만 실행한다. Nav2나 주행 모듈에 의존하지 않는다.
             사건마다 한 번 실행하며 단일 실행기에서 도착·종료 콜백을 순차 처리한다.
===============================================================================
"""

import json
import os
import sys
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from r2_warning import R2Warning


class WarningNode(Node):
    """R2 도착·위험·승인 알림을 처리한다. 누락되거나 잘못된 승인으로 경고를 끄지 않는다."""

    def __init__(self):
        """이전 사건을 재생하지 않도록 RELIABLE·VOLATILE로 내부 단발 신호를 연결한다."""
        super().__init__("r2_warning")
        if (self.context.get_domain_id() != 83 or not self.get_parameter("use_sim_time").value
                or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("ROS_STATIC_PEERS")):
            raise RuntimeError("로컬 Gazebo R2 시험에서만 실행할 수 있습니다.")
        self.warning = R2Warning(self)
        self.stopped = self.create_publisher(String, "~/stopped", 1)
        self.create_subscription(String, "~/arrived", self.arrive, 1)
        # PC 2 내부에서 관제에 보내는 기존 JSON을 복사해 받는다. PC 3의 회신을 기다리지 않는다.
        self.create_subscription(String, "~/evade_signal", self.risk, 5)
        self.create_subscription(String, "~/return_dock", self.approve, 5)

    def arrive(self, msg):
        """주행 담당이 검증한 배치와 도착 응답을 받는다. 불완전한 알림은 무시한다."""
        try:
            data = json.loads(msg.data)
            cmd, ack = data["dispatch"], data["ack"]
            if self.warning.start(cmd, ack):
                self.get_logger().info(f"후방 경고 시작 {cmd['event_id']}")
        except (KeyError, TypeError, ValueError, RecursionError):
            self.get_logger().warning("잘못된 도착 알림")

    def risk(self, msg):
        """내부 브리지가 전달한 R2 위험 신호만 사용한다. 형식 오류 시 현재 경고를 유지한다."""
        try:
            signal = json.loads(msg.data)
        except (ValueError, RecursionError):
            return
        if self.warning.escalate(signal):
            self.get_logger().info(f"R2 긴급 사이렌 전환 {self.warning.event_id}")

    def approve(self, msg):
        """동일 사건의 승인만 처리하고 정지 사실을 알린다. 조기·중복 승인은 버린다."""
        try:
            cmd = json.loads(msg.data)
        except (ValueError, RecursionError):
            return
        if self.warning.approve(cmd):
            self.stopped.publish(msg)
        else:
            self.get_logger().warning("종료 승인 거절 · 경고 상태 유지")


if __name__ == "__main__":
    rclpy.init()
    node = WarningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
