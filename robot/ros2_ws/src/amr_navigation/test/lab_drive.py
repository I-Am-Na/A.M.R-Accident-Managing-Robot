"""
===============================================================================
[파일 역할] Gazebo의 모의 순찰·출동 입력을 주행 코드에 전달한다.
[소속 파트] robot / amr_navigation 시험 전용
[핵심 로직] 격리 확인 → 시험 토픽 연결 → 실제 배치 로직 호출 → 관측용 응답
[입출력 계약] 시험용 PoseStamped와 String을 받아 모의 관제와 경고 노드에 전달한다.
             실물용 브리지에서는 이 파일을 사용하지 않는다.
[의존성/참고] SDD §4.3, ROS 2 Jazzy, patrol_and_deploy_node.py
[실행 조건] 로컬 Gazebo 도메인 82·83과 모의 시각만 허용한다.
===============================================================================
"""
import json
import os
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from patrol_and_deploy_node import PatrolAndDeploy


class LabDrive(PatrolAndDeploy):
    """모의 관제와 별도 시험용 경고 노드 사이에서만 JSON 토픽을 사용한다."""

    def _rear_warning(self):
        """시험에서는 별도 경고 프로세스가 부저를 소유하므로 중복 발행을 피한다."""
        return None

    def _check_environment(self):
        """주행 발행기와 액션 클라이언트를 만들기 전에 모의 환경을 확인한다."""
        if (self.context.get_domain_id() != {"R1": 82, "R2": 83}[self.robot]
                or not self.get_parameter("use_sim_time").value
                or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("ROS_STATIC_PEERS")):
            raise RuntimeError("로컬 Gazebo 시험에서만 실행할 수 있습니다.")
    def __init__(self):
        """도메인이나 모의 시각이 맞지 않으면 시험 명령을 구독하지 않는다."""
        super().__init__(self.record)
        # 단발 시험 명령은 RELIABLE·VOLATILE로 늦게 연결된 구독자에게 재전달하지 않는다.
        self.ack = self.create_publisher(String, "~/mission_ack", 5)
        self.arrived = self.create_publisher(String, "~/arrived", 1)
        self.create_subscription(PoseStamped, "~/patrol_goal", self.start, 1)
        self.create_subscription(String, "~/dispatch", self.receive, 5)

    def receive(self, msg):
        """잘못된 시험 JSON은 기존 목표를 유지한 채 버린다."""
        try:
            cmd = json.loads(msg.data)
        except (ValueError, RecursionError):
            return
        self.dispatch(cmd)

    def record(self, ack):
        """시험 기록용 응답과 도착 시 한 번의 모의 경고 입력을 발행한다."""
        self.ack.publish(String(data=json.dumps(ack)))
        if ack["status"] == "ARRIVED":
            self.arrived.publish(String(data=json.dumps({"dispatch": self.switch.command, "ack": ack})))


if __name__ == "__main__":
    rclpy.init()
    node = LabDrive()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
