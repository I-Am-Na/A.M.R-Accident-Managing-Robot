"""
===============================================================================
[파일 역할] 팀 순찰 노드를 상속해 관제 배치와 순찰 사이의 제어권 인계를 담당한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 순찰 중단 → 기존 목표 콜백 무효화 → 배치 중 일반 목표 차단 → 도킹 후 해제
[입출력 계약] 기존 주행 액션과 순찰 서비스 이름을 유지한다. 관제 JSON과 도착 응답은
             EmergencyController가 /amr/ws_command, /amr/mission_ack로 처리한다.
[의존성/참고] ROS 2 Jazzy, PatrolAndDeployNode, EmergencyController, 계약 §3.1
[실행 조건] emergency_patrol.launch.py에서 로봇당 한 인스턴스만 실행한다.
===============================================================================
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.time import Time

from amr_navigation.emergency_controller import EmergencyController
from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode


class EmergencyPatrolNode(PatrolAndDeployNode):
    """부모의 순찰 알고리즘과 Nav2 클라이언트를 공유하는 관제용 주행 노드."""

    def __init__(self):
        """부모가 등록한 센서와 순찰 서비스에 비상 제어기를 연결한다."""
        super().__init__()
        self._pose_stamp = 0
        self.emergency = EmergencyController(self, self.get_parameter('semantic_map').value)

    def release_patrol(self):
        """취소 요청의 결과는 배치 제어기가 추적하고, 늦은 순찰·회전 콜백은 무효화한다."""
        self._end_patrol('관제 비상 배치')
        self._goal_id += 1
        self._moving = self._curving = self._parking = False
        self._goal_handle = self._after_spin = None

    def _on_mask(self, msg):
        """임시 통로를 일반 순찰 지도에 반영하지 않는다. 순찰 중 불일치하면 정지한다."""
        gate = self.emergency.corridor
        if gate and not gate.observe(msg):
            if self._patrolling:
                self.cancel_goal('순찰 금지 지도 불일치')
            return
        super()._on_mask(msg)

    def _on_pose(self, msg):
        """배치 이후 map 기준 위치인지 확인할 측정 시각을 보존한다."""
        self._pose_stamp = (Time.from_msg(msg.header.stamp).nanoseconds
                            if msg.header.frame_id == 'map' else 0)
        super()._on_pose(msg)

    def _on_start_patrol(self, request, response):
        """사건 처리 중 순찰 재시작을 거부하고 평상시에는 부모의 검사를 따른다."""
        if self.emergency.blocked:
            response.success = False
            response.message = '관제 정지 또는 사건 처리 중입니다.'
            return response
        return super()._on_start_patrol(request, response)

    def send_shoulder_goal(self, x, y, yaw, parking=False):
        """배치·정지 중 일반 목표가 비상 목표를 덮지 못하게 한다."""
        if self.emergency.blocked:
            return False
        return super().send_shoulder_goal(x, y, yaw, parking)

    def cancel_goal(self, reason='주행을 취소했습니다.'):
        """정지 서비스와 관제 중단을 모두 배치 및 순찰에 전달한다."""
        self.emergency.abort(reason)
        super().cancel_goal(reason)


def main():
    """단일 실행기에서 순찰과 관제 콜백을 직렬 처리한다."""
    rclpy.init()
    node = EmergencyPatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
