"""
===============================================================================
[파일 역할] STEP 3의 독립 관측기를 R1 임무 종료 후 다음 관측에 사용할 수 있게 한다.
[소속 파트] robot / amr_navigation
[핵심 로직] R1 배치 수락 → 같은 사건의 도킹 확인 → 이전 영상 폐기 → 새 판단
[입출력 계약] /amr/mission_ack, 기존 Vision·TF 입력 → ~/incident_detected
[의존성/참고] 계약 §3.1, r1_incident_node, 통합 실행 전용
[실행 조건] 관제 전송과 새 순찰 시작은 수행하지 않는다.
===============================================================================
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from std_msgs.msg import String

from amr_navigation.emergency_controller import EmergencyController
from amr_navigation.r1_incident import Incident
from amr_navigation.r1_incident_node import R1IncidentNode


class MissionObserver(R1IncidentNode):
    """배치 중 들어온 영상으로 같은 사건을 재보고하지 않는다."""

    def __init__(self):
        """R1 사고 판단과 신뢰 전송 임무 응답을 연결한다."""
        super().__init__()
        self.event = None
        self.create_subscription(String, '/amr/mission_ack', self.ack, 10)

    def ack(self, msg):
        """승인된 임무와 같은 사건의 도킹 완료만 재무장에 쓴다."""
        data = EmergencyController._read(msg)
        event = data.get('event_id')
        if (data.get('type') != 'mission_ack' or data.get('robot_id') != 'R1'
                or not isinstance(event, str) or not event.strip()):
            return
        signal = data.get('mission'), data.get('status')
        if not self.event and signal == ('DISPATCH_EMERGENCY', 'ACCEPTED'):
            self.event = event
            self.detector.reported = True
            self.frames.clear()
        elif self.event == event and signal == ('RETURN_DOCK', 'ARRIVED'):
            self.event = None
            self.depths.clear()
            self.infos.clear()
            self.detector = Incident()
            self.detector.last = self.get_clock().now().nanoseconds / 1e9


def main():
    """무거운 영상 처리를 주행 실행기와 분리한다."""
    rclpy.init()
    node = MissionObserver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
