"""
===============================================================================
[파일 역할] 후방 배치된 R2가 접근 위험을 받으면 긴급음과 함께 갓길로 이동한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 동일 사건 신호 검증 → 즉시 경고 격상 → 배치 통로 재확인 → 갓길 정지
[입출력 계약] /amr/evade_signal 로컬 사본 → /cmd_audio, NavigateToPose
             정지 후 request_nomotion_update로 AMCL 갱신. PC3의 R1용 회피 중계와 독립적이며 R1의 인원 신호를 소비하지 않는다.
[의존성/참고] 계약 §3.1, SR-F09, 교육장 직선 구간, EvacDrive의 정지·취소·원복
[실행 조건] 배치 성공 뒤에만 허용한다. 실패하면 재출발을 잠그고 경고음을 유지한다.
===============================================================================
"""
import math
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Empty

from amr_navigation.evac_drive import EvacDrive, utc_seconds
from amr_navigation.incident_corridor import segment, track


def shoulder_goal(zone, target):
    """검증된 교육장 직선에서 배치점 바로 옆 갓길 중심으로 투영한다. 여유가 없으면 거절한다."""
    angle = -.09619039 + math.pi / 2
    gap = 1.175 - track(*target[:2])[1]
    xy = (target[0] + gap*math.cos(angle), target[1] + gap*math.sin(angle))
    segment(zone, xy, target)
    if not zone.fits_robot(*xy):
        raise ValueError('r2_shoulder_blocked')
    return (*xy, angle)


class ShoulderMotion:
    """순찰 취소와 배치가 이미 끝난 R2의 단일 Nav2 요청을 관리한다."""

    def __init__(self, node, target):
        """map 좌표(m)와 방향(rad)을 보낸 뒤 응답 대기 중에도 취소할 수 있도록 보관한다."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        pose = goal.pose.pose
        pose.position.x, pose.position.y, yaw = target
        pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.started = time.monotonic()
        self.request = node._nav.send_goal_async(goal)
        self.result = None

    def abort(self):
        """정지 뒤 뒤늦게 수락된 목표까지 취소한다."""
        self.request.add_done_callback(self._cancel)

    @staticmethod
    def _cancel(future):
        """수락 핸들이 있을 때만 Nav2 취소를 요청한다."""
        if not future.cancelled() and not future.exception() and future.result().accepted:
            future.result().cancel_goal_async()

    def poll(self):
        """2초 내 수락과 최종 성공을 구분한다. 거절·시간 초과·오류는 주행 중단으로 전달한다."""
        if self.result is None:
            if time.monotonic()-self.started > 2:
                raise TimeoutError('r2_goal_timeout')
            if not self.request.done():
                return False
            handle = self.request.result()
            if not handle.accepted:
                raise RuntimeError('r2_goal_rejected')
            self.result = handle.get_result_async()
        if not self.result.done():
            return False
        reply = self.result.result()
        if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code:
            raise RuntimeError('r2_goal_failed')
        return True


class R2Escape(EvacDrive):
    """R1 전용 구독 없이 통로·위치·정지·취소 검사만 공유한다."""

    def __init__(self, controller):
        """배치 제어기를 공유하고 사건이 등록될 때까지 잠근다."""
        self.control, self.node = controller, controller.node
        self.refresh = self.node.create_client(Empty, "request_nomotion_update")
        self.reset()

    def deploy(self, event, target, crossing):
        """차로 배치 때만 이동할 목표를 저장한다. 갓길 배치는 경고만 격상한다."""
        self.reset()
        self.event, self.origin, self.crossing = event, target, crossing
        if crossing:
            self.goal = shoulder_goal(self.control.corridor.base, target)
            self.xy = self.goal[:2]

    def trigger(self, warning, signal):
        """신선한 동일 사건 신호 한 건만 긴급음으로 전환하고 승인 대기 없이 회피를 시작한다."""
        if (not self.event or self.active or self.finished or self.control._held
                or signal.get('event_id') != self.event or not 0 <= time.time()-utc_seconds(signal) <= .5
                or not warning.escalate(signal)):
            return False
        if self.crossing:
            self.start()
            self.poll()
        else:
            self.finish()
        return True

    def permitted(self):
        """통로 개방 전 실제 위치가 배치점에서 벗어났으면 다른 경로를 열지 않는다."""
        if self.motion is None and (not self.node._robot_xy or
                                   not math.dist(self.node._robot_xy, self.origin[:2]) <= .10):
            raise ValueError('r2_position_changed')
        if (self.motion and self.motion.result is not None
                and self.motion.result.done() and self.control._stopped()
                and time.monotonic() >= self.next_update and self.refresh.service_is_ready()):
            # 짧은 횡이동은 AMCL의 다음 이동 갱신 거리보다 작을 수 있다.
            self.next_update = time.monotonic() + 1.
            self.refresh.call_async(Empty.Request())
        return True

    def send(self):
        """통로가 열린 후 한 번만 갓길 목표를 보낸다."""
        self.next_update = 0.
        return ShoulderMotion(self.node, self.goal)

    def finish(self, error=None):
        """R1의 대피 응답과 구별하고 원복 확인 전 승인이나 실패 뒤 자동 재출발을 막는다."""
        if self.finished:
            return
        self.finished = True
        self.error = error
        if error:
            self.control.abort(error)
        else:
            self.control.approvable = time.time()
            self.node.get_logger().info('R2 갓길 정지 확인')
