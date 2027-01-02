"""
===============================================================================
[파일 역할] 팀 순찰 노드와 두 대 시험기 사이의 목표 인계 경계
[소속 파트] robot / AMR 통합 시험
[핵심 로직] 출발 검사 → 유효한 직진 목표만 인계 → 대피 결과와 순찰 응답 구분
[입출력 계약] 팀 순찰 목표 → EmergencyDispatch, 대피 목표 → Nav2
[의존성/참고] SDD §3.1.2, 계약 §2·3, patrol_and_deploy_node
[안전 동작] 검증한 순찰 버전만 허용하며 순찰과 배치가 같은 목표를 중복 취소하지 않는다.
[좌표] 공통 map, 거리 m, 방향 rad
===============================================================================
"""
from time import monotonic

from action_msgs.msg import GoalStatus
from rclpy.time import Time
from std_srvs.srv import Trigger
from tf2_ros import TransformException

from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode
from amr_navigation.emergency_dispatch import EmergencyDispatch
from link import require


class PatrolPort(PatrolAndDeployNode):
    """시험 전용 어댑터. 팀의 비공개 순찰 상태는 이 클래스에서만 접근한다."""

    @property
    def docked(self):
        """최근 도킹 상태를 반환한다. 수신 시각은 별도로 검사한다."""
        return self._docked

    @property
    def patrolling(self):
        """순찰이 중단됐는지 확인할 상태를 반환한다."""
        return self._patrolling

    def can_transfer(self):
        """회전·대기·수락 전 목표는 배치로 넘기지 않는다."""
        return self._patrolling and self._phase == 'go' and self._goal_handle is not None

    def nav_ready(self):
        """주행·회전·복귀·선 추적 인터페이스가 모두 준비됐는지 확인한다."""
        return (self._nav.server_is_ready() and self._spin.server_is_ready()
                and self._dock.server_is_ready() and self._save_image.service_is_ready())

    def fresh(self):
        """센서 측정 시각과 TF를 함께 검사한다."""
        return -.1 <= self._data_age() <= .5

    def begin_patrol(self, approach, shelter):
        """실시간 지도에서 접근점과 대피점을 확인하고 자동 도킹을 분리한다."""
        require(all(self._zone.fits_robot(*p[:2]) for p in (approach, shelter)),
                '실시간 지도에서 도크 또는 대피점 거부')
        self._dock_pose = None
        result = super()._on_start_patrol(Trigger.Request(), Trigger.Response())
        require(result.success, result.message)

    def transfer(self, cmd, target):
        """기존 직진 목표의 취소를 배치기에 한 번만 맡긴 뒤 순찰 콜백을 무효화한다."""
        require(self.can_transfer() and self._zone.fits_robot(*target[:2]), '배치 인계 불가')
        handle = self._goal_handle
        result = handle.get_result_async()
        self._end_patrol('공통 사고')
        self._goal_id += 1
        self._goal_handle = None
        self._moving = False
        return EmergencyDispatch(self._nav, self.get_clock(), handle, result, cmd, target)

    def begin_guidance(self, target):
        """이미 완료된 Future가 즉시 호출되는 경우를 위해 번호부터 예약한다."""
        self.move = self._goal_id + 1
        self.move_at = monotonic()
        require(self.send_shoulder_goal(*target), '안전지대 목표 거절')

    def guidance_valid(self):
        """다른 목표로 바뀌거나 취소된 대피를 도착으로 인정하지 않는다."""
        return self.move == self._goal_id and (self._moving or bool(self.pending))

    def _on_start_patrol(self, request, response):
        """외부 Trigger가 공통 승인을 우회하지 못하게 한다."""
        response.success, response.message = False, '시험 터미널에서만 출발 가능'
        return response

    def _on_click(self, msg):
        """RViz 클릭으로 다른 임무의 목표를 덮지 않는다."""
        self.get_logger().warning('시험 중 클릭 목표 무시')

    def _start_docking(self):
        """한 바퀴가 끝나도 사건 승인 없이 도킹하지 않는다."""
        self._end_patrol('순찰 완료')
        self.state = 'IDLE'

    def _on_dock_status(self, msg):
        """실제 도킹 상태의 수신 시각을 보관한다."""
        super()._on_dock_status(msg)
        self.dock_at = monotonic()

    def _on_pose(self, msg):
        """위치 불확실성은 15 cm 정렬 예산을 기준으로 보수적으로 차단한다."""
        c = msg.pose.covariance
        self.precise = all(0 <= c[i] <= .15**2 for i in (0, 7)) and 0 <= c[35] <= .25
        super()._on_pose(msg)

    def position(self):
        """AMCL의 공분산과 최신 map TF를 함께 사용한다. 정지 시 AMCL 재발행은 불필요하다."""
        if not self.precise or not self._robot_xy or not self._zone:
            return None
        try:
            tf = self._tf.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        age = (self.get_clock().now().nanoseconds - Time.from_msg(tf.header.stamp).nanoseconds) / 1e9
        t = tf.transform.translation
        if not -.2 <= age <= .5 or self._zone.has_left(t.x, t.y):
            return None
        return [t.x, t.y]

    def _on_result(self, goal_id, future):
        """대피 목표 결과와 순찰 결과를 구별하고 실제 정지는 tick에서 확인한다."""
        super()._on_result(goal_id, future)
        if self.move == goal_id:
            result = future.result()
            require(result.status == GoalStatus.STATUS_SUCCEEDED and result.result.error_code == 0,
                    '대피 이동 실패')
            self.pending = 'shelter'
