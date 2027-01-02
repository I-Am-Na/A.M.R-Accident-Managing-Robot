"""
===============================================================================
[파일 역할] 순찰 노드에서 관제 배치와 중단을 처리하고 도착·경고를 인계한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 명령 검증 → 순찰 취소 완료 → 제한 통로 또는 갓길 이동 → 정지·복원 → 보고
[입출력 계약] /amr/ws_command 및 PC2 내부 /amr/evade_signal JSON, odom을 받는다.
             /amr/mission_ack로 브리지와 대피 노드에 보고한다. R2 경고는 cmd_audio이다.
[의존성/참고] 계약 §3.1, SDD S-02, 단일 실행기, 인증·중계는 별도 브리지 담당
[실행 조건] 팀 순찰 노드의 Nav2 클라이언트만 사용한다. 자동 재출발하지 않는다.
===============================================================================
"""
from datetime import datetime
import json
import math
import time

from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger

from amr_navigation.emergency_dispatch import EmergencyDispatch, dispatch_ack, validate_dispatch
from amr_navigation.incident_corridor import IncidentCorridor, matches, segment
from amr_navigation.r2_warning import R2Warning


class EmergencyController:
    """배치가 시작되면 복귀 노드의 도킹 완료까지 순찰·수동 목표를 차단한다."""

    def __init__(self, node, semantic):
        """로봇 역할이 지정된 경우에만 연결한다. 개별 시험기의 직접 호출과 겹치지 않는다."""
        self.node = node
        self._mission = self._event = self._closed_event = None
        self._held = False
        self.corridor = None
        self._robot = node.declare_parameter('robot_id', '').value
        if not self._robot:
            return
        if {'/robot3': 'R1', '/robot11': 'R2'}.get(node.get_namespace()) != self._robot:
            raise ValueError('관제 대상과 로봇 네임스페이스 불일치')
        self._warning = R2Warning(node) if self._robot == 'R2' else None
        if self._robot == 'R1' and node.declare_parameter('incident_lane', False).value:
            try:
                self.corridor = IncidentCorridor(node, semantic)
            except (ValueError, OSError) as exc:
                # 교육장 보정이 없는 지도에서도 팀원의 일반 갓길 순찰은 유지한다.
                node.get_logger().warning(f'차로 진입 비활성화: {exc}')
        self._last_odom = self._still_since = -math.inf
        # 신뢰 전송, VOLATILE로 재시작 뒤 과거 관제 명령을 재실행하지 않는다.
        self._acks = node.create_publisher(String, '/amr/mission_ack', 10)
        node.create_subscription(String, '/amr/ws_command', self._command, 10)
        node.create_subscription(String, '/amr/mission_ack', self._dock_ack, 10)
        if self._warning:
            # Vision이 PC3에 전송하는 사건 신호의 로컬 사본이다.
            node.create_subscription(String, '/amr/evade_signal', self._risk, 10)
        node.create_subscription(Odometry, 'odom', self._odom, qos_profile_sensor_data)
        node.create_timer(0.05, self._poll_dispatch, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def blocked(self):
        """비상 대응·정지·지도 복원 중이면 일반 주행을 막는다."""
        return bool(self._held or self._event or
                    (self.corridor and (self.corridor.opened or not self.corridor.original)))

    def _odom(self, msg):
        """측정 시각 기준 연속 정지를 확인한다. 통신 공백이나 오래된 속도는 인정하지 않는다."""
        stamp = Time.from_msg(msg.header.stamp).nanoseconds / 1e9
        v = msg.twist.twist
        if not 0 < stamp - self._last_odom <= 0.5:
            self._still_since = stamp
        if not (math.hypot(v.linear.x, v.linear.y) < 0.02 and abs(v.angular.z) < 0.05):
            self._still_since = stamp
        self._last_odom = stamp

    @staticmethod
    def _read(msg):
        """브리지 JSON 객체만 반환하고 파싱 실패 시 명령을 무시한다."""
        try:
            data = json.loads(msg.data)
        except (ValueError, RecursionError):
            return {}
        return data if isinstance(data, dict) else {}

    def _risk(self, msg):
        """동일 사건의 위험 신호만 기존 R2 경고기가 판정한다."""
        self._warning.escalate(self._read(msg))

    def _dock_ack(self, msg):
        """복귀 노드가 같은 사건의 도킹 완료를 알린 뒤에만 새 순찰을 허용한다."""
        data = self._read(msg)
        if (self._event and not self._mission and data.get('type') == 'mission_ack'
                and data.get('mission') == 'RETURN_DOCK' and data.get('status') == 'ARRIVED'
                and data.get('robot_id') == self._robot and data.get('event_id') == self._event
                and not (self._warning and self._warning.timer)):
            self._closed_event, self._event = self._event, None

    def _command(self, msg):
        """인증된 브리지의 관제 명령을 처리한다. 복구만으로 주행을 재개하지 않는다."""
        cmd = self._read(msg)
        kind = cmd.get('type')
        if cmd.get('target_robot', 'ALL') not in (self._robot, 'ALL'):
            return
        if kind == 'safe_hold':
            self._held = True
            self.node.cancel_goal('safe_hold')
            return
        if kind in ('recover_safe_hold', 'start_patrol', 'return_dock'):
            # 관제 브리지에서 인증한 운영자와 절대 시각이 있는 승인만 사용한다.
            operator = cmd.get('operator_id')
            if not isinstance(operator, str) or not operator.strip():
                return
            try:
                if datetime.fromisoformat(cmd.get('timestamp')).tzinfo is None:
                    return
            except (TypeError, ValueError):
                return
        if kind == 'recover_safe_hold' and cmd.get('next_state') == 'PRECHECK':
            self._held = False
        elif self._held:
            return
        elif kind == 'start_patrol' and cmd.get('target_robot'):
            self.node._on_start_patrol(None, Trigger.Response())
        elif kind == 'dispatch_emergency' and cmd.get('target_robot') == self._robot:
            self._dispatch(cmd)
        elif kind == 'return_dock' and self._event and cmd.get('event_id') == self._event:
            if self._mission:
                self.node.cancel_goal('return_dock')
            if self._warning:
                self._warning.approve(cmd)

    def _dispatch(self, cmd):
        """유효한 배치만 순찰 노드에서 인계받는다. PC3가 결정한 map 좌표를 다시 계산하지 않는다."""
        n = self.node
        event = cmd.get('event_id')
        if not isinstance(event, str) or not event.strip() or event in (self._event, self._closed_event):
            return
        try:
            # 계약에 생략된 R1 역할명은 PC3 송신부와 맞춘다.
            role = 'REAR_GUARD' if self._warning else 'FRONT_SUPERVISOR'
            target = validate_dispatch(cmd, self._robot, role)
            if self.blocked or n._docked or not n._patrolling or not n._route:
                raise ValueError('patrol_unavailable')
            if self._warning and not cmd['enable_warning']:
                raise ValueError('warning_required')
            if not n._zone or not n._robot_xy or n._zone.has_left(*n._robot_xy):
                raise ValueError('localization_unknown')
            if not n._nav.server_is_ready() or not 0 <= n._data_age() <= 0.5:
                raise ValueError('nav_or_sensor_unavailable')
            self._crossing = not n._zone.fits_robot(*target[:2])
            if self._crossing and (not self.corridor or n._zone.contains(*target[:2])):
                raise ValueError('target_outside_shoulder')
            if self._crossing:
                segment(self.corridor.base, n._robot_xy, target)
            if not n._goal_handle or n._after_spin or n._spins > 1:
                # 수락 대기·회전 교체 중에는 인계할 확정 목표가 없다. 늦은 출발도 차단한다.
                n.cancel_goal('비상 배치 인계 대기 중 정지')
                self._held = True
                raise ValueError('patrol_transition')
            self._dispatch_start = time.monotonic()
            self._dispatch_pose_stamp = n.get_clock().now().nanoseconds
            # 부모의 순찰 콜백과 별개로 같은 액션의 최종 취소 결과를 구독한다.
            handle = n._goal_handle
            mission = EmergencyDispatch(n._nav, n.get_clock(), handle,
                                        handle.get_result_async(), cmd, target)
        except (ValueError, RuntimeError) as exc:
            self._report(dispatch_ack(cmd, 'FAILED', str(exc)))
            return
        n.release_patrol()
        self._event, self._mission = event, mission
        self._report(mission.ack('ACCEPTED', 'canceling_patrol'))

    def _report(self, ack):
        """관제 브리지와 R1 대피 노드에 동일한 사건 응답을 한 번 보낸다."""
        self._acks.publish(String(data=json.dumps(ack)))

    def _ready(self):
        """선행 액션의 CANCELED 판정 후에만 호출한다. 뒤늦은 회전 종료까지 기다린다."""
        if self.node._spins:
            return False
        return not self._crossing or self.corridor.open(self.node._robot_xy, self._mission.target)

    def _stopped(self):
        """field3 기준으로 최근 0.5초 이내 속도와 실제 연속 정지 1초를 확인한다."""
        age = self.node.get_clock().now().nanoseconds / 1e9 - self._last_odom
        return 0 <= age <= 0.5 and self._last_odom - self._still_since >= 1.0

    def abort(self, reason):
        """목표 수락이 늦어져도 취소한다. 개방 도중 실패하면 복구 확인 전까지 잠근다."""
        m, self._mission = self._mission, None
        if not m:
            return
        self._held = True
        try:
            m.abort()
        except RuntimeError as exc:
            self.node.get_logger().error(f'배치 취소 실패: {exc}')
        self._report(m.ack('FAILED', reason))

    def _poll_dispatch(self):
        """시계 정지·취소 실패·금지구역 이탈 시 중단한다. 복구되지 않은 사건은 성공 처리하지 않는다."""
        n, m, gate = self.node, self._mission, self.corridor
        if not m:
            if gate and gate.opened and self._stopped():
                try:
                    gate.restore()
                except Exception as exc:
                    n.get_logger().error(f'통로 원복 실패: {exc}', throttle_duration_sec=2.0)
            return
        try:
            elapsed = time.monotonic() - self._dispatch_start
            if elapsed > 20 or (m.accepted_s is None and elapsed > 2):
                raise TimeoutError('dispatch_timeout')
            if not n._nav.server_is_ready() or not 0 <= n._data_age() <= 0.5:
                raise RuntimeError('nav_or_sensor_unavailable')
            zone = n._zone
            if self._crossing and m.request is not None:
                zone = gate.opened
                if not gate.restoring and not matches(gate.mask, zone):
                    raise RuntimeError('unexpected_mask')
            if gate and not self._crossing and not gate.original:
                raise RuntimeError('unexpected_mask')
            if zone.has_left(*n._robot_xy):
                raise RuntimeError('outside_allowed_zone')
            if not self._crossing and not zone.fits_robot(*m.target[:2]):
                raise RuntimeError('target_blocked')
            if not m.poll(self._ready) or not self._stopped():
                return
            # 2.00±0.10m 목표를 관제가 제공하므로 AMCL에서도 목표와의 거리를 확인한다.
            if (n._pose_stamp < self._dispatch_pose_stamp
                    or not math.dist(n._robot_xy, m.target[:2]) <= 0.10):
                return
            if self._crossing and not gate.restore():
                return
            ack = m.ack('ARRIVED', 'positioned')
            if self._warning and not self._warning.start(m.command, ack):
                raise RuntimeError('warning_failed')
        except Exception as exc:
            self.abort(str(exc))
            return
        self._mission = None
        self._report(ack)
