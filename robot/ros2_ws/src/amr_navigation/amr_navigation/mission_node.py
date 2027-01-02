"""
===============================================================================
[파일 역할] 한 로봇에서 순찰·배치·안전지대 이동·복귀의 주행 권한을 순서대로 넘긴다.
[소속 파트] robot / amr_navigation
[핵심 로직] 기존 배치 제어기 확장 → R1 동행 또는 R2 위험 회피 → 승인된 복귀만 전달
[입출력 계약] /amr/ws_command → mission_command(대피·복귀 전용), /amr/mission_ack
             R2 /amr/evade_signal 및 팀의 순찰 서비스와 action client를 그대로 사용한다.
[의존성/참고] 계약 §3.1, SDD S-02~04·06, a114f9c의 대피 이동 결과
[실행 조건] mission.launch.py로 실행한다. 기존 주행 launch와 함께 실행하지 않는다.
===============================================================================
"""
from datetime import datetime, timezone
import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from std_msgs.msg import String

from amr_navigation.emergency_controller import EmergencyController
from amr_navigation.emergency_patrol_node import EmergencyPatrolNode
from amr_navigation.evac_drive import EvacDrive, utc_seconds
from amr_navigation.incident_corridor import IncidentCorridor, segment
from amr_navigation.r2_escape import R2Escape, shoulder_goal
from amr_navigation.mission_peer import PeerLink
from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode
from amr_navigation.shoulder_zone import ROBOT_RADIUS


class MissionController(EmergencyController):
    """배치 ACK와 이동 결과를 구별하고, 허가된 명령만 다른 주행 노드로 전달한다."""

    def __init__(self, node, semantic):
        """R1에만 안전지대를 요구한다. RELIABLE 단일 발행자로 복귀 명령 순서를 유지한다."""
        super().__init__(node, semantic)
        if not self._robot:
            raise ValueError('robot_id 누락')
        self.forward = node.create_publisher(String, 'mission_command', 10)
        self.deployed = self.checked = self.returning = False
        self.approvable = math.inf
        self.drive = self.escape = None
        if self._robot == 'R2':
            self.escape = R2Escape(self)
            if node.declare_parameter('incident_lane', False).value:
                self.corridor = IncidentCorridor(node, semantic)
        if self._robot == 'R1':
            node.declare_parameter('safe_xy', Parameter.Type.DOUBLE_ARRAY)
            xy = node.get_parameter('safe_xy').value
            if len(xy) != 2 or not all(map(math.isfinite, xy)):
                raise ValueError('승인한 map 안전지대 좌표가 필요합니다.')
            self.drive = EvacDrive(self, xy)

    def _risk(self, msg):
        """후방 배치 후 로컬 위험을 한 번 처리한다. 복귀 중에는 주행권을 빼앗지 않는다."""
        if self.escape and self.deployed and not self.returning:
            self.escape.trigger(self._warning, self._read(msg))

    def peer_ok(self):
        """두 대의 반경·이격 0.30m에 초기 정렬 오차 각 0.15m를 추가한다."""
        n = self.node
        return not n._role or (n._peer_is_fresh(time.monotonic()) and n._robot_xy is not None
                               and math.dist(n._peer['xy'], n._robot_xy) >= 2*ROBOT_RADIUS + .30 + 2*.15)

    def ready(self):
        """지도·위치·센서·상대 로봇과 기존 액션 종료를 확인한다."""
        n = self.node
        return (not self._held and not self._mission and not n._patrolling and not n._moving
                and not n._spins and not n._docked and n._zone is not None
                and n._robot_xy is not None and n._pose_stamp > 0 and n._map_pose() is not None
                and 0 <= n._data_age() <= .5 and n._nav.server_is_ready() and self.peer_ok())

    def _dispatch(self, cmd):
        """확정된 임무만 복귀 노드에 등록한다. 같은 명령의 재전송은 무시한다."""
        if self._event:
            return
        super()._dispatch(cmd)
        if self._mission:
            self.forward.publish(String(data=json.dumps(cmd)))

    def _ready(self):
        """기존 취소 확인 후 출발 전에 안전지대와 차로 복귀 구간도 점검한다."""
        if not self.peer_ok():
            raise ValueError('peer_unavailable')
        if self.drive:
            xy = self.drive.xy
            target = self._mission.target
            if not self.node._zone.fits_robot(*xy) or math.dist(xy, target[:2]) < .30:
                raise ValueError('safe_zone_unavailable')
            if self._crossing:
                segment(self.corridor.base, xy, target)
        if self.escape and self._crossing:
            shoulder_goal(self.corridor.base, self._mission.target)
        return super()._ready()

    def _poll_dispatch(self):
        """STEP 2 타이머를 재사용하여 이동 중 통로의 조기 원복과 제어 중복을 막는다."""
        motion = self.drive or self.escape
        if motion.active:
            motion.poll()
            return
        if (self._mission or self.returning) and not self.peer_ok() and not self._held:
            self._command(String(data=json.dumps(dict(type='safe_hold', reason='peer_unavailable'))))
            return
        mission = self._mission
        super()._poll_dispatch()
        if mission and not self._mission and not self._held:
            self.deployed = True
            self.approvable = time.time()
            motion.deploy(self._event, mission.target, self._crossing)

    def _dock_ack(self, msg):
        """같은 사건의 도착 후 인원 확인과 승인된 도킹 완료만 다음 단계로 넘긴다."""
        data = self._read(msg)
        if (not self._event or data.get('event_id') != self._event or data.get('type') != 'mission_ack'
                or data.get('robot_id') != self._robot):
            return
        if (self.drive and self.drive.finished and not self.drive.error
                and data.get('mission') == 'EVADE' and data.get('status') == 'ARRIVED'):
            if not self.checked:
                self.checked = True
                self.approvable = time.time()
        if self.returning and data.get('mission') == 'RETURN_DOCK':
            if data.get('status') == 'FAILED':
                self.returning = False
                self.approvable = time.time()
            elif data.get('status') == 'ARRIVED' and not self._held:
                super()._dock_ack(msg)
                if not self._event:
                    self.returning = self.deployed = self.checked = False
                    self.approvable = math.inf
                    (self.drive or self.escape).reset()

    def _command(self, msg):
        """중단은 즉시 전파한다. 잘못된 복귀 승인은 경고와 진행 중인 주행을 건드리지 않는다."""
        data = self._read(msg)
        kind = data.get('type')
        if data.get('target_robot', 'ALL') not in (self._robot, 'ALL'):
            return
        if kind in ('return_dock', 'start_patrol', 'recover_safe_hold'):
            operator = data.get('operator_id')
            if (not isinstance(operator, str) or not operator.strip()
                    or not 0 <= time.time()-utc_seconds(data) <= 5):
                return
        if kind == 'safe_hold':
            super()._command(msg)
            self.forward.publish(msg)
            return
        if kind == 'recover_safe_hold' and data.get('next_state') == 'PRECHECK':
            if (self.drive or self.escape).active:
                return
            super()._command(msg)
            self.forward.publish(msg)
            return
        if self._held:
            return
        if kind == 'return_dock':
            if not self._event or data.get('event_id') != self._event or self.returning:
                return
            if (not self.deployed or utc_seconds(data) < self.approvable
                    or (self.escape and (self.escape.active or self.escape.error))
                    or (self.drive and (not self.checked or self.drive.active))
                    or not self.ready() or not self._stopped()
                    or not self.node._zone.fits_robot(*self.node._robot_xy)
                    or (self.corridor and (self.corridor.opened or not self.corridor.original))):
                self._report(dict(type='mission_ack', robot_id=self._robot, event_id=self._event,
                                  mission='RETURN_DOCK', status='FAILED', detail='return_blocked',
                                  timestamp=datetime.now(timezone.utc).isoformat(timespec='milliseconds')))
                return
            super()._command(msg)
            self.returning = True
            self.forward.publish(msg)
        elif kind == 'evade_command':
            if (self.drive and self.deployed and not self.returning
                    and data.get('event_id') == self._event):
                self.forward.publish(msg)
        else:
            super()._command(msg)
            if kind == 'start_patrol' and self.node._patrolling:
                self.forward.publish(msg)

    def abort(self, reason):
        """정지 서비스도 늦은 대피 목표 수락과 복귀를 모두 차단한다."""
        motion = self.drive or self.escape
        if motion.active:
            motion.stop(reason)
        if self._event and not self._held:
            self._held = True
            self.forward.publish(String(data=json.dumps(dict(type='safe_hold', reason=reason))))
        super().abort(reason)


class MissionPatrolNode(EmergencyPatrolNode):
    """부모의 주행·지도 콜백은 유지하고 배치 제어기만 통합형으로 한 번 생성한다."""

    def __init__(self):
        """주행 노드가 두 제어기에서 같은 관제 명령을 구독하지 않게 한다."""
        PatrolAndDeployNode.__init__(self)
        self._pose_stamp = 0
        semantic = self.get_parameter('semantic_map').value
        self.emergency = MissionController(self, semantic)
        self.link = None
        if self._role:
            expected = 'leader' if self.emergency.drive else 'follower'
            if self._role != expected:
                raise ValueError('순찰 역할이 robot_id와 일치하지 않습니다.')
            self.link = PeerLink(self, semantic, self.declare_parameter('peer_ip', '').value)


def main():
    """단일 실행기에서 목표 전환과 정지 콜백을 직렬화한다."""
    rclpy.init()
    node = MissionPatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node.link:
            node.link.sock.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
