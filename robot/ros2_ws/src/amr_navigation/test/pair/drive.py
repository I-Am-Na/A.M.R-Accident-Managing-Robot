"""
===============================================================================
[파일 역할] 갓길 순찰 노드에 실물 시험 한 회차의 배치·대피·복귀 전환을 연결한다.
[소속 파트] robot / AMR 통합 시험
[핵심 로직] 순찰 취소 확인 → 배치 응답 → R1 유도 또는 R2 경고 → 승인 복귀
[입출력 계약] 시험 명령, 센서, /amr/evac_move → Nav2, 부저, /amr/mission_ack
             /amr/ws_command는 같은 PC의 기존 대피·복귀 노드에만 전달한다.
[의존성/참고] SDD §3.1.2, 인터페이스 계약 §1~3, Jazzy
[안전 동작] 준비 실패와 이동 중 예외는 상위 실행기의 독립 정지기로 전달한다.
===============================================================================
"""
from datetime import datetime
import json
import math
from time import monotonic, time

from action_msgs.msg import GoalStatus
from irobot_create_msgs.action import Undock
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from patrol_port import PatrolPort
from amr_navigation.emergency_dispatch import validate_dispatch
from amr_navigation.r2_warning import R2Warning
from link import require, ROBOTS, mission, stamp


def emit(pub, data):
    """계약 메시지를 JSON으로 발행한다. 유효하지 않은 수치는 예외 처리한다."""
    pub.publish(String(data=json.dumps(data, allow_nan=False)))


class Drive(PatrolPort):
    """한 ROS 도메인의 시험 전용 순찰 노드. 외부 목표와 자동 도킹은 받지 않는다."""

    def __init__(self, role, cfg, goals, event):
        """검증한 역할·계획·회차로 센서를 구독한다. 생성 시에는 주행하지 않는다."""
        super().__init__()
        require(self.get_namespace() == '/' + ROBOTS[role], '로봇 이름 불일치')
        self.role, self.cfg, self.goals, self.event = role, cfg, goals, event
        self.state = 'PRECHECK'
        self.front = role == 'R1'
        self.warning = None if self.front else R2Warning(self)
        self.undock = ActionClient(self, Undock, 'undock')
        self.exit_request = self.exit_result = None
        self.dispatch = self.move = None
        self.out = []
        self.known = self.guided = self.failed = self.risk = self.confirmed = False
        self.rechecked = False
        self.last_sample = self.dock_at = self.battery_at = self.odom_at = -math.inf
        self.speed = math.inf
        self.battery = 0.
        self.precise = False
        self.still = None
        self.pending = None
        self.graph_at = -math.inf
        self.graph_ok = False
        # 센서는 최신 표본만 쓰고 사건 명령·응답은 RELIABLE로 받는다.
        self.create_subscription(BatteryState, 'battery_state', self.battery_cb, qos_profile_sensor_data)
        self.create_subscription(Odometry, 'odom', self.odom_cb, qos_profile_sensor_data)
        self.command = self.create_publisher(String, '/amr/ws_command', 10)
        self.ack = self.create_publisher(String, '/amr/mission_ack', 10)
        self.create_subscription(String, '/amr/mission_ack', self.receive_ack, 10)
        if self.front:
            self.assessment = self.create_publisher(String, '/robot1/vision/evac_assessment', 10)
            self.create_subscription(String, '/amr/evac_move', self.receive_move, 10)

    def odom_cb(self, msg):
        """최근 실제 정지 구간을 선속도·각속도로 확인한다."""
        v = msg.twist.twist
        self.speed = max(math.hypot(v.linear.x, v.linear.y), abs(v.angular.z))
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        self.odom_at = monotonic() if -.1 <= age <= .5 else -math.inf
        self.still = (self.still or self.odom_at) if self.speed < .02 and math.isfinite(self.odom_at) else None

    def battery_cb(self, msg):
        """표준 BatteryState의 비율만 허용한다. 알 수 없는 값은 출발 금지다."""
        self.battery = msg.percentage if 0 <= msg.percentage <= 1 else 0.
        self.battery_at = monotonic()

    def stopped(self):
        """요구하는 정지 유지 시간은 0.3초이며 끊긴 odom은 인정하지 않는다."""
        return self.still is not None and monotonic() - self.still >= .3 and monotonic() - self.odom_at < .5

    def health(self):
        """현장 상태를 점검하고 출발 가능 여부와 배치 전환 가능 여부를 반환한다."""
        now = monotonic()
        if now - self.graph_at > .4:
            self.graph_at = now
            ns = self.get_namespace()
            names = self.get_node_names_and_namespaces()
            require(not self.count_publishers('/clock') and all(
                names.count((name, ns)) <= 1 for name in
                ('patrol_and_deploy_node', 'return_dock_node', 'evac_evade_node',
                 'bt_navigator', 'controller_server', 'amcl')), '중복 제어 또는 시뮬레이터 감지')
            self.graph_ok = (self.count_subscribers(ns + '/cmd_audio') > 0
                             and self.count_publishers(ns + '/odom') == 1
                             and self.count_publishers('/keepout_filter_mask') == 1)
        base = (self.graph_ok and now - self.battery_at < 2 and self.battery >= .25
                and now - self.dock_at < 2 and now - self.odom_at < .5)
        xy = self.position()
        sensing = xy is not None and self.fresh()
        if self.exit_request:
            require(base, '언도킹 중 상태 수신 끊김')
        if self.state not in ('PRECHECK', 'DOCK'):
            require(base, '배터리 25% 미만 또는 상태 수신 끊김')
            if not (self.state == 'RETURN' and self.docked):
                require(sensing, '위치·갓길·라이다·TF 확인 실패')
        ready = (base and sensing and self.stopped() and not self.docked and not self.exit_request
                 and self.nav_ready()
                 and self.command.get_subscription_count() >= (2 if self.front else 1))
        if self.state == 'DOCK':
            require(now - self.dock_at < 2 and (self.docked or now - self.done_at < 2),
                    '도킹 확인 실패')
        if self.state == 'HANDOVER' and self.front:
            require(self.guided, '대피 확인 누락')
        active = self.can_transfer()
        return dict(state=self.state, xy=xy, approach=self.cfg[self.role][:2],
                    ready=bool(ready), active=bool(active),
                    docked=self.docked, battery=self.battery, base=bool(base), guided=self.guided and (not self.risk or self.rechecked),
                    failed=self.failed, stopped=self.stopped(), risk=self.risk,
                    undock=bool(base and self.docked and self.exit_request is None
                                and self.undock.server_is_ready() and self.stopped()))

    def movement_allowed(self):
        """주행 소유자가 있는 동안에만 충돌 감시의 최신 속도를 중계한다."""
        return (self.state in ('PATROL', 'EMERGENCY')
                or (self.state in ('WARN', 'EVAC') and self.known and bool(self.move))
                or (self.state == 'RETURN' and not self.failed and not self.docked))

    def start(self, cmd=None):
        """승인된 한 대만 출발한다. 순찰 종료 후 도크 접근은 복귀 노드에 맡긴다."""
        require(self.state in ('PRECHECK', 'IDLE') and self.health()['ready'], '순찰 준비 부족')
        self.begin_patrol(self.cfg[self.role], self.cfg['shelter'])
        self.state = 'PATROL'
        emit(self.command, cmd or mission('PATROL'+self.role[-1], self.role, self.event, self.goals))

    def deploy(self, cmd=None):
        """이동 중인 순찰 핸들 하나를 인계한다. 취소는 EmergencyDispatch만 수행한다."""
        require(self.state == 'PATROL' and self.health()['active'], '직선 순찰 목표 필요')
        role = 'FRONT_GUARD' if self.front else 'REAR_GUARD'
        cmd = cmd or mission('INCIDENT', self.role, self.event, self.goals)
        target = validate_dispatch(cmd, self.role, role)
        self.dispatch = self.transfer(cmd, target)
        self.state = 'EMERGENCY'
        emit(self.command, cmd)
        emit(self.ack, self.dispatch.ack('ACCEPTED', 'cancel_requested'))

    def receive_ack(self, msg):
        """동일 사건의 임무 응답을 수집한다. 복귀 실패는 재승인 대기다."""
        data = json.loads(msg.data)
        if data.get('event_id') != self.event or data.get('robot_id') != self.role:
            return
        self.out.append(data)
        if data['mission'] == 'RETURN_DOCK' and self.state == 'RETURN':
            if data['status'] == 'FAILED':
                self.failed = True
            elif data['status'] == 'ARRIVED':
                self.state = 'DOCK'
                self.done_at = monotonic()
        if self.state != 'SAFE_HOLD' and data['mission'] == 'EVADE' and data['status'] == 'FAILED':
            raise RuntimeError(data['detail'])

    def receive_move(self, msg):
        """R1 유도 요청만 허용하고 중복 START에서 목표를 재전송하지 않는다."""
        d = json.loads(msg.data)
        if (self.state not in ('WARN', 'EVAC') or d.get('event_id') != self.event
                or d.get('robot_id') != 'R1' or d.get('type') != 'evac_move'):
            return
        if d['action'] == 'STOP':
            self.known = False
            if self.move:
                raise RuntimeError('대피 중 경로 불확실, 주행 취소')
        elif d['action'] == 'START' and self.known:
            issued = datetime.fromisoformat(d['timestamp'])
            require(issued.tzinfo and abs(time() - issued.timestamp()) <= .5, '늦은 대피 요청')
            if self.risk and not self.rechecked and issued.timestamp() >= self.evade_at:
                require(monotonic() < self.recheck_due, '인원 재확인 기한 초과')
                self.rechecked = True
                if self.guided:
                    self.report_shelter()
            if not self.move and not self.guided:
                self.begin_guidance(self.cfg['shelter'])

    def report_shelter(self):
        """정지와 위치 확인을 마친 R1의 도착을 보고한다."""
        emit(self.ack, dict(type='mission_ack', event_id=self.event, robot_id='R1',
                            timestamp=stamp(), mission='EVADE', status='ARRIVED', detail='shelter'))

    def risk_signal(self):
        """R2에서만 같은 사건의 모의 접근을 생성해 부저를 격상한다."""
        require(not self.front and self.state == 'WARN', 'R2 위험 순서 오류')
        data = dict(type='evade_signal', robot_id='R2', event_id=self.event, timestamp=stamp(),
                    ttc_sec=2.4, tte_sec=4.8, approach_speed_mps=1.35, confidence=.91)
        require(self.warning.escalate(data), '경고 격상 실패')
        self.state, self.risk = 'EVAC', True
        return data

    def evade(self, data):
        """신선한 R2 신호를 로깅보다 먼저 전달한다. 새 인원 판정이 필요하다."""
        require(self.front and self.state == 'WARN' and data['event_id'] == self.event
                and data['robot_id'] == 'R2' and data['type'] == 'evade_signal'
                and abs(time() - datetime.fromisoformat(data['timestamp']).timestamp()) <= .5,
                '위험 신호 지연 또는 사건 불일치')
        self.state, self.risk = 'EVAC', True
        self.evade_at = time()
        self.recheck_due = monotonic() + 1.5
        emit(self.command, dict(type='evade_command', event_id=self.event, timestamp=stamp(),
                                ttc_sec=data['ttc_sec'], action='VERIFY_PERSON_AND_EVADE'))

    def home(self, cmd=None):
        """담당자 승인 후 한 번만 복귀한다. 실패 시에는 새 승인으로 재시도한다."""
        require(self.stopped() and (self.state == 'HANDOVER' or self.failed), '복귀 승인 순서 오류')
        cmd = cmd or mission('RETURN'+self.role[-1], self.role, self.event, self.goals)
        if self.warning and not self.failed:
            require(self.warning.approve(cmd), 'R2 경고 종료 승인 실패')
        self.state, self.failed = 'RETURN', False
        self.home_at = monotonic()
        emit(self.command, cmd)

    def tick(self):
        """비동기 액션을 확인한다. 대기 중에도 통신과 정지 감시를 계속한다."""
        if self.exit_request:
            require(monotonic() - self.exit_at < 40, '언도킹 시간 초과')
            if self.exit_request.done() and not self.exit_result:
                handle = self.exit_request.result()
                require(handle.accepted, '언도킹 거절')
                self.exit_result = handle.get_result_async()
            if self.exit_result and self.exit_result.done():
                result = self.exit_result.result()
                require(result.status == GoalStatus.STATUS_SUCCEEDED and not result.result.is_docked,
                        '언도킹 실패')
                if not self.docked:
                    self.exit_request = None
        if self.state == 'PATROL':
            require(self.patrolling, '순찰 중단')
        if self.state == 'EMERGENCY' and self.dispatch.poll() and self.stopped():
            xy = self.position()
            require(xy and math.dist(xy, self.dispatch.target[:2]) <= .10, '배치 위치 오차')
            ack = self.dispatch.ack('ARRIVED', f'stopped cancel={self.dispatch.canceled_s:.3f}s '
                                    f'accepted={self.dispatch.accepted_s:.3f}s total={self.dispatch.elapsed():.3f}s')
            if self.warning:
                require(self.warning.start(self.dispatch.command, ack), '경고 시작 실패')
            emit(self.ack, ack)
            self.state = 'WARN'
        if self.front and self.state in ('WARN', 'EVAC') and monotonic() - self.last_sample >= .1:
            self.last_sample = monotonic()
            emit(self.assessment, dict(type='person_count', event_id=self.event, robot_id='R1',
                                       timestamp=stamp(), person_count=2 if self.known else None,
                                       is_unknown=not self.known, evac_path_safe=self.known,
                                       evac_guidance_issued=self.known, confidence=float(self.known)))
        if self.move:
            require(monotonic() - self.move_at < 30 and self.guidance_valid(), '대피 이동 거절 또는 시간 초과')
            if self.pending and self.stopped():
                require(math.dist(self.position(), self.cfg['shelter'][:2]) <= .15, '대피 위치 오차')
                self.move = self.pending = None
                self.guided = True
                if not self.risk or self.rechecked:
                    self.report_shelter()
        if self.risk and self.front and self.state == 'EVAC' and not self.rechecked:
            require(monotonic() < self.recheck_due, '인원 재확인 응답 유실')
        if self.state == 'RETURN' and not self.failed:
            require(monotonic() - self.home_at < 122, '복귀 결과 유실')

    def leave(self):
        """현장 승인 시에만 도킹 해제를 한 번 요청한다."""
        require(self.state == 'PRECHECK' and self.health()['undock'], '언도킹 준비 부족')
        self.exit_at = monotonic()
        self.exit_request = self.undock.send_goal_async(Undock.Goal())
