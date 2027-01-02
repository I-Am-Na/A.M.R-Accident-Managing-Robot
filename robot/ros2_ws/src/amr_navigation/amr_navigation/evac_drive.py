"""
===============================================================================
[파일 역할] R1 배치 뒤 승인된 갓길 안전지대로 동행하고 사고 현장 쪽을 바라본다.
[소속 파트] robot / amr_navigation
[핵심 로직] R1 START 또는 R2 위험 → 통로 확인 → Nav2 → 자세·정지 → 원복 → 이동 결과
             STOP은 늦은 수락도 취소하고, 종료 확인 전에는 새 목표를 보내지 않는다.
[입출력 계약] /amr/evac_move, /robot1/vision/evac_assessment → /amr/evac_move_result
             최종 EVADE 응답은 도착 후 인원을 확인하는 팀 대피 노드가 맡는다.
[의존성/참고] 최신 a114f9c 내부 신호, SDD S-03/04, 계약 §3.1, STEP 2 통로와 액션
[실행 조건] 안전지대는 현장 승인된 map 좌표(m)만 사용한다. 자동 철수하지 않는다.
===============================================================================
"""
from datetime import datetime, timezone
import json
import math
import time

from action_msgs.msg import GoalStatus
from std_msgs.msg import String

from amr_navigation.emergency_dispatch import EmergencyDispatch
from amr_navigation.incident_corridor import matches


def utc_seconds(data):
    """오프셋이 있는 절대 시각만 초로 읽는다. 누락·오류는 과거로 처리한다."""
    try:
        stamp = datetime.fromisoformat(data['timestamp'])
        if stamp.tzinfo is not None:
            return stamp.timestamp()
    except (KeyError, TypeError, ValueError, OverflowError, OSError):
        pass
    return -math.inf


class EvacDrive:
    """단일 사건의 Nav2 제어권을 유지하며 정지·재개와 실패를 구분한다."""

    def __init__(self, controller, destination):
        """검증한 안전지대와 배치 제어기를 공유한다. 명령과 결과는 RELIABLE이다."""
        self.control = controller
        self.node = controller.node
        self.xy = tuple(destination)
        self.out = self.node.create_publisher(String, '/amr/evac_move_result', 10)
        self.node.create_subscription(String, '/amr/evac_move', self.move, 10)
        self.node.create_subscription(String, '/robot1/vision/evac_assessment', self.assess, 10)
        self.reset()

    def reset(self):
        """도킹 완료 뒤에만 이전 사건의 상태를 버린다."""
        self.event = self.goal = self.motion = self.cancel_result = None
        self.active = self.stopping = self.finished = self.resume = False
        self.last = self.safe_at = self.deployed_at = self.last_assessment = -math.inf
        self.error = None

    def deploy(self, event, target, crossing):
        """배치 목표에서 갓길 진입점을 향해 이동하고 마지막에 출발점 방향으로 돌도록 한다."""
        self.event, self.origin, self.crossing = event, target, crossing
        self.deployed_at = math.floor(time.time()*1000)/1000
        self.goal = (*self.xy, math.atan2(target[1]-self.xy[1], target[0]-self.xy[0]))

    def assess(self, msg):
        """같은 사건의 최신 촬영 결과만 반영한다. 위험·불명은 즉시 이동 허가를 없앤다."""
        data = self.control._read(msg)
        if not self.event or data.get('event_id') != self.event or self.finished:
            return
        stamp = utc_seconds(data)
        count = data.get('person_count')
        valid = (data.get('robot_id', 'R1') == 'R1' and data.get('is_unknown') is False
                 and type(count) is int and 0 <= count <= 5 and data.get('evac_path_safe') is True
                 and self.deployed_at <= stamp <= time.time() and stamp >= self.last_assessment)
        self.safe_at = stamp if valid else -math.inf
        if valid:
            self.last_assessment = stamp
        elif self.active and not self.stopping:
            # WARN의 STOP 콜백과 수신 순서가 바뀌어도 위험 입력 직후에는 주행하지 않는다.
            self.stop('assessment_unsafe')

    def move(self, msg):
        """오래된 START와 타 사건은 무시한다. STOP 뒤에는 새 START가 필요하다."""
        data = self.control._read(msg)
        if (not self.event or self.finished or data.get('type') != 'evac_move'
                or data.get('robot_id') != 'R1' or data.get('event_id') != self.event):
            return
        stamp = utc_seconds(data)
        if data.get('action') == 'STOP':
            if stamp <= time.time():
                self.last = max(self.last, stamp)
            if self.error == 'assessment_unsafe':
                self.error = None
            self.stop()
        elif (data.get('action') == 'START' and not self.control._held
              and stamp > self.last and stamp >= self.deployed_at and 0 <= time.time()-stamp <= .5):
            self.last = stamp
            if self.stopping:
                self.resume = True
            elif not self.active:
                self.start()

    def start(self):
        """준비 단계만 시작한다. 센서와 정지 확인은 타이머에서 수행한다."""
        self.active = True
        self.resume = False
        self.started = time.monotonic()
        self.sent = None

    def stop(self, error=None):
        """실행 중이거나 수락 대기 중인 목표를 취소한다. 실패 시 재개를 잠근다."""
        self.resume = False
        if error:
            self.error = error
        if not self.active or self.stopping:
            return
        self.stopping = True
        self.stop_started = time.monotonic()
        m = self.motion
        if m:
            try:
                m.abort()
            except RuntimeError as exc:
                self.node.get_logger().error(f'목표 취소 요청 오류: {exc}')
                self.error = 'cancel_unconfirmed'

    def canceled(self):
        """수락 대기 중 취소된 요청도 최종 종료를 기다린다. 미확인은 잠금을 유지한다."""
        m = self.motion
        if not m:
            return True
        if not m.request.done():
            return False
        handle = m.request.result()
        if not handle.accepted:
            return True
        if self.cancel_result is None:
            self.cancel_result = m.result if m.result is not None else handle.get_result_async()
        return (self.cancel_result.done() and self.cancel_result.result().status in
                (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED))

    def finish(self, error=None):
        """이동 결과만 한 번 보낸다. 인원 확인과 최종 ACK는 a114f9c에 위임한다."""
        if self.finished:
            return
        self.finished = True
        self.out.publish(String(data=json.dumps(dict(
            type='evac_move_result', event_id=self.event, robot_id='R1',
            status='FAILED' if error else 'ARRIVED', detail=error or 'facing_followers',
            timestamp=datetime.now(timezone.utc).isoformat(timespec='milliseconds')))))

    def permitted(self):
        """R1은 START와 Vision의 도착 순서 차이만 허용하고 관측이 끊기면 중단한다."""
        if 0 <= time.time()-self.safe_at <= .5:
            return True
        if self.motion or time.monotonic()-self.started > .5:
            raise ValueError('assessment_unavailable')
        return False

    def send(self):
        """R1 정지 상태에서 기존 안전지대 목표를 보낸다."""
        return EmergencyDispatch(self.node._nav, self.node.get_clock(), None, None,
                                 {'target_robot': 'R1'}, self.goal, idle_r1=True)

    def poll(self):
        """제어 주기마다 진행한다. 취소나 원복이 늦어져도 다른 주행에 넘기지 않는다."""
        if not self.active:
            return
        c, n = self.control, self.node
        gate = c.corridor
        try:
            if self.stopping:
                if time.monotonic()-self.stop_started > 5:
                    self.error = self.error or 'stop_unconfirmed'
                    self.finish(self.error)
                if not self.canceled() or not c._stopped():
                    return
                if gate and gate.opened and not gate.restore():
                    return
                self.active = self.stopping = False
                self.motion = self.cancel_result = None
                if self.error:
                    self.finish(self.error)
                elif self.resume and not c._held:
                    self.resume = False
                    self.start()
                return

            if time.monotonic()-self.started > 20:
                raise TimeoutError('evac_timeout')
            if not self.permitted():
                return
            if (not c.ready() or not n._zone.fits_robot(*self.xy)
                    or math.dist(self.xy, self.origin[:2]) < .30):
                raise ValueError('evac_not_ready')
            if self.motion is None:
                if not c._stopped():
                    return
                # 배치 후 닫힌 통로를 안전지대와 사고점 사이에만 다시 연다.
                if self.crossing and (not gate or not gate.open(self.xy, self.origin)):
                    return
                zone = gate.opened if self.crossing else n._zone
                if not zone.fits_robot(*n._robot_xy) or (gate and not self.crossing and not gate.original):
                    raise ValueError('evac_start_blocked')
                self.sent = n.get_clock().now().nanoseconds
                self.motion = self.send()
                return
            zone = gate.opened if self.crossing else n._zone
            if zone.has_left(*n._robot_xy) or (gate and not gate.restoring and not matches(gate.mask, zone)):
                raise ValueError('evac_zone_changed')
            if not self.motion.poll() or not c._stopped():
                return
            pose = n._map_pose()
            # Nav2 성공만으로 도착시키지 않는다. map 위치·방향과 odom 정지를 함께 확인한다.
            if (not pose or n._pose_stamp < self.sent or not math.dist(self.xy, pose[:2]) <= .10
                    or not math.dist(self.xy, n._robot_xy) <= .10 or not n._zone.fits_robot(*n._robot_xy)
                    or not math.cos(pose[2]-self.goal[2]) >= math.cos(.15)):
                return
            if self.crossing and not gate.restore():
                return
            self.active = False
            self.finish()
        except Exception as exc:
            n.get_logger().error(f'대피 주행 중단: {exc}', throttle_duration_sec=2.)
            self.stop(str(exc) or 'evac_move_failed')
