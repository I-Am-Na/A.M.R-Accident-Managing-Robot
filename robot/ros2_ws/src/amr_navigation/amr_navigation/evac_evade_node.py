"""
===============================================================================
[파일 역할]    evac_evade_core의 판단을 부저·이동 신호·보고 토픽에 연결하는 R1 노드
[소속 파트]    robot
[핵심 로직]    1) JSON 수신 -> 2) core 판단 -> 3) 부저 재생·이동 신호·ack 발행
[입출력 계약]  - Input : /amr/ws_command(계약 WS 명령 JSON), /amr/mission_ack(배치 완료),
                 /robot1/vision/evac_assessment(person_count JSON),
                 /amr/evac_move_result(주행 노드의 안전지대 도착·실패)
               - Output: /cmd_audio, /amr/mission_ack(EVADE ACCEPTED/ARRIVED/FAILED),
                 /amr/evac_move(START|STOP -> 주행 노드가 안전지대로 이동/정지)
               ※ /amr/* 와 evac_assessment는 계약서에 없는 PC 1 내부 토픽 (팀 합의 필요)
               ※ EVADE ARRIVED는 도착 후 인원 확인까지 마친 뒤 이 노드가 보고한다.
                 주행 노드는 도착·실패를 /amr/evac_move_result로만 알린다 (SDD 137행과 다름, 합의 필요)
               ※ cmd_audio는 로봇 이름이 앞에 붙도록 '/' 없이 쓴다 (예: /robot3/cmd_audio)
[의존성/참고]  rclpy, irobot_create_msgs / 계약서 2장·3.1, SDD 3.1.1
[읽는 순서]    __init__(토픽 목록) -> _on_* 콜백(입력) -> _run(출력 분배) -> _play/_publish_*
===============================================================================
"""

# -----------------------------------------------------------------------------
# [데이터 흐름] (모든 토픽은 ROS 2 DDS, 같은 PC 1 · ROS_DOMAIN_ID=3 안에서 주고받는다)
#
#   PC 3 ──WS──▶ amr_bridge_node(미구현) ──/amr/ws_command(String JSON)──┐
#   patrol_and_deploy_node ──/amr/mission_ack(String JSON, ARRIVED)─────┤
#   Vision(R1) ──/robot1/vision/evac_assessment(String JSON)────────────┤
#   주행 노드(미구현) ──/amr/evac_move_result(String JSON, 도착·실패)───┤
#   0.05초 타이머 ───────────────────────────────────────────────────────┤
#                                                                       ▼
#                                    EvacEvadeNode._on_* ─▶ EvacEvadeCore.on_*
#                                                                       │ [Ack|Move], core.sound
#                                                                       ▼
#                                                              EvacEvadeNode._run
#        ┌───────────────────────────────┬──────────────────────────────┤
#        ▼                               ▼                              ▼
#   /robot3/cmd_audio              /amr/mission_ack               /amr/evac_move
#   (AudioNoteVector → 부저)       (EVADE ACCEPTED/ARRIVED/FAILED (START/STOP →
#                                   → 브리지 → PC 3)               주행 노드, 미구현)
#
# QoS: 모든 발행·구독이 depth=10 기본 프로필(RELIABLE, VOLATILE)이다.
#      명령·보고는 유실되면 안 되므로 RELIABLE. VOLATILE이라 노드가 늦게 뜨면 이전 메시지는 못 받는다.
# 시간: core에 넘기는 now는 time.time()(벽시계). Vision timestamp와 같은 시계여야 0.5초 지연 판정이 맞다.
# -----------------------------------------------------------------------------

from datetime import datetime
import json
import time

from builtin_interfaces.msg import Duration
from irobot_create_msgs.msg import AudioNote, AudioNoteVector
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from amr_navigation.evac_evade_core import (
    Ack, Assessment, DEFAULT_ARRIVAL_CHECK_SEC, EvacEvadeCore, Move, Sound, SoundScheduler)

# 이 노드는 R1 전용이다. mission_ack의 robot_id와 배치 완료 보고 필터에 쓴다.
ROBOT_ID = 'R1'
# (주파수 Hz, 길이 초). 유도음은 낮고 느리게, 사이렌은 높은 두 음을 빠르게 오간다.
# 사이렌 패턴 전체 길이 = 0.3초 x 4 = 1.2초 = siren_interval_sec -> 반복 시 끊김 없이 이어진다.
NOTES = {
    Sound.GUIDE: [(440, 0.3), (523, 0.4)],
    Sound.SIREN: [(988, 0.15), (1480, 0.15)] * 4,
}


def parse_assessment(data):
    """
    계약서 person_count 형식의 dict를 Assessment로 바꾼다.

    bool이 정확히 일치할 때만 안전으로 본다. 누락·잘못된 값은 UNKNOWN/위험으로 처리한다.
    timestamp가 없거나 시간대(오프셋)가 없으면 지연을 판정할 수 없어 예외를 낸다.

    입력 예: {"event_id": "EVT-1", "timestamp": "2027-01-02T10:00:00.000+09:00",
              "person_count": 2, "is_unknown": false, "evac_path_safe": true}
    :raises KeyError: event_id 또는 timestamp 누락
    :raises ValueError/TypeError: timestamp 형식 오류, 시간대 없음
    """
    stamp = datetime.fromisoformat(data['timestamp'])
    if stamp.tzinfo is None:
        # 시간대가 없으면 PC마다 해석이 달라 지연 판정이 틀어질 수 있다.
        raise ValueError('timestamp에 시간대 오프셋이 필요합니다.')
    count = data.get('person_count')
    return Assessment(
        event_id=data['event_id'],
        stamp=stamp.timestamp(),
        # type(...) is int: bool(True/False)도 int의 하위형이라 isinstance로는 걸러지지 않는다.
        person_count=count if type(count) is int else None,
        # Fail-Safe: 명시적으로 false가 아니면(누락·null·문자열 등) 미확인으로 본다.
        is_unknown=data.get('is_unknown') is not False,
        # Fail-Safe: 명시적으로 true일 때만 경로 안전으로 본다.
        evac_path_safe=data.get('evac_path_safe') is True)


class EvacEvadeNode(Node):
    """
    R1(DOMAIN 3) 전용 대피 유도 노드. 주행은 하지 않고 이동 신호만 보낸다.

    역할 분리:
      - 판단(언제 소리·이동·보고를 할지): EvacEvadeCore
      - 이 노드: JSON 파싱, core 호출, 결과를 ROS 메시지로 발행, 소리 반복 타이밍
    실행: ros2 run amr_navigation evac_evade_node --ros-args -r __ns:=/robot3
          --params-file config/r1_evac_evade.yaml
    """

    def __init__(self):
        super().__init__('evac_evade_node')
        # 파라미터: config/r1_evac_evade.yaml
        self.declare_parameter('guide_interval_sec', 2.5)   # 계약: 3.0초 이내 간격
        self.declare_parameter('siren_interval_sec', 1.2)   # 사이렌 패턴 길이와 같아 끊기지 않음
        # 안전지대 도착 후 뒤따르는 사람을 기다리며 인원을 확인하는 최대 시간. 임시값 (팀 합의 필요)
        self.declare_parameter('arrival_check_sec', DEFAULT_ARRIVAL_CHECK_SEC)
        self._core = EvacEvadeCore(self.get_parameter('arrival_check_sec').value)
        self._scheduler = SoundScheduler({
            Sound.GUIDE: self.get_parameter('guide_interval_sec').value,
            Sound.SIREN: self.get_parameter('siren_interval_sec').value})

        # 명령과 보고는 유실되면 안 되므로 기본 RELIABLE QoS를 쓴다.
        # 로봇 연결 이름은 '/' 없이 쓴다. 실행 시 __ns:=/robot3 이면 /robot3/cmd_audio가 된다.
        # ---- 출력 (발행) ----
        self._audio_pub = self.create_publisher(AudioNoteVector, 'cmd_audio', 10)   # -> Create 3 부저
        self._ack_pub = self.create_publisher(String, '/amr/mission_ack', 10)       # -> 브리지 -> PC 3
        self._move_pub = self.create_publisher(String, '/amr/evac_move', 10)        # -> 주행 노드
        # ---- 입력 (구독) ----
        # PC 3 명령: evade_command / return_dock / safe_hold / recover_safe_hold
        self.create_subscription(String, '/amr/ws_command', self._on_command, 10)
        # 배치 완료 보고. 이 노드가 발행하는 EVADE ack도 같은 토픽으로 되돌아오지만
        # _on_mission_ack에서 mission=DISPATCH_EMERGENCY만 통과시키므로 무시된다.
        self.create_subscription(String, '/amr/mission_ack', self._on_mission_ack, 10)
        # Vision 인원·경로 판단. 절대 이름이라 __ns의 영향을 받지 않는다(R1 논리 이름 robot1).
        self.create_subscription(
            String, '/robot1/vision/evac_assessment', self._on_assessment, 10)
        # 주행 노드의 안전지대 도착·실패 보고. 도착이면 인원 확인을 시작한다.
        self.create_subscription(String, '/amr/evac_move_result', self._on_move_result, 10)
        # 도착 후 인원 확인 제한 시간 검사 + 소리 반복 재생을 이 타이머가 구동한다.
        self.create_timer(0.05, self._on_timer)

    # =========================================================================
    # 입력: ROS 콜백 -> core 호출
    # =========================================================================

    def _load(self, msg):
        """JSON 객체를 읽는다. 잘못된 메시지로 노드가 죽지 않게 None을 돌려준다."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = None
        if not isinstance(data, dict):
            self.get_logger().error('JSON 객체가 아닌 메시지를 무시합니다.')
            return None
        return data

    def _on_command(self, msg):
        """
        PC 3 명령(브릿지가 전달한 계약 JSON)을 core에 넘긴다. 다른 명령은 무시한다.

        같은 토픽을 return_dock_node도 구독하므로 dispatch_emergency·start_patrol 등은
        여기서 처리하지 않고 흘려보낸다.
        """
        data = self._load(msg)
        if data is None:
            return
        kind = data.get('type')
        if kind == 'evade_command':
            # 사이렌 격상만 한다. 대피 이동은 멈추지 않는다 (core.on_evade 참고).
            self._run(self._core.on_evade(data.get('event_id')))
        elif kind == 'return_dock':
            self._run(self._core.on_return_dock(data.get('event_id')))
        elif kind == 'safe_hold':
            self._run(self._core.on_safe_hold())
        elif kind == 'recover_safe_hold':
            self._run(self._core.on_recover())

    def _on_mission_ack(self, msg):
        """
        patrol_and_deploy_node의 R1 배치 완료 보고를 WARN 시작 신호로 쓴다.

        조건: robot_id=R1, mission=DISPATCH_EMERGENCY, status=ARRIVED, event_id 있음.
        """
        data = self._load(msg)
        if data and data.get('event_id') and (
                data.get('robot_id'), data.get('mission'), data.get('status')
        ) == (ROBOT_ID, 'DISPATCH_EMERGENCY', 'ARRIVED'):
            self._run(self._core.on_deployed(data['event_id']))

    def _on_assessment(self, msg):
        """Vision 결과 JSON을 Assessment로 바꿔 core에 넘긴다. 형식 오류는 로그만 남기고 버린다."""
        data = self._load(msg)
        if data is None:
            return
        try:
            result = parse_assessment(data)
        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'잘못된 evac_assessment를 무시합니다: {error}')
            return
        self._run(self._core.on_assessment(result, time.time()))

    def _on_move_result(self, msg):
        """
        주행 노드의 안전지대 이동 결과를 core에 넘긴다.

        입력 예: {"type": "evac_move_result", "event_id": "EVT-1", "robot_id": "R1",
                  "status": "ARRIVED" | "FAILED", "detail": "...", "timestamp": "..."}
        주행 노드는 도착 지점에서 뒤따라온 사람 쪽으로 회전을 마친 뒤 ARRIVED를 보내야 한다.
        수신 시각을 도착 시각으로 쓰므로 그 이후 촬영된 Vision 결과만 인원 확인에 쓰인다.
        """
        data = self._load(msg)
        if data is None or data.get('type') != 'evac_move_result' or data.get('robot_id') != ROBOT_ID:
            return
        status = data.get('status')
        if status not in ('ARRIVED', 'FAILED'):
            self.get_logger().error(f'알 수 없는 evac_move_result status를 무시합니다: {status}')
            return
        self._run(self._core.on_move_result(
            data.get('event_id'), status == 'ARRIVED', data.get('detail'), time.time()))

    def _on_timer(self):
        """
        0.05초마다 도착 후 인원 확인의 제한 시간을 검사한다.

        _run을 거치므로 동작이 없어도 SoundScheduler가 불려 소리 반복 재생도 여기서 이뤄진다.
        """
        self._run(self._core.on_tick(time.time()))

    # =========================================================================
    # 출력: core 결과 -> ROS 발행
    # =========================================================================

    def _run(self, actions):
        """
        core가 정한 동작을 실행하고, 소리가 바뀌었으면 타이머를 기다리지 않고 재생한다.

        모든 콜백이 이 함수로 끝나므로, core.sound가 바뀐 바로 그 콜백에서 즉시 재생된다
        (예: evade 수신 즉시 사이렌). 소리 재생이 Ack 발행보다 먼저다: 사람에게 알리는 것이 우선.
        """
        if self._scheduler.due(self._core.sound, time.time()):
            self._play(self._core.sound)
        for action in actions:
            if isinstance(action, Ack):
                self._publish_ack(action)
            elif isinstance(action, Move):
                self._publish_move(action)

    def _play(self, sound):
        """부저 패턴을 재생한다. append=False라 사이렌이 재생 중인 유도음을 바로 덮어쓴다."""
        self._audio_pub.publish(AudioNoteVector(append=False, notes=[
            AudioNote(frequency=hz, max_runtime=Duration(nanosec=int(sec * 1e9)))
            for hz, sec in NOTES[sound]]))

    def _publish_ack(self, ack):
        """
        계약서 mission_ack 형식으로 발행한다. PC 3 전송은 amr_bridge_node가 맡는다.

        출력 예: {"type": "mission_ack", "event_id": "EVT-1", "robot_id": "R1",
                  "mission": "EVADE", "status": "ACCEPTED",
                  "timestamp": "...+09:00", "detail": "siren_on_evacuating"}
        """
        self._ack_pub.publish(String(data=json.dumps({
            'type': 'mission_ack', 'event_id': ack.event_id, 'robot_id': ROBOT_ID,
            'mission': 'EVADE', 'status': ack.status,
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds'),
            'detail': ack.detail})))
        self.get_logger().info(f'EVADE {ack.status}: {ack.detail}')

    def _publish_move(self, move):
        """
        주행 노드에 안전지대 이동 시작/정지를 알린다.

        목적지 선택과 Nav2 주행, EVADE ARRIVED/FAILED 보고는 주행 노드가 맡는다.
        출력 예: {"type": "evac_move", "event_id": "EVT-1", "robot_id": "R1",
                  "action": "START", "timestamp": "...+09:00"}
        ※ 현재 이 토픽을 구독하는 주행 노드는 저장소에 없다 (시험 스크립트만 구독).
        """
        action = 'START' if move.start else 'STOP'
        self._move_pub.publish(String(data=json.dumps({
            'type': 'evac_move', 'event_id': move.event_id, 'robot_id': ROBOT_ID,
            'action': action,
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds')})))
        self.get_logger().info(f'안전지대 이동 {action}')


def main():
    """노드를 실행한다. Ctrl+C로 종료해도 노드와 rclpy를 정리한다."""
    rclpy.init()
    node = EvacEvadeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
