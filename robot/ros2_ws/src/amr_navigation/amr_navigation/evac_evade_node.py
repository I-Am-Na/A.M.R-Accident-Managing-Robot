"""
===============================================================================
[파일 역할]    evac_evade_core의 판단을 부저·이동 신호·보고 토픽에 연결하는 R1 노드
[소속 파트]    robot
[핵심 로직]    1) JSON 수신 -> 2) core 판단 -> 3) 부저 재생·이동 신호·ack 발행
[입출력 계약]  - Input : /amr/ws_command(계약 WS 명령 JSON), /amr/mission_ack(배치 완료),
                 /robot1/vision/evac_assessment(person_count JSON)
               - Output: /cmd_audio, /amr/mission_ack(EVADE ACCEPTED/FAILED),
                 /amr/evac_move(START|STOP -> 주행 노드가 안전지대로 이동/정지)
               ※ /amr/* 와 evac_assessment는 계약서에 없는 PC 1 내부 토픽 (팀 합의 필요)
               ※ cmd_audio는 로봇 이름이 앞에 붙도록 '/' 없이 쓴다 (예: /robot3/cmd_audio)
[의존성/참고]  rclpy, irobot_create_msgs / 계약서 2장·3.1, SDD 3.1.1
===============================================================================
"""

from datetime import datetime
import json
import time

from builtin_interfaces.msg import Duration
from irobot_create_msgs.msg import AudioNote, AudioNoteVector
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from amr_navigation.evac_evade_core import (
    Ack, Assessment, EvacEvadeCore, Move, Sound, SoundScheduler)

ROBOT_ID = 'R1'
# (주파수 Hz, 길이 초). 유도음은 낮고 느리게, 사이렌은 높은 두 음을 빠르게 오간다.
NOTES = {
    Sound.GUIDE: [(440, 0.3), (523, 0.4)],
    Sound.SIREN: [(988, 0.15), (1480, 0.15)] * 4,
}


def parse_assessment(data):
    """
    계약서 person_count 형식의 dict를 Assessment로 바꾼다.

    bool이 정확히 일치할 때만 안전으로 본다. 누락·잘못된 값은 UNKNOWN/위험으로 처리한다.
    timestamp가 없거나 시간대(오프셋)가 없으면 지연을 판정할 수 없어 예외를 낸다.
    """
    stamp = datetime.fromisoformat(data['timestamp'])
    if stamp.tzinfo is None:
        raise ValueError('timestamp에 시간대 오프셋이 필요합니다.')
    count = data.get('person_count')
    return Assessment(
        event_id=data['event_id'],
        stamp=stamp.timestamp(),
        person_count=count if type(count) is int else None,
        is_unknown=data.get('is_unknown') is not False,
        evac_path_safe=data.get('evac_path_safe') is True)


class EvacEvadeNode(Node):
    """R1(DOMAIN 3) 전용 대피 유도 노드. 주행은 하지 않고 이동 신호만 보낸다."""

    def __init__(self):
        super().__init__('evac_evade_node')
        self.declare_parameter('guide_interval_sec', 2.5)   # 계약: 3.0초 이내 간격
        self.declare_parameter('siren_interval_sec', 1.2)   # 사이렌 패턴 길이와 같아 끊기지 않음
        self._core = EvacEvadeCore()
        self._scheduler = SoundScheduler({
            Sound.GUIDE: self.get_parameter('guide_interval_sec').value,
            Sound.SIREN: self.get_parameter('siren_interval_sec').value})

        # 명령과 보고는 유실되면 안 되므로 기본 RELIABLE QoS를 쓴다.
        # 로봇 연결 이름은 '/' 없이 쓴다. 실행 시 __ns:=/robot3 이면 /robot3/cmd_audio가 된다.
        self._audio_pub = self.create_publisher(AudioNoteVector, 'cmd_audio', 10)
        self._ack_pub = self.create_publisher(String, '/amr/mission_ack', 10)
        self._move_pub = self.create_publisher(String, '/amr/evac_move', 10)
        self.create_subscription(String, '/amr/ws_command', self._on_command, 10)
        self.create_subscription(String, '/amr/mission_ack', self._on_mission_ack, 10)
        self.create_subscription(
            String, '/robot1/vision/evac_assessment', self._on_assessment, 10)
        self.create_timer(0.05, self._on_timer)  # 1.5초 제한을 0.05초 오차로 판정

    # --- 입력 ---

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
        """PC 3 명령(브릿지가 전달한 계약 JSON)을 core에 넘긴다. 다른 명령은 무시한다."""
        data = self._load(msg)
        if data is None:
            return
        kind = data.get('type')
        if kind == 'evade_command':
            self._run(self._core.on_evade(data.get('event_id'), time.time()))
        elif kind == 'return_dock':
            self._run(self._core.on_return_dock(data.get('event_id')))
        elif kind == 'safe_hold':
            self._run(self._core.on_safe_hold())
        elif kind == 'recover_safe_hold':
            self._run(self._core.on_recover())

    def _on_mission_ack(self, msg):
        """patrol_and_deploy_node의 R1 배치 완료 보고를 WARN 시작 신호로 쓴다."""
        data = self._load(msg)
        if data and data.get('event_id') and (
                data.get('robot_id'), data.get('mission'), data.get('status')
        ) == (ROBOT_ID, 'DISPATCH_EMERGENCY', 'ARRIVED'):
            self._run(self._core.on_deployed(data['event_id']))

    def _on_assessment(self, msg):
        data = self._load(msg)
        if data is None:
            return
        try:
            result = parse_assessment(data)
        except (KeyError, TypeError, ValueError) as error:
            self.get_logger().error(f'잘못된 evac_assessment를 무시합니다: {error}')
            return
        self._run(self._core.on_assessment(result, time.time()))

    def _on_timer(self):
        self._run(self._core.on_tick(time.time()))

    # --- 출력 ---

    def _run(self, actions):
        """core가 정한 동작을 실행하고, 소리가 바뀌었으면 타이머를 기다리지 않고 재생한다."""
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
        """계약서 mission_ack 형식으로 발행한다. PC 3 전송은 amr_bridge_node가 맡는다."""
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
        """
        action = 'START' if move.start else 'STOP'
        self._move_pub.publish(String(data=json.dumps({
            'type': 'evac_move', 'event_id': move.event_id, 'robot_id': ROBOT_ID,
            'action': action,
            'timestamp': datetime.now().astimezone().isoformat(timespec='milliseconds')})))
        self.get_logger().info(f'안전지대 이동 {action}')


def main():
    """노드를 실행한다."""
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
