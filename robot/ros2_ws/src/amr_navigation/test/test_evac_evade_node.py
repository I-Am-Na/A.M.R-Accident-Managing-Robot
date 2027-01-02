"""
===============================================================================
[파일 역할]    evac_evade_node의 ROS 2 통신 통합 테스트 (로봇·Vision 없이 실행)
[소속 파트]    robot
[핵심 로직]    가짜 메시지로 WARN(출발) -> EVAC(사이렌, 대피 계속) -> 도착 후 인원 확인
               -> 종료/정지를 검증
[입출력 계약]  - Input : /amr/ws_command, /amr/mission_ack, evac_assessment, /amr/evac_move_result
               - Output: /cmd_audio, /amr/evac_move, mission_ack(EVADE)
[의존성/참고]  rclpy, pytest / 시나리오 S-03·S-04·S-07. 실제 로봇과 다른 도메인 사용
===============================================================================
"""

from datetime import datetime
import json
import threading
import time

from irobot_create_msgs.msg import AudioNoteVector
import pytest
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from amr_navigation.evac_evade_node import EvacEvadeNode, NOTES, parse_assessment, Sound

EVT = 'EVT-1'


class World(Node):
    """브릿지·Vision·주행 노드·Create3 역할을 대신하는 노드."""

    def __init__(self):
        super().__init__('fake_world')
        self.sounds, self.acks, self.moves = [], [], []
        self.command = self.create_publisher(String, '/amr/ws_command', 10)
        self.ack = self.create_publisher(String, '/amr/mission_ack', 10)
        self.vision = self.create_publisher(String, '/robot1/vision/evac_assessment', 10)
        self.result = self.create_publisher(String, '/amr/evac_move_result', 10)
        self.create_subscription(AudioNoteVector, '/cmd_audio', self._on_audio, 10)
        self.create_subscription(String, '/amr/mission_ack', self._on_ack, 10)
        self.create_subscription(
            String, '/amr/evac_move',
            lambda msg: self.moves.append(json.loads(msg.data)['action']), 10)

    def _on_audio(self, msg):
        freqs = [n.frequency for n in msg.notes]
        self.sounds.append(next(s for s, n in NOTES.items() if [hz for hz, _ in n] == freqs))

    def _on_ack(self, msg):
        data = json.loads(msg.data)
        if data['mission'] == 'EVADE':
            self.acks.append((data['status'], data['detail']))

    def send(self, publisher, **data):
        publisher.publish(String(data=json.dumps(data)))

    def deploy(self):
        self.send(self.ack, type='mission_ack', event_id=EVT, robot_id='R1',
                  mission='DISPATCH_EMERGENCY', status='ARRIVED')

    def see(self, safe=True, count=2):
        self.send(self.vision, event_id=EVT, person_count=count, is_unknown=False,
                  evac_path_safe=safe, timestamp=datetime.now().astimezone().isoformat())

    def arrive(self):
        """주행 노드가 안전지대에 도착해 사람 쪽으로 돌아섰다고 보고한다."""
        self.send(self.result, type='evac_move_result', event_id=EVT, robot_id='R1',
                  status='ARRIVED', detail='arrived')


def wait(condition, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def world():
    # 실제 로봇(DOMAIN 3/4)에 테스트 명령이 나가지 않도록 별도 도메인을 강제한다.
    rclpy.init(domain_id=87)
    node, fake = EvacEvadeNode(), World()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(fake)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    assert wait(lambda: node._move_pub.get_subscription_count()
                and fake.command.get_subscription_count()
                and fake.vision.get_subscription_count()
                and fake.result.get_subscription_count()
                and node._audio_pub.get_subscription_count()
                and node._ack_pub.get_subscription_count() == 2, 10.0)
    yield fake
    executor.shutdown()
    thread.join(timeout=5.0)
    node.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()


def start_guide(world):
    world.deploy()
    time.sleep(0.2)
    assert (world.sounds, world.moves) == ([], [])  # 확인 전에는 무음·정지
    world.see()
    assert wait(lambda: world.sounds == [Sound.GUIDE] and world.moves == ['START'])


def test_guide_move_then_siren_then_arrive_then_close(world):
    start_guide(world)
    sent = time.time()
    world.send(world.command, type='evade_command', event_id=EVT)
    assert wait(lambda: Sound.SIREN in world.sounds, 0.5)
    print(f'evade -> siren {1000 * (time.time() - sent):.0f} ms')
    assert wait(lambda: ('ACCEPTED', 'siren_on_evacuating') in world.acks)
    world.see(safe=False)  # 대피 중에는 Vision 결과로 멈추지 않는다
    count = len(world.sounds)
    assert wait(lambda: len(world.sounds) > count)  # 이동 중에도 사이렌 유지
    assert world.moves == ['START']
    world.arrive()
    time.sleep(0.2)
    world.see()
    assert wait(lambda: ('ARRIVED', 'all_present') in world.acks)
    world.send(world.command, type='return_dock', event_id=EVT)
    time.sleep(0.2)
    count = len(world.sounds)
    time.sleep(1.5)
    assert len(world.sounds) == count
    assert 'STOP' not in world.moves  # 복귀 주행을 방해하지 않는다


def test_unsafe_path_stops_move_and_sound(world):
    start_guide(world)
    world.see(safe=False)
    assert wait(lambda: world.moves == ['START', 'STOP'])
    time.sleep(2.8)
    assert world.sounds == [Sound.GUIDE]


def test_evade_keeps_moving_without_recheck(world):
    start_guide(world)
    world.send(world.command, type='evade_command', event_id=EVT)
    assert wait(lambda: ('ACCEPTED', 'siren_on_evacuating') in world.acks)
    time.sleep(2.0)  # 예전 1.5초 재확인 제한을 넘겨도 멈추거나 실패하지 않는다
    assert world.moves == ['START']
    assert not any(status == 'FAILED' for status, _ in world.acks)


def test_safe_hold_stops_move(world):
    start_guide(world)
    world.send(world.command, type='safe_hold', reason='OPERATOR_MANUAL_STOP')
    assert wait(lambda: world.moves == ['START', 'STOP'], 1.0)


def test_malformed_messages_do_not_kill_node(world):
    for text in ('{', '[]', '{}', '{"timestamp": 1}', '{"timestamp": "2026-12-30T00:00:00"}'):
        world.command.publish(String(data=text))
        world.vision.publish(String(data=text))
        world.ack.publish(String(data='{"mission": ""}'))
    start_guide(world)


def test_missing_safety_fields_are_treated_as_unsafe():
    result = parse_assessment({
        'event_id': EVT, 'timestamp': '2026-12-30T11:31:46.100+09:00', 'person_count': True})
    assert (result.person_count, result.is_unknown, result.evac_path_safe) == (None, True, False)
