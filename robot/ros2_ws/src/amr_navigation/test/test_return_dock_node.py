"""
===============================================================================
[파일 역할]    return_dock_node의 ROS 2 통신 통합 테스트 (로봇·Nav2 없이 실행)
[소속 파트]    robot
[핵심 로직]    가짜 Nav2·도킹 서버로 승인 -> 복귀 -> 도킹 -> 보고와 취소를 검증
[입출력 계약]  - Input : /amr/ws_command, /amcl_pose
               - Output: /navigate_to_pose, /dock, mission_ack(RETURN_DOCK)
[의존성/참고]  rclpy, pytest / 시나리오 S-06·S-07. 실제 로봇과 다른 도메인 사용
===============================================================================
"""

import json
import threading
import time

from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock
from nav2_msgs.action import NavigateToPose
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from amr_navigation.return_dock_node import ReturnDockNode

EVT = 'EVT-1'


class World(Node):
    """브릿지·AMCL·Nav2·Create3 역할을 대신하는 노드."""

    def __init__(self):
        super().__init__('fake_world')
        self.steps, self.acks = [], []
        self.dock_results = [True]
        self.hold_nav = False
        self.nav_active = True
        self.cancelled = False
        self.command = self.create_publisher(String, '/amr/ws_command', 10)
        self.pose = self.create_publisher(
            PoseWithCovarianceStamped, '/amcl_pose',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(String, '/amr/mission_ack', self._on_ack, 10)
        group = ReentrantCallbackGroup()
        self.group = group
        self.servers = [ActionServer(self, Dock, '/dock', self._dock, callback_group=group)]

    def start_nav(self):
        self.servers.append(ActionServer(
            self, NavigateToPose, '/navigate_to_pose', self._navigate,
            goal_callback=lambda _: (
                GoalResponse.ACCEPT if self.nav_active else GoalResponse.REJECT),
            cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group))

    def _on_ack(self, msg):
        data = json.loads(msg.data)
        self.acks.append((data['robot_id'], data['mission'], data['status'], data['detail']))

    def _navigate(self, handle):
        self.steps.append(('nav', handle.request.pose.pose.position.x))
        deadline = time.time() + 5.0
        while self.hold_nav and time.time() < deadline:
            if handle.is_cancel_requested:
                handle.canceled()
                self.cancelled = True
                return NavigateToPose.Result()
            time.sleep(0.02)
        handle.succeed()
        return NavigateToPose.Result()

    def _dock(self, handle):
        self.steps.append(('dock',))
        handle.succeed()
        return Dock.Result(is_docked=self.dock_results.pop(0))

    def send(self, **data):
        self.command.publish(String(data=json.dumps(data)))

    def approve(self):
        self.send(type='dispatch_emergency', event_id=EVT, target_robot='R2')
        time.sleep(0.2)
        assert self.steps == []  # 승인 전에는 움직이지 않는다
        self.send(type='return_dock', event_id=EVT, operator_id='op_01')


def wait(condition, timeout=3.0):
    end = time.time() + timeout
    while time.time() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


@pytest.fixture
def world(request):
    # 실제 로봇(DOMAIN 3/4)에 테스트 명령이 나가지 않도록 별도 도메인을 강제한다.
    rclpy.init(domain_id=87)
    node = ReturnDockNode(parameter_overrides=[
        Parameter('robot_id', value='R2'),
        Parameter('dock_approach_pose', value=[1.5, 0.0, 0.0])])
    fake = World()
    nav_running = getattr(request, 'param', True)  # False: Nav2가 아직 켜지지 않은 상황
    if nav_running:
        fake.start_nav()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(fake)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    fake.pose.publish(PoseWithCovarianceStamped())
    assert wait(lambda: node._nav.server_is_ready() == nav_running and node._dock.server_is_ready()
                and node._core._localized and fake.command.get_subscription_count()
                and node._ack_pub.get_subscription_count(), 10.0)
    yield fake
    executor.shutdown()
    thread.join(timeout=5.0)
    for server in fake.servers:
        server.destroy()
    node.destroy_node()
    fake.destroy_node()
    rclpy.shutdown()


def test_approved_return_drives_docks_and_reports(world):
    world.approve()
    sent = time.time()
    assert wait(lambda: world.steps)
    print(f'return_dock -> nav goal {1000 * (time.time() - sent):.0f} ms')
    assert wait(lambda: len(world.acks) == 2)
    assert world.steps == [('nav', 1.5), ('dock',)]
    assert world.acks == [('R2', 'RETURN_DOCK', 'ACCEPTED', 'returning'),
                          ('R2', 'RETURN_DOCK', 'ARRIVED', 'docked')]


def test_dock_action_without_real_docking_retries_then_fails(world):
    world.dock_results = [False, False]
    world.approve()
    assert wait(lambda: ('R2', 'RETURN_DOCK', 'FAILED', 'dock_failed') in world.acks)
    assert world.steps == [('nav', 1.5), ('dock',)] * 2


@pytest.mark.parametrize('world', [False], indirect=True)
def test_approval_before_nav_starts_is_executed_when_nav_connects(world):
    world.approve()
    time.sleep(1.0)
    assert world.steps == []
    assert world.acks == [('R2', 'RETURN_DOCK', 'ACCEPTED', 'returning')]
    world.start_nav()
    assert wait(lambda: ('R2', 'RETURN_DOCK', 'ARRIVED', 'docked') in world.acks)
    assert world.steps == [('nav', 1.5), ('dock',)]


def test_approval_while_nav_is_starting_is_executed_when_active(world):
    world.nav_active = False  # 실제 bt_navigator처럼 보이기는 하지만 목표를 거절한다
    world.approve()
    time.sleep(1.2)
    assert world.acks == [('R2', 'RETURN_DOCK', 'ACCEPTED', 'returning')]
    world.nav_active = True
    assert wait(lambda: ('R2', 'RETURN_DOCK', 'ARRIVED', 'docked') in world.acks)
    assert world.steps == [('nav', 1.5), ('dock',)]


def test_safe_hold_cancels_return(world):
    world.hold_nav = True
    world.approve()
    assert wait(lambda: world.steps)
    world.send(type='safe_hold', reason='OPERATOR_MANUAL_STOP')
    assert wait(lambda: world.cancelled, 1.0)
    assert wait(lambda: ('R2', 'RETURN_DOCK', 'FAILED', 'safe_hold') in world.acks)
    time.sleep(0.3)
    assert world.steps == [('nav', 1.5)]


def test_command_for_other_robot_and_malformed_json_are_ignored(world):
    for text in ('{', '[]', '{}'):
        world.command.publish(String(data=text))
    world.send(type='dispatch_emergency', event_id=EVT, target_robot='R1')
    world.send(type='return_dock', event_id=EVT)
    assert wait(lambda: world.acks == [('R2', 'RETURN_DOCK', 'FAILED', 'event_mismatch')])
    assert world.steps == []
