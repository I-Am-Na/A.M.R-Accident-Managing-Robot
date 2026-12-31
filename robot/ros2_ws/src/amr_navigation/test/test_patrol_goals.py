"""
===============================================================================
[파일 역할]    순찰 노드가 회전·도킹·이동 목표를 겹치지 않게 보내는지 단위 시험
[소속 파트]    robot
[핵심 로직]    Nav2와 Create3를 가짜로 바꾸고, 응답이 오는 순서를 직접 정해 검사
[입출력 계약]  없음 (이 PC 안의 별도 도메인에서만 노드를 만든다)
[의존성/참고]  pytest, patrol_and_deploy_node.py
===============================================================================
"""

from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from amr_navigation.patrol_and_deploy_node import PatrolAndDeployNode
from amr_navigation.shoulder_zone import ShoulderZone
import numpy as np
import pytest
import rclpy
from rclpy.task import Future


class FakeGoal:
    """수락된 목표. finish()를 불러야 끝난다."""

    def __init__(self, accepted=True):
        self.accepted = accepted
        self.cancelled = False
        self._results = []

    def cancel_goal_async(self):
        """취소 요청을 기록만 한다. 실제로 멈추는 것은 나중의 일이다."""
        self.cancelled = True

    def get_result_async(self):
        """끝날 때 채워질 결과를 준다."""
        self._results.append(Future())
        return self._results[-1]

    def finish(self, status=GoalStatus.STATUS_CANCELED, docked=False):
        """목표를 끝낸다."""
        for future in self._results:
            future.set_result(SimpleNamespace(
                status=status, result=SimpleNamespace(is_docked=docked)))


class FakeServer:
    """보낸 목표를 모아 두고, 수락 응답을 시험이 정한 때에 준다."""

    def __init__(self):
        self.sent = []

    def server_is_ready(self):
        """항상 준비됨."""
        return True

    def send_goal_async(self, goal, feedback_callback=None):
        """목표를 기록하고 응답 대기 상태로 둔다."""
        self.sent.append(Future())
        return self.sent[-1]


@pytest.fixture
def node(monkeypatch):
    """4m x 4m 빈 갓길 한가운데에 있는 순찰 노드."""
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    rclpy.init(domain_id=97)
    node = PatrolAndDeployNode()
    node._zone = ShoulderZone(np.ones((80, 80), dtype=bool), 0.05, (0.0, 0.0))
    node._robot_xy = (2.0, 2.0)
    node._nav, node._spin, node._dock = FakeServer(), FakeServer(), FakeServer()
    node._remaining_turn = lambda: 1.5
    node._dock_pose = (3.0, 3.0, 0.0)
    node._patrol_points = [(1.0, 1.0), (3.0, 1.0)]
    yield node
    node.destroy_node()
    rclpy.shutdown()


def start_turning(node):
    """모서리에서 회전 명령을 보낸 직후의 상태로 만든다."""
    node._route = [('모서리', 2.0, 2.0, 1.5), ('다음', 2.0, 3.0, 1.5)]
    node._patrolling = True
    node._phase = 'turn'
    node._turn()


def reply(future, goal):
    """응답을 전달한다. 실행기를 돌리지 않으므로 콜백이 그 자리에서 실행된다."""
    future.set_result(goal)
    return goal


def test_new_goal_waits_for_spin_to_end(node):
    """회전 중에 받은 목표는 회전이 끝난 것이 확인된 뒤에만 나가야 한다."""
    start_turning(node)
    spin = reply(node._spin.sent[0], FakeGoal())
    assert not node.send_shoulder_goal(9.0, 9.0, 0.0)
    assert not spin.cancelled, '거부한 목표 때문에 회전을 멈추면 안 된다'
    assert node.send_shoulder_goal(3.0, 2.0, 0.0)
    assert spin.cancelled and not node._nav.sent
    spin.finish()
    assert len(node._nav.sent) == 1


def test_new_goal_waits_for_unaccepted_spin(node):
    """아직 수락 전인 회전도 수락 후 취소되어 끝날 때까지 기다려야 한다."""
    start_turning(node)
    assert node.send_shoulder_goal(3.0, 2.0, 0.0)
    spin = reply(node._spin.sent[0], FakeGoal())
    assert spin.cancelled and not node._nav.sent
    spin.finish()
    assert len(node._nav.sent) == 1


def test_stop_while_waiting_for_spin(node):
    """회전이 끝나기를 기다리는 중에 정지하면 새 목표도 나가지 않아야 한다."""
    start_turning(node)
    spin = reply(node._spin.sent[0], FakeGoal())
    node.send_shoulder_goal(3.0, 2.0, 0.0)
    node.cancel_goal()
    spin.finish()
    assert not node._nav.sent


def test_gives_up_when_spin_end_is_unknown(node):
    """회전이 끝났다는 응답이 오지 않으면 포기하되, 다음 목표는 다시 받아야 한다."""
    start_turning(node)
    reply(node._spin.sent[0], FakeGoal())
    node.send_shoulder_goal(3.0, 2.0, 0.0)
    node._spin_deadline = 0.0
    node._check_state()
    assert not node._nav.sent and not node._moving
    assert node.send_shoulder_goal(3.0, 2.0, 0.0)
    assert len(node._nav.sent) == 1


def test_old_dock_reply_does_not_touch_new_patrol(node):
    """정지 후 새 순찰을 시작했으면, 늦게 온 이전 도킹의 수락과 결과를 무시해야 한다."""
    def dock_then_restart(before_restart):
        node.cancel_goal()
        node._patrolling = True
        node._start_docking()
        before_restart()
        node.cancel_goal()
        response = node._on_start_patrol(None, SimpleNamespace(success=None, message=''))
        assert response.success

    dock_then_restart(lambda: None)
    late = reply(node._dock.sent[0], FakeGoal())
    assert late.cancelled and node._patrolling and node._route

    accepted = FakeGoal()
    dock_then_restart(lambda: reply(node._dock.sent[1], accepted))
    accepted.finish()
    assert node._patrolling and node._route


def test_dock_result_ends_patrol(node):
    """정상적으로 도킹하면 순찰이 끝나야 한다."""
    node._patrolling = True
    node._start_docking()
    reply(node._dock.sent[0], FakeGoal()).finish(GoalStatus.STATUS_SUCCEEDED, docked=True)
    assert not node._patrolling
