"""
===============================================================================
[파일 역할]    순찰 노드가 회전·도킹·이동 목표를 겹치지 않게 보내는지 단위 시험
[소속 파트]    robot
[핵심 로직]    Nav2와 Create3를 가짜로 바꾸고, 응답이 오는 순서를 직접 정해 검사
               2대 순찰은 상대 위치를 직접 넣어 멈춤, 재출발, 포기를 검사
[입출력 계약]  없음 (이 PC 안의 별도 도메인에서만 노드를 만든다)
[의존성/참고]  pytest, patrol_and_deploy_node.py
===============================================================================
"""

import json
import time
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from amr_navigation.pair_gap import make_status
from amr_navigation.patrol_and_deploy_node import (
    GAP_TIMEOUT, PatrolAndDeployNode, WAIT_TIMEOUT)
from amr_navigation.shoulder_zone import ShoulderZone
import numpy as np
import pytest
import rclpy
from rclpy.task import Future
from std_msgs.msg import String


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


@pytest.fixture
def pair(monkeypatch, tmp_path):
    """3m x 2m 고리의 아래쪽 (2.5, 1.0)에 있는 뒤 로봇(R2)."""
    monkeypatch.delenv('ROS_DISCOVERY_SERVER', raising=False)
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
    path = tmp_path / 'semantic_map.json'
    path.write_text(json.dumps({'shoulder': {
        'patrol_points': [[1.0, 1.0], [3.5, 1.0], [3.5, 3.0], [1.0, 3.0]]}}))
    rclpy.init(domain_id=97, args=[
        '--ros-args', '-p', f'semantic_map:={path}', '-p', 'pair_role:=follower'])
    node = PatrolAndDeployNode()
    node._zone = ShoulderZone(np.ones((80, 80), dtype=bool), 0.05, (0.0, 0.0))
    node._robot_xy = (1.5, 1.0)
    node._map_pose = lambda: (1.5, 1.0, 0.0)
    node._data_age = lambda: 0.0
    node._nav = FakeServer()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def see(node, x, y, state='PATROL', docked=False, late=0.0):
    """앞 로봇의 상태를 받고 정기 검사를 한 번 한다."""
    seconds = node.get_clock().now().nanoseconds / 1e9 - late
    node._on_peer(String(data=make_status('leader', seconds, (x, y, 0.0), state, docked, True)))
    node._peer_lost = -1e9  # 안정될 때까지 기다리는 1초는 이 시험의 대상이 아니다
    node._check_state()


def start(node):
    """순찰을 시작하고 응답을 반환한다."""
    return node._on_start_patrol(None, SimpleNamespace(success=None, message=''))


def test_pair_follower_keeps_gap(pair):
    """뒤 로봇은 간격이 벌어질 때까지 서 있고, 가까워지면 취소하고, 다시 벌어지면 간다."""
    see(pair, 2.2, 1.0, 'IDLE')
    assert start(pair).success and pair._phase == 'hold' and not pair._nav.sent
    assert pair._route[0][1:3] == (3.5, 1.0), '가까운 지점이 아니라 앞쪽 지점으로 가야 한다'
    see(pair, 3.45, 1.0)
    goal = reply(pair._nav.sent[0], FakeGoal())
    see(pair, 3.1, 1.0)
    assert goal.cancelled and pair._phase == 'hold'
    goal.finish()
    assert pair._patrolling, '간격 때문에 취소한 것을 정지 명령으로 착각하면 안 된다'
    see(pair, 3.5, 1.1)
    assert len(pair._nav.sent) == 2 and pair._phase == 'go'


def test_pair_stops_when_peer_is_lost(pair):
    """상대 위치가 끊기거나 오래된 값이면 멈추고, 계속 안 오면 끝내야 한다."""
    see(pair, 3.5, 1.0)
    assert start(pair).success and len(pair._nav.sent) == 1
    goal = reply(pair._nav.sent[0], FakeGoal())
    see(pair, 3.5, 1.0, late=2.0)
    assert goal.cancelled and pair._phase == 'hold'
    pair._wait_started = pair._peer_known = time.monotonic() - WAIT_TIMEOUT
    pair._check_state()
    assert not pair._patrolling


def test_pair_gives_up_when_peer_never_moves(pair):
    """상대가 보이지만 간격이 끝내 맞지 않으면 무한정 기다리지 않는다."""
    see(pair, 2.2, 1.0, 'IDLE')
    start(pair)
    pair._wait_started = time.monotonic() - GAP_TIMEOUT
    see(pair, 2.2, 1.0, 'IDLE')
    assert not pair._patrolling


def test_pair_passes_docked_leader_only_after_its_patrol(pair):
    """출발 전 도크에 있는 앞 로봇은 기다리고, 다 돌고 도킹한 앞 로봇은 지나가야 한다."""
    see(pair, 2.2, 1.0, 'IDLE', docked=True)
    start(pair)
    see(pair, 2.2, 1.0, 'IDLE', docked=True)
    assert not pair._nav.sent
    see(pair, 2.2, 1.0, 'PATROL')
    see(pair, 2.2, 1.0, 'IDLE', docked=True)
    assert len(pair._nav.sent) == 1


def test_pair_refuses_bad_start(pair):
    """상대를 모르거나 앞뒤가 바뀌었으면 시작하지 않아야 한다."""
    assert '위치' in start(pair).message
    see(pair, 1.1, 1.0)
    assert '앞뒤' in start(pair).message
    assert not pair._patrolling


def test_stop_while_holding_gap(pair):
    """간격을 기다리는 중에 정지하면, 간격이 맞아도 다시 출발하지 않아야 한다."""
    see(pair, 2.2, 1.0, 'IDLE')
    start(pair)
    pair._on_stop_patrol(None, SimpleNamespace(success=None))
    see(pair, 3.5, 1.0)
    assert not pair._nav.sent


def near_corner(node, distance):
    """모서리에서 distance만큼 떨어졌다는 Nav2 피드백을 준다."""
    _, x, y = node._route[0][:3]
    here = SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=x - distance, y=y)))
    node._on_feedback(node._goal_id, SimpleNamespace(
        feedback=SimpleNamespace(current_pose=here, distance_remaining=distance)))


def test_pair_gets_closer_to_corner(pair):
    """두 대일 때는 15cm 앞에서 돌지 않고 10cm까지 가야 몸체가 빨간 선에 닿지 않는다."""
    see(pair, 3.5, 1.0)
    start(pair)
    corner = pair._route[0]
    near_corner(pair, 0.14)
    assert pair._phase == 'go' and pair._route[0] == corner
    near_corner(pair, 0.09)
    assert pair._phase != 'go' or pair._route[0] != corner


def test_single_robot_keeps_corner_radius(node):
    """한 대일 때의 도착 기준 15cm는 그대로여야 한다."""
    arrived = []
    node._arrive = lambda: arrived.append(True)
    node._patrolling, node._phase, node._straight = True, 'go', False
    node._route = [(0, 2.0, 2.0), (1, 3.0, 3.0)]
    near_corner(node, 0.16)
    assert not arrived
    near_corner(node, 0.14)
    assert arrived


def test_pair_turns_once_at_dock_front(pair):
    """두 대일 때 도크 앞에서는 이동을 끝내고 한 번 돈 뒤, 선을 찾지 않고 바로 도킹한다."""
    pair._spin, pair._remaining_turn = FakeServer(), lambda: 1.5
    docked = []
    pair._start_docking = lambda: docked.append(True)
    see(pair, 3.5, 1.0)
    start(pair)
    pair._route = [('도크 앞', 3.0, 1.0, 0.0)]
    goal = reply(pair._nav.sent[0], FakeGoal())
    near_corner(pair, 0.09)
    assert goal.cancelled and not docked and not pair._spin.sent
    goal.finish()
    assert len(pair._spin.sent) == 1, '이동이 끝난 뒤에 돌아야 한다'
    pair._remaining_turn = lambda: 0.0
    reply(pair._spin.sent[0], FakeGoal()).finish(GoalStatus.STATUS_SUCCEEDED)
    assert docked and not pair._route


def test_single_robot_leaves_dock_front_to_nav2(node):
    """한 대일 때 도크 앞의 마지막 방향은 지금처럼 Nav2가 맞춘다."""
    arrived = []
    node._arrive = lambda: arrived.append(True)
    node._patrolling, node._phase, node._straight = True, 'go', False
    node._route = [('도크 앞', 2.0, 2.0, 0.0)]
    near_corner(node, 0.05)
    assert not arrived
