"""
===============================================================================
[파일 역할] 관제 명령부터 순찰 취소, 배치 응답과 후방 경고까지 본편 노드에서 검증한다.
[소속 파트] robot / amr_navigation
[핵심 로직] 격리 도메인의 실제 구독·발행과 가짜 Nav2 응답으로 명령 순서와 중단을 확인한다.
[입출력 계약] /amr/ws_command, /amr/evade_signal → /amr/mission_ack, 격리 부저
[의존성/참고] ROS 2 Jazzy, pytest, 계약 §3.1
[실행 조건] 단일 프로세스에서만 실행한다. 장비와 관제 서버를 사용하지 않는다.
===============================================================================
"""
from concurrent.futures import Future
from datetime import UTC, datetime
from array import array
from pathlib import Path
import json
import math
import numpy as np
import time
from types import SimpleNamespace as Obj
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from irobot_create_msgs.msg import AudioNoteVector
from nav_msgs.msg import OccupancyGrid, Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from std_msgs.msg import String

from amr_navigation.incident_corridor import IncidentCorridor, matches, passage
from amr_navigation.evac_evade_node import EvacEvadeNode
from amr_navigation.emergency_patrol_node import EmergencyPatrolNode


def message(**data):
    """관제 브리지와 같은 JSON 메시지를 만든다."""
    return String(data=json.dumps(data))


@pytest.fixture
def world(request, monkeypatch):
    """로봇별 본편 노드를 띄우고 실제 액션·센서만 대체한다."""
    robot = request.param
    ns = 'robot3' if robot == 'R1' else 'robot11'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(domain_id=87, args=['--ros-args', '-r', f'__ns:=/{ns}', '-p', f'robot_id:={robot}',
                                   '-r', '/cmd_audio:=test_audio'])
    n = EmergencyPatrolNode()
    executor = SingleThreadedExecutor()
    executor.add_node(n)
    evac = EvacEvadeNode() if robot == 'R1' else None
    if evac:
        executor.add_node(evac)
    try:
        n._nav = Mock()
        n._nav.send_goal_async.return_value = Future()
        n._data_age = lambda: 0.02
        n._zone = Mock()
        n._zone.has_left.return_value = False
        n._robot_xy = (1., 2.)
        n._patrolling = n._moving = True
        n._route = [('A', 0., 0., 0.)]
        patrol = Mock(goal_id='old')
        patrol.cancel_goal_async.return_value = Future()
        patrol.get_result_async.return_value = Future()
        n._on_goal_response(n._goal_id, Obj(result=lambda: patrol))
        acks, audio = [], []
        n.create_subscription(String, '/amr/mission_ack', lambda msg: acks.append(json.loads(msg.data)), 10)
        n.create_subscription(AudioNoteVector, 'test_audio', lambda msg: audio.append(len(msg.notes)), 10)
        pub = n.create_publisher(String, '/amr/ws_command', 10)
        risk = n.create_publisher(String, '/amr/evade_signal', 10)

        def wait(done):
            """조건이 2초 안에 성립하지 않으면 무한 대기 없이 실패한다."""
            deadline = time.monotonic() + 2
            while not done():
                assert time.monotonic() < deadline, (acks, audio)
                executor.spin_once(timeout_sec=0.02)

        wait(lambda: pub.get_subscription_count() and n.emergency._acks.get_subscription_count() >= (3 if evac else 2)
             and (robot == 'R1' or (risk.get_subscription_count() and n.emergency._warning.audio.get_subscription_count())))
        cmd = dict(type='dispatch_emergency', event_id='case', target_robot=robot,
                   role='FRONT_SUPERVISOR' if robot == 'R1' else 'REAR_GUARD',
                   target_pose=dict(x=1., y=2., yaw=0.), enable_warning=robot == 'R2')
        yield Obj(n=n, robot=robot, cmd=cmd, pub=pub, wait=wait, risk=risk, evac=evac,
                  patrol=patrol, acks=acks, audio=audio)
    finally:
        executor.shutdown()
        if evac:
            evac.destroy_node()
        n.destroy_node()
        rclpy.shutdown()


def cancel_patrol(w, crossing=False):
    """취소 접수만으로 배치하지 않고 순찰 종료 결과까지 기다리는지 검사한다."""
    w.pub.publish(message(**w.cmd))
    w.wait(lambda: w.acks)
    assert w.acks[0]['status'] == 'ACCEPTED'
    w.n.emergency._command(message(**w.cmd))
    w.patrol.cancel_goal_async.assert_called_once()
    w.patrol.cancel_goal_async.return_value.set_result(Obj(return_code=0, goals_canceling=[w.patrol]))
    w.n.emergency._poll_dispatch()
    w.n._nav.send_goal_async.assert_not_called()
    w.patrol.get_result_async.return_value.set_result(Obj(status=GoalStatus.STATUS_CANCELED))
    w.n.emergency._poll_dispatch()
    if crossing:
        w.n._nav.send_goal_async.assert_not_called()
    else:
        w.n._nav.send_goal_async.assert_called_once()


@pytest.mark.parametrize('world', ['R1', 'R2'], indirect=True)
def test_dispatch(world):
    """도착 전 경고 차단과 도착 후 R2 위험 신호·승인 처리를 확인한다."""
    w = world
    cancel_patrol(w)
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    w.n._nav.send_goal_async.return_value.set_result(handle)
    handle.get_result_async.return_value.set_result(Obj(status=GoalStatus.STATUS_SUCCEEDED,
                                                       result=Obj(error_code=0)))
    w.n.emergency._poll_dispatch()
    assert w.n.emergency._mission and not w.audio
    now = w.n.get_clock().now().nanoseconds
    for i in range(5):
        odom = Odometry()
        odom.header.stamp = Time(nanoseconds=now - (4-i)*300_000_000).to_msg()
        w.n.emergency._odom(odom)
    w.n.emergency._poll_dispatch()
    assert w.n.emergency._mission  # 배치 이후 위치 갱신 전에는 응답하지 않는다.
    w.n._pose_stamp = now
    w.wait(lambda: len(w.acks) == 2)
    assert w.acks[1]['status'] == 'ARRIVED' and w.acks[1]['robot_id'] == w.robot
    if w.robot == 'R1':
        w.wait(lambda: w.evac._core.event_id == 'case')
        assert w.evac._core.phase.name == 'WARN'
        assert not w.audio
        return
    w.wait(lambda: w.audio)
    assert w.audio and all(count == 2 for count in w.audio)
    w.risk.publish(message(type='evade_signal', robot_id='R2', event_id='case',
                           timestamp=datetime.now(UTC).isoformat(), ttc_sec=2., tte_sec=7.,
                           confidence=.9, approach_speed_mps=1.))
    w.wait(lambda: w.audio[-1] > 2)
    approval = dict(type='return_dock', operator_id='op', timestamp=datetime.now(UTC).isoformat())
    w.n.emergency._command(message(event_id='other', **approval))
    assert w.n.emergency._warning.timer
    w.pub.publish(message(event_id='case', **approval))
    w.wait(lambda: w.n.emergency._warning.timer is None)


@pytest.mark.parametrize('world', ['R2'], indirect=True)
def test_stop_during_acceptance(world):
    """관제 정지 후 늦게 수락한 목표까지 취소하고 경고를 시작하지 않는다."""
    w = world
    cancel_patrol(w)
    w.pub.publish(message(type='safe_hold'))
    w.wait(lambda: len(w.acks) == 2)
    assert w.acks[-1]['status'] == 'FAILED'
    late = Mock(accepted=True)
    w.n._nav.send_goal_async.return_value.set_result(late)
    late.cancel_goal_async.assert_called_once()
    assert w.n.emergency._held and not w.audio


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_invalid_target(world):
    """타 로봇 명령과 금지구역 좌표는 순찰을 취소하지 않는다."""
    w = world
    w.n.emergency._command(message(**(w.cmd | dict(target_robot='R2'))))
    w.n._zone.fits_robot.return_value = False
    w.pub.publish(message(**w.cmd))
    w.wait(lambda: w.acks)
    assert w.acks[0]['status'] == 'FAILED'
    w.patrol.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('world', ['R2'], indirect=True)
def test_timeout_after_acceptance(world):
    """배치 제한 시간이 지난 경우 활성 Nav2 목표를 취소하고 자동 순찰을 차단한다."""
    w = world
    cancel_patrol(w)
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    w.n._nav.send_goal_async.return_value.set_result(handle)
    w.n.emergency._poll_dispatch()
    w.n.emergency._dispatch_start -= 21.
    w.n.emergency._poll_dispatch()
    w.wait(lambda: len(w.acks) == 2)
    handle.cancel_goal_async.assert_called_once()
    assert w.acks[-1]['status'] == 'FAILED' and w.n.emergency._held
    assert not w.n.send_shoulder_goal(1., 2., 0.)


@pytest.mark.parametrize('world', ['R2'], indirect=True)
def test_invalid_approval_during_dispatch(world):
    """승인자나 시각이 누락된 복귀 메시지가 배치를 중단하지 못하게 한다."""
    w = world
    cancel_patrol(w)
    w.n.emergency._command(message(type='return_dock', event_id='case'))
    assert w.n.emergency._mission


def grid(zone):
    """지도 서버가 전달할 셀과 좌표계 정보를 원본과 같은 순서로 만든다."""
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.height, msg.info.width = zone.allowed.shape
    msg.info.resolution = zone.resolution
    msg.info.origin.position.x, msg.info.origin.position.y = zone.origin
    msg.data = array('b', np.where(zone.allowed, 0, np.where(zone.wall_edge, -1, 100)).astype('i1').tobytes())
    return msg


def xy(x, y):
    """기존 교육장 시험 배치와 동일한 좌표를 map으로 변환한다."""
    c, s = math.cos(-0.09619039), math.sin(-0.09619039)
    return -3.701866+c*x-s*y, 0.2541+s*x+c*y


@pytest.fixture
def lane(world):
    """실제 지도 파일과 모의 LoadMap 응답을 사용하는 R1 통로 시험을 준비한다."""
    n = world.n
    semantic = Path(__file__).resolve().parents[4] / 'maps' / 'semantic_map.json'
    gate = IncidentCorridor(n, semantic)
    n.emergency.corridor = gate
    gate.loader = Mock()
    gate.loader.call_async.side_effect = lambda req: Future()
    n._robot_xy = xy(-0.85, 1.12)
    x, y = xy(-1.95, 0.685)
    world.cmd['target_pose'] = dict(x=x, y=y, yaw=0.)
    base = grid(gate.base)
    n._on_mask(base)
    gate._cost(base)
    assert n._zone.contains(*n._robot_xy)
    assert not n._zone.contains(x, y)
    return gate, base


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_crossing_and_restore(world, lane):
    """마스크와 비용이 반영되어야 출발하고, 원복 확인 전까지 대피 계통에 인계하지 않는다."""
    gate, base = lane
    w, n = world, world.n
    cancel_patrol(w, crossing=True)
    assert gate.opened and gate.loader.call_async.call_count == 1
    opened = grid(gate.opened)
    assert not matches(opened, gate.base)
    gate.pending.set_result(Obj(result=0, map=opened))
    n._on_mask(opened)
    n.emergency._poll_dispatch()
    n._nav.send_goal_async.assert_not_called()
    gate._cost(opened)
    n.emergency._poll_dispatch()
    n._nav.send_goal_async.assert_called_once()
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    n._nav.send_goal_async.return_value.set_result(handle)
    n._robot_xy = gate.target[:2]
    n._pose_stamp = n.get_clock().now().nanoseconds
    assert n._zone.has_left(*n._robot_xy) and not gate.opened.has_left(*n._robot_xy)
    handle.get_result_async.return_value.set_result(Obj(status=GoalStatus.STATUS_SUCCEEDED,
                                                       result=Obj(error_code=0)))
    n.emergency._stopped = lambda: True
    n.emergency._poll_dispatch()
    assert gate.restoring and gate.loader.call_async.call_count == 2
    gate.pending.set_result(Obj(result=0, map=base))
    n._on_mask(base)
    n.emergency._poll_dispatch()
    assert n.emergency._mission and not w.evac._core.event_id
    gate._cost(base)
    w.wait(lambda: len(w.acks) == 2 and w.evac._core.event_id == 'case')
    assert w.acks[-1]['status'] == 'ARRIVED' and gate.opened is None


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_stop_while_loading(world, lane):
    """중단 후 늦은 개방 응답은 배치 대신 복원으로만 진행한다."""
    gate, base = lane
    n = world.n
    cancel_patrol(world, crossing=True)
    n.emergency._command(message(type='safe_hold'))
    n.emergency._stopped = lambda: True
    n.emergency._poll_dispatch()
    assert gate.loader.call_async.call_count == 1
    opened = grid(gate.opened)
    gate.pending.set_result(Obj(result=0, map=opened))
    n._on_mask(opened)
    n.emergency._poll_dispatch()
    assert gate.restoring
    gate.pending.set_result(Obj(result=0, map=base))
    n._on_mask(base)
    gate._cost(base)
    n.emergency._poll_dispatch()
    world.wait(lambda: len(world.acks) == 2)
    assert world.acks[-1]['status'] == 'FAILED' and gate.opened is None
    assert n.emergency.blocked
    n._nav.send_goal_async.assert_not_called()


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_passage_bounds(world, lane):
    """허용 차로와 정적 지도 빈칸에만 국한하고 멀거나 범위 밖인 목표를 거절한다."""
    gate, _ = lane
    start = world.n._robot_xy
    for y in (0.685, 0.375):
        opened = passage(gate.base, gate.free, start, xy(-1.95, y))
        assert opened.fits_robot(*xy(-1.95, y))
        assert not opened.contains(*xy(1.95, y))
        assert np.array_equal(gate.base.wall_edge, opened.wall_edge)
    for target in (xy(-1.95, 0.10), xy(2.15, 0.685)):
        with pytest.raises(ValueError):
            passage(gate.base, gate.free, start, target)
    cells, res, origin = gate.free
    with pytest.raises(ValueError):
        passage(gate.base, (np.zeros_like(cells), res, origin), start, xy(-1.95, 0.685))


@pytest.mark.parametrize('world', ['R2'], indirect=True)
def test_rear_shoulder_only(world):
    """R2에는 갓길 밖 목표를 허용하지 않고 취소 전 실패를 보고한다."""
    world.n._zone.fits_robot.return_value = False
    world.n._zone.contains.return_value = False
    world.pub.publish(message(**world.cmd))
    world.wait(lambda: world.acks)
    assert world.acks[0]['status'] == 'FAILED'
    world.patrol.cancel_goal_async.assert_not_called()


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_no_incident_no_opening(world, lane):
    """감지 보고만으로는 출발하지 않고, 승인 영역 밖 목표는 순찰 취소 전에 거절한다."""
    gate, _ = lane
    world.n.emergency._command(message(type='incident_detected', robot_id='R1'))
    x, y = xy(-1.95, 0.10)
    world.cmd['target_pose'] = dict(x=x, y=y, yaw=0.)
    world.pub.publish(message(**world.cmd))
    world.wait(lambda: world.acks)
    assert world.acks[0]['status'] == 'FAILED'
    world.patrol.cancel_goal_async.assert_not_called()
    gate.loader.call_async.assert_not_called()


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_previous_mask_blocks_patrol(world, lane):
    """이전 실행의 마스크가 남아 있으면 일반 주행을 차단한다."""
    gate, _ = lane
    temp = passage(gate.base, gate.free, world.n._robot_xy, xy(-1.95, 0.685))
    world.n._on_mask(grid(temp))
    assert world.n.emergency.blocked and not world.n._patrolling
    assert not world.n.send_shoulder_goal(1., 2., 0.)


@pytest.mark.parametrize('world', ['R1'], indirect=True)
def test_wait_for_spin_completion(world):
    """기존 회전 종료 콜백이 도착하기 전에 다음 이동 요청을 보내지 않는다."""
    n = world.n
    n._spins = 1
    cancel_patrol(world, crossing=True)
    n._on_spin_end()
    n.emergency._poll_dispatch()
    n._nav.send_goal_async.assert_called_once()
