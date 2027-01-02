"""
===============================================================================
[파일 역할] STEP 4 임무 인계와 안전지대·명령·동료 상태의 실패 조건을 검증한다.
[소속 파트] robot / amr_navigation / test
[핵심 로직] 모의 관제와 실제 ROS 콜백 → 배치 취소 확인 → R1 대피·R2 갓길 회피 → 복귀·도킹
[입출력 계약] a114f9c 내부 START/STOP, 결과와 계약 §3.1 mission_ack
[의존성/참고] SDD S-02~04·06, Jazzy, pytest, 팀 배치 시험의 지도 변환·격자
[실행 조건] 도메인 87 OFF. 실제 구동기·카메라·PC3와 연결하지 않는다.
===============================================================================
"""
from concurrent.futures import Future
from datetime import datetime, timezone
import hmac
import json
import math
import socket
from pathlib import Path
from runpy import run_path
import time
from types import SimpleNamespace as Obj
from unittest.mock import Mock

from action_msgs.msg import GoalStatus
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from amr_navigation.evac_evade_core import EvacEvadeCore
from amr_navigation.evac_evade_node import EvacEvadeNode
from amr_navigation.incident_corridor import IncidentCorridor
from amr_navigation.mission_node import MissionPatrolNode
from amr_navigation.mission_observer import MissionObserver
from amr_navigation.mission_peer import PeerLink, settings, unpack
from amr_navigation.pair_gap import make_status
from amr_navigation.return_dock_node import ReturnDockNode
from test_emergency_controller import grid, xy

PACKAGE = Path(__file__).resolve().parents[1]
MAP = PACKAGE.parents[2] / 'maps/semantic_map.json'
LATEST = hasattr(EvacEvadeCore, 'on_move_result')


def message(kind, **kw):
    """촬영·명령 시각을 포함한 모의 관제 JSON을 만든다."""
    data = dict(type=kind, timestamp=datetime.now(timezone.utc).isoformat(),
                robot_id='R1', event_id='case')
    return String(data=json.dumps(data | kw))


def response(status=GoalStatus.STATUS_SUCCEEDED):
    """제어기가 응답 시간을 제어할 수 있는 액션 결과를 만든다."""
    return Obj(status=status, result=Obj(error_code=0, is_docked=True))


def goal(done=False):
    """수락된 모의 Nav2 또는 도킹 목표의 Future를 만든다."""
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    if done:
        handle.get_result_async.return_value.set_result(response())
    future = Future()
    future.set_result(handle)
    return future


@pytest.fixture
def world(monkeypatch, request):
    """실제 R1/R2 주행·복귀·대피 노드를 한 실행기로 격리한다. 센서와 액션은 모의다."""
    robot = getattr(request, 'param', 'R1')
    ns = 'robot3' if robot == 'R1' else 'robot11'
    monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'OFF')
    rclpy.init(domain_id=87, args=['--ros-args','-r',f'__ns:=/{ns}', '-p',f'robot_id:={robot}',
        '-p','safe_xy:=[2.0, 2.0]', '-p','dock_approach_pose:=[3.0, 2.0, 0.0]',
        '-r','return_dock_node:/amr/ws_command:=mission_command',
        '-r','evac_evade_node:/amr/ws_command:=mission_command'])
    ex = SingleThreadedExecutor()
    nodes = []
    try:
        n = MissionPatrolNode()
        nodes.append(n)
        dock = ReturnDockNode()
        nodes.append(dock)
        evac = None
        if robot == 'R1' and LATEST:
            evac = EvacEvadeNode()
            nodes.append(evac)
        for item in nodes:
            ex.add_node(item)
        dock._nav, dock._dock = Mock(), Mock()
        dock._nav.send_goal_async.side_effect = lambda g: goal(True)
        dock._dock.send_goal_async.side_effect = lambda g: goal(True)
        dock._core.on_localized()
        n._nav = Mock()
        n._nav.send_goal_async.side_effect = lambda g: goal()
        n._zone = Mock()
        n._zone.has_left.return_value = False
        n._robot_xy = (1., 2.)
        n._map_pose = lambda: (*n._robot_xy, math.pi)
        n._data_age = lambda: .01
        n._pose_stamp = n.get_clock().now().nanoseconds
        c = n.emergency
        c._stopped = lambda: True
        pub = n.create_publisher(String, '/amr/ws_command', 10)
        people = n.create_publisher(String, '/robot1/vision/evac_assessment', 10)
        acks, moves = [], []
        n.create_subscription(String, '/amr/mission_ack', lambda m: acks.append(json.loads(m.data)), 10)
        n.create_subscription(String, '/amr/evac_move_result', lambda m: moves.append(json.loads(m.data)), 10)

        def wait(condition):
            """2초 안에 조건이 맞지 않으면 사건 이력과 함께 실패한다."""
            end = time.monotonic()+2
            while not condition():
                assert time.monotonic() < end, (acks, moves)
                ex.spin_once(timeout_sec=.01)

        wait(lambda: pub.get_subscription_count() == 1 and
             c.forward.get_subscription_count() == (2 if evac else 1)
             and (not evac or people.get_subscription_count() == 2))
        yield Obj(n=n, c=c, d=c.drive, dock=dock, evac=evac, pub=pub, people=people,
                  wait=wait, acks=acks, moves=moves, robot=robot)
    finally:
        ex.shutdown()
        for item in nodes:
            item.destroy_node()
        rclpy.shutdown()


def dispatch(w):
    """모의 관제 명령에서 순찰 취소와 배치 완료까지 실제 토픽으로 진행한다."""
    n = w.n
    n._patrolling = n._moving = True
    n._route = [('A', 0., 0., 0.)]
    patrol = Mock(goal_id='old')
    patrol.cancel_goal_async.return_value = Future()
    patrol.get_result_async.return_value = Future()
    n._goal_handle = patrol
    w.pub.publish(message('dispatch_emergency', target_robot=w.robot,
                  role='FRONT_SUPERVISOR' if w.d else 'REAR_GUARD',
                  target_pose=dict(x=1., y=2., yaw=0.), enable_warning=not w.d))
    w.wait(lambda: w.acks)
    assert w.acks[0]['status'] == 'ACCEPTED'
    patrol.cancel_goal_async.return_value.set_result(Obj(return_code=0, goals_canceling=[patrol]))
    patrol.get_result_async.return_value.set_result(response(GoalStatus.STATUS_CANCELED))
    w.wait(lambda: w.c._mission.handle is not None)
    n._pose_stamp = n.get_clock().now().nanoseconds
    w.c._mission.result.set_result(response())
    w.wait(lambda: w.c.deployed and len(w.acks) == 2)
    w.wait(lambda: w.dock._core._event_id == 'case')


def people():
    """같은 사건의 인원과 경로가 안전한 최신 관측을 반환한다."""
    return message('person_count', person_count=2, is_unknown=False, evac_path_safe=True)


@pytest.mark.parametrize('world', ['R1','R2'], indirect=True)
def test_chain(world):
    """최신 대피 판단과 주행 결과·승인·도킹 왕복을 확인한다. 구버전은 진입 차단을 확인한다."""
    w = world
    if w.d and not LATEST:
        pytest.skip("a114f9c 대피 노드와 함께 별도 검증")
    dispatch(w)
    if w.d:
        w.wait(lambda: w.evac._core.event_id == 'case')
        w.people.publish(people())
        w.wait(lambda: w.d.motion and w.d.motion.handle)
        w.pub.publish(message('evade_command', action='VERIFY_PERSON_AND_EVADE'))
        w.wait(lambda: w.evac._core.phase.name == 'EVAC')
        assert not w.d.stopping
        w.n._robot_xy = (2., 2.)
        w.n._pose_stamp = w.n.get_clock().now().nanoseconds
        w.d.motion.result.set_result(response())
        w.wait(lambda: w.moves and w.evac._core._checking)
        assert w.moves[0]['status'] == 'ARRIVED' and not w.c.checked
        w.people.publish(people())
        w.wait(lambda: w.c.checked and any(a['mission']=='EVADE' and a['status']=='ARRIVED' for a in w.acks))
        assert [a['detail'] for a in w.acks if a['mission']=='EVADE' and a['status']=='ARRIVED'] == ['all_present']
    else:
        assert w.c._warning.timer
    w.pub.publish(message('return_dock', operator_id='op'))
    w.wait(lambda: w.c._event is None and any(a['mission']=='RETURN_DOCK' and
                                             a['status']=='ARRIVED' for a in w.acks))
    assert not w.n._patrolling
    w.dock._nav.send_goal_async.assert_called_once()
    w.dock._dock.send_goal_async.assert_called_once()


def begin(w):
    """독립 이동 시험의 배치 직후 상태를 준비한다."""
    w.c._event = 'case'
    w.c.deployed = True
    w.d.deploy('case', (1.,2.,0.), False)
    w.d.assess(people())
    w.d.move(message('evac_move', action='START'))
    w.d.poll()


def test_stop_late(world):
    """늦은 수락은 취소하고 최종 종료가 확인되기 전의 재출발을 보류한다."""
    w = world
    late = Future()
    w.n._nav.send_goal_async.side_effect = [late, goal()]
    begin(w)
    w.d.move(message('evac_move', action='STOP'))
    w.d.move(message('evac_move', action='START'))
    w.d.poll()
    handle = goal().result()
    late.set_result(handle)
    w.d.poll()
    handle.cancel_goal_async.assert_called_once()
    assert w.n._nav.send_goal_async.call_count == 1
    handle.get_result_async.return_value.set_result(response(GoalStatus.STATUS_CANCELED))
    w.d.poll()
    w.d.poll()
    assert w.n._nav.send_goal_async.call_count == 2 and not w.moves


@pytest.mark.parametrize('bad', ['time','event','robot','unsafe','hold','sensor','reject','peer'])
def test_invalid(world, bad):
    """오래된 명령·다른 사건·센서 장애·목표 거절·상대 위치 유실에 대한 차단을 확인한다."""
    w = world
    if bad in ('time','event','robot'):
        w.d.deploy('case', (1.,2.,0.), False)
        w.d.assess(people())
        fields = {'time':dict(timestamp='bad'),'event':dict(event_id='other'),'robot':dict(robot_id='R2')}
        w.d.move(message('evac_move', action='START', **fields[bad]))
        assert not w.d.active
        return
    if bad == 'reject':
        rejected = goal()
        rejected.result().accepted = False
        w.n._nav.send_goal_async.side_effect = [rejected]
    begin(w)
    if bad == 'unsafe':
        w.d.assess(message('person_count', is_unknown=True))
    elif bad == 'hold':
        w.c._command(message('safe_hold'))
    elif bad == 'sensor':
        w.n._data_age = lambda: 1.
    elif bad == 'peer':
        w.c.peer_ok = lambda: False
    w.d.poll()
    assert w.d.stopping and w.d.error
    if bad != 'reject':
        w.d.motion.request.result().cancel_goal_async.assert_called_once()


def test_early_return(world):
    """대피 중 종료 승인으로 목표가 겹치지 않게 한다."""
    w = world
    begin(w)
    w.c._command(message('return_dock', operator_id='test'))
    w.wait(lambda: w.acks)
    assert w.acks[-1]['detail'] == 'return_blocked'
    w.dock._nav.send_goal_async.assert_not_called()


def test_reverse_corridor(world):
    """실측 지도에서 차로→갓길 복원과 최종 회전, 원복 후에만 결과 발행을 검사한다."""
    w = world
    gate = w.c.corridor = IncidentCorridor(w.n, MAP)
    gate.loader = Mock()
    gate.loader.call_async.side_effect = lambda req: Future()
    base = grid(gate.base)
    w.n._on_mask(base)
    gate._cost(base)
    w.n._robot_xy = xy(-1.95,.685)
    w.d.xy = xy(-.85,1.12)
    w.d.deploy('case', (*w.n._robot_xy,0.), True)
    w.d.assess(people())
    w.d.move(message('evac_move', action='START'))
    w.d.poll()
    assert gate.opened and not w.d.motion
    opened = grid(gate.opened)
    gate.pending.set_result(Obj(result=0,map=opened))
    w.n._on_mask(opened)
    gate._cost(opened)
    w.d.poll()
    w.d.poll()
    w.d.motion.result.set_result(response())
    w.n._robot_xy = w.d.xy
    w.n._pose_stamp = w.n.get_clock().now().nanoseconds
    w.n._map_pose = lambda: (*w.d.xy, w.d.goal[2]+1.)
    w.d.poll()
    assert not gate.restoring
    w.n._map_pose = lambda: w.d.goal
    w.d.poll()
    assert gate.restoring and not w.d.finished
    gate.pending.set_result(Obj(result=0,map=base))
    w.n._on_mask(base)
    gate._cost(base)
    w.d.poll()
    assert gate.original and not gate.opened and w.d.finished and not w.d.error


def configure(ns, **changes):
    """실행 목록만 작성한다. 실제 로봇용 도메인에서는 노드를 시작하지 않는다."""
    module = run_path(str(PACKAGE/'launch/mission.launch.py'))
    context = LaunchContext()
    context.launch_configurations.update(dict(namespace=ns, semantic_map=str(MAP),
        safe_xy=json.dumps(xy(-.85,1.12)), dock_pose=json.dumps([*xy(.3,1.12),0.]),
        rgb_frame='optical',forward_yaw_rad='0.') | changes)
    actions = []
    for item in module['generate_launch_description']().entities:
        if isinstance(item, DeclareLaunchArgument):
            item.execute(context)
        if isinstance(item, OpaqueFunction):
            actions.extend(item.execute(context))
    return actions


@pytest.mark.parametrize('ns,domain', [('robot3','3'),('robot11','4')])
def test_launch(ns,domain,monkeypatch,tmp_path):
    """임시 지도와 도메인 경계, 노드 중복, 좌표 누락 및 팀 버전을 검사한다."""
    monkeypatch.setenv('ROS_DOMAIN_ID', domain)
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory', lambda pkg: str(PACKAGE))
    if ns == 'robot3' and not LATEST:
        with pytest.raises(RuntimeError):
            configure(ns)
        return
    actions = configure(ns)
    names = [a.node_executable for a in actions if isinstance(a, Node)]
    assert names.count('return_dock_node') == 1 and 'patrol_and_deploy_node' not in names
    assert names.count('evac_evade_node') == int(ns=='robot3')
    with pytest.raises(ValueError):
        configure(ns,dock_pose='[]')
    with pytest.raises(ValueError):
        configure(ns,mask_server='false')
    monkeypatch.setenv('ROS_DOMAIN_ID','87')
    with pytest.raises(ValueError):
        configure(ns)


def test_peer(monkeypatch,tmp_path):
    """지도·서명·송신 로봇·지연·재전송 불일치 상태를 받지 않는다."""
    keyfile = tmp_path/'key'
    keyfile.write_bytes(b't'*32)
    keyfile.chmod(0o600)
    monkeypatch.setenv('AMR_PAIR_KEY_FILE',str(keyfile))
    _,key = settings(MAP,'192.0.2.1')
    payload = make_status('leader',1000.,(0.,1.,0.),'PATROL',False,True).encode()
    packet = hmac.digest(key,payload,'sha256') + payload
    assert unpack(packet,key,'leader',0.,1000.1)
    assert not unpack(packet,key,'leader',1000.,1000.)
    assert not unpack(packet,key,'leader',0.,1000.6)
    assert not unpack(packet,key,'follower',0.,1000.)
    assert not unpack(packet,b'other','leader',0.,1000.)


def test_observer_reset(world):
    """R1 도킹 완료 이전·타 사건에서 재보고하거나 옛 영상을 재사용하지 않는다."""
    node = Obj(event=None, detector=Obj(reported=False), frames={1:2}, depths=[1], infos=[1],
               get_clock=world.n.get_clock)
    MissionObserver.ack(node,message('mission_ack',mission='DISPATCH_EMERGENCY',status='ACCEPTED'))
    assert node.detector.reported and not node.frames
    MissionObserver.ack(node,message('mission_ack',mission='RETURN_DOCK',status='ARRIVED',event_id='other'))
    assert node.event == 'case'
    MissionObserver.ack(node,message('mission_ack',mission='RETURN_DOCK',status='ARRIVED'))
    assert not node.event and not node.detector.reported and not node.depths and not node.infos


def test_pause_and_resume(world):
    """위험 관측 후 STOP을 받고 실제 정지와 새 안전 확인을 거쳐 재개한다."""
    w = world
    begin(w)
    w.d.poll()
    w.d.assess(message('person_count',is_unknown=True))
    w.d.move(message('evac_move',action='STOP'))
    w.d.motion.result.set_result(response(GoalStatus.STATUS_CANCELED))
    w.d.poll()
    assert not w.d.active and not w.d.finished
    w.d.assess(people())
    w.d.move(message('evac_move', action='START'))
    w.d.poll()
    assert w.n._nav.send_goal_async.call_count == 2


def test_loopback():
    """두 개의 루프백 소켓에서 역할별 위치만 양방향 전송한다. 실물망은 사용하지 않는다."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as a, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as b:
        a.bind(('127.0.0.1',0))
        b.bind(('127.0.0.1',0))
        a.connect(b.getsockname())
        b.connect(a.getsockname())
        for sender, receiver, role in ((a,b,'leader'),(b,a,'follower')):
            tx = Obj(node=Obj(_role=role), key=b'k'*32, sock=sender)
            rx = Obj(node=Obj(_peer_role=role), key=b'k'*32, sock=receiver,last=0.,output=Mock())
            receiver.setblocking(False)
            status = String(data=make_status(role,time.time(),(1.,2.,0.),'PATROL',False,True))
            PeerLink.send(tx,status)
            PeerLink.send(tx,status)
            PeerLink.receive(rx)
            rx.output.publish.assert_called_once_with(status)


@pytest.mark.parametrize('ns,domain,role', [('robot3','3','leader'),('robot11','4','follower')])
def test_pair_launch(ns,domain,role,monkeypatch,tmp_path):
    """독립 마스크를 사용하는 양쪽 실행 목록을 점검한다. 외부 소켓은 열지 않는다."""
    monkeypatch.setenv('ROS_DOMAIN_ID',domain)
    monkeypatch.setattr('ament_index_python.packages.get_package_share_directory',lambda pkg: str(PACKAGE))
    key = tmp_path/'k'
    key.write_bytes(b'x'*32)
    key.chmod(0o600)
    monkeypatch.setenv('AMR_PAIR_KEY_FILE',str(key))
    args = dict(pair_role=role,peer_ip='192.0.2.2')
    if ns == 'robot3' and not LATEST:
        with pytest.raises(RuntimeError, match='a114f9c'):
            configure(ns,**args)
        return
    actions = configure(ns,**args)
    names = [a.node_executable for a in actions if isinstance(a, Node)]
    assert names.count('peer_scan_filter_node') == 1 and names.count('map_server') == 1
    with pytest.raises(ValueError):
        configure(ns,pair_role='leader' if role=='follower' else 'follower', peer_ip='192.0.2.2')


@pytest.mark.parametrize('world', ['R2'], indirect=True)
@pytest.mark.parametrize('mode', ['arrive', 'hold', 'stale_sensor', 'shoulder'])
def test_rear_escape(world, mode):
    """위험 신호 하나로만 갓길 이동, 정지, 지도 복원과 잘못된 신호 차단을 확인한다."""
    w = world
    dispatch(w)
    n, c = w.n, w.c
    escape = c.escape
    gate = c.corridor = IncidentCorridor(n, MAP)
    gate.loader = Mock()
    gate.loader.call_async.side_effect = lambda req: Future()
    base = grid(gate.base)
    n._on_mask(base)
    gate._cost(base)
    n._robot_xy = xy(1.15, .685 if mode != 'shoulder' else 1.175)
    escape.deploy('case', (*n._robot_xy, 0.), mode != 'shoulder')
    risk = n.create_publisher(String, '/amr/evade_signal', 10)
    w.wait(lambda: risk.get_subscription_count() == 1)
    args = dict(robot_id='R2', ttc_sec=2., tte_sec=8., approach_speed_mps=1., confidence=.9)
    for bad in [dict(timestamp='2026-01-01T00:00:00Z'), dict(timestamp='2099-01-01T00:00:00Z'),
                dict(robot_id='R1'), dict(event_id='other'), dict(ttc_sec=4.)]:
        c._risk(message('evade_signal', **(args | bad)))
        assert not c._warning.emergency and not escape.active
    n._nav.send_goal_async.reset_mock()
    risk.publish(message('evade_signal', **args))
    w.wait(lambda: c._warning.emergency)
    if mode == 'shoulder':
        assert escape.finished and not escape.active
        n._nav.send_goal_async.assert_not_called()
        return
    assert gate.opened and escape.active and escape.motion is None
    assert math.dist(escape.xy, xy(1.15, 1.175)) < 1e-6
    opened = grid(gate.opened)
    gate.pending.set_result(Obj(result=0, map=opened))
    n._on_mask(opened)
    gate._cost(opened)
    w.wait(lambda: escape.motion and escape.motion.result)
    risk.publish(message('evade_signal', **args))
    c._command(message('return_dock', operator_id='op'))
    assert not c.returning and c._warning.timer
    if mode != 'arrive':
        if mode == 'hold':
            c._command(message('safe_hold'))
        else:
            n._data_age = lambda: 1.
            escape.poll()
        assert escape.stopping
        escape.motion.request.result().cancel_goal_async.assert_called_once()
        escape.motion.result.set_result(response(GoalStatus.STATUS_CANCELED))
    else:
        escape.refresh = Mock()
        escape.motion.result.set_result(response())
        escape.poll()
        escape.refresh.call_async.assert_called_once()
        assert escape.active and not gate.restoring
        n._robot_xy = escape.xy
        n._pose_stamp = n.get_clock().now().nanoseconds
        n._map_pose = lambda: escape.goal
    w.wait(lambda: gate.restoring)
    assert escape.active
    gate.pending.set_result(Obj(result=0, map=base))
    n._on_mask(base)
    gate._cost(base)
    w.wait(lambda: not escape.active)
    assert escape.finished and gate.original and not gate.opened
    assert c._held == bool(escape.error) == (mode != 'arrive')
    assert c._warning.emergency and c._warning.timer and not w.moves
    n._nav.send_goal_async.assert_called_once()
    if mode == 'arrive':
        c._command(message('return_dock', operator_id='op'))
        assert c.returning and not c._warning.timer
