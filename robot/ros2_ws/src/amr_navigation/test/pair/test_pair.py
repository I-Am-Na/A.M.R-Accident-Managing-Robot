"""
===============================================================================
[파일 역할] 현장 연결 없이 두 시험 역할의 전환과 통신 실패를 검증한다.
[소속 파트] robot / AMR 통합 시험
[핵심 로직] 격리 확인 → 실제 ROS 노드끼리 명령 전달 → 모의 액션 결과 대조
[입출력 계약] 모의 센서 및 액션 응답 → 배치·경보·대피·도킹 ACK
[의존성/참고] pytest, Jazzy, field3/isolate.sh, SDD §4
[실행 조건] 루프백 단독 네트워크에서만 ROS 시험을 허용한다.
[한계] 물리 주행·음압·위치 정확도는 별도 실측이 필요하다.
===============================================================================
"""
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import closing
import os
import socket
from time import monotonic
from types import SimpleNamespace as Obj
from unittest.mock import Mock

import pytest
from action_msgs.msg import GoalStatus
from std_msgs.msg import String
from irobot_create_msgs.msg import AudioNoteVector

from link import Link, plan, mission, verify_mission
from session import drain_stop, allowed, apply, protect, create_nodes, ReturnDockNode, rclpy


def test_link():
    """한 회차가 양방향으로 일치하고 위조·지연 프레임은 거절하는지 본다."""
    a, b = socket.socketpair()
    with closing(a), closing(b), ThreadPoolExecutor(2) as pool:
        pending = pool.submit(Link, a, 'R1', b'test', 'map')
        right = Link(b, 'R2', b'test', 'map')
        left = pending.result()
        assert left.event == right.event
        left.send({'cmd': 'INCIDENT'})
        right.read()
        assert right.pop() == {'cmd': 'INCIDENT'}
        right.last -= .51
        with pytest.raises(RuntimeError):
            right.check()
        left.key = b'wrong'
        left.send({'cmd': 'RETURN1'})
        right.read()
        with pytest.raises(RuntimeError):
            right.pop()


def test_version_mismatch():
    """계획·배포본 또는 실물과 점검 모드가 다르면 양쪽 모두 중단한다."""
    a, b = socket.socketpair()
    with closing(a), closing(b), ThreadPoolExecutor(2) as pool:
        tasks = [pool.submit(Link, sock, role, b'test', version)
                 for sock, role, version in ((a, 'R1', 'check-map'), (b, 'R2', 'map'))]
        for task in tasks:
            with pytest.raises(RuntimeError, match='불일치'):
                task.result()


def test_contract():
    """두 PC에 서로 다른 사건·역할·좌표가 들어가거나 오래된 복귀 승인이 오면 거부한다."""
    goals = plan()[1]
    data = mission('INCIDENT', 'R2', 'E', goals)
    verify_mission('INCIDENT', data, 'E', goals)
    for bad in (dict(event_id='old'), dict(role='FRONT_GUARD'), dict(target_pose=goals['R1'])):
        with pytest.raises(RuntimeError):
            verify_mission('INCIDENT', dict(data, **bad), 'E', goals)
    old = mission('RETURN2', 'R2', 'E', goals, '2000-01-01T00:00:00+00:00')
    with pytest.raises(RuntimeError):
        verify_mission('RETURN2', old, 'E', goals)


def test_gates():
    """동시 출발·잘못된 순서·근접·미승인 복귀를 차단한다."""
    a = dict(state='PATROL', active=True, stopped=False, xy=[1., 2.], docked=False)
    b = dict(a, active=False)
    assert not allowed('INCIDENT', a, b)
    assert not allowed('CONFIRM', a, b)
    with pytest.raises(RuntimeError):
        protect(a, b)
    b.update(active=True, xy=[3., 2.])
    protect(a, b)
    assert allowed('INCIDENT', a, b)
    a.update(state='HANDOVER', stopped=True, failed=False)
    b.update(a)
    assert not allowed('RETURN1', a, b)
    assert allowed('RETURN2', a, b)


def done(result):
    """즉시 완료된 비동기 응답을 만든다."""
    f = Future()
    f.set_result(result)
    return f


class Goal:
    """첫 목표는 취소까지 유지하고 이후 목표는 성공하는 액션 대역이다."""

    def __init__(self, moving=False):
        """기존 순찰에만 미완료 결과를 제공한다."""
        self.goal_id, self.accepted = 'test', True
        self.result = Future()
        if not moving:
            self.result.set_result(Obj(status=GoalStatus.STATUS_SUCCEEDED,
                                       result=Obj(error_code=0, is_docked=True)))

    def cancel_goal_async(self):
        """정확히 한 번 취소된 목표의 식별자를 반환한다."""
        self.result.set_result(Obj(status=GoalStatus.STATUS_CANCELED))
        return done(Obj(return_code=0, goals_canceling=[self]))

    def get_result_async(self):
        """같은 목표의 완료 결과를 돌려준다."""
        return self.result


@pytest.mark.parametrize('role,interrupt', [('R1', False), ('R2', False), ('R1', True)])
def test_chain(role, interrupt):
    """격리한 실제 토픽으로 배치·유도·부저·수동 복귀 흐름을 확인한다."""
    if os.getenv('POINT_ISOLATED') != '1' or socket.if_nameindex() != [(1, 'lo')]:
        pytest.skip('격리 실행기 필요')
    cfg, goals, _ = plan()
    executor, d = create_nodes(role, cfg, goals, 'PAIR-' + role)
    home = next(n for n in executor.get_nodes() if isinstance(n, ReturnDockNode))
    sounds, moves = [], []
    d.create_subscription(AudioNoteVector, 'cmd_audio', sounds.append, 10)
    d.create_subscription(String, '/amr/evac_move', moves.append, 10)
    d._zone = Mock()
    d._zone.has_left.return_value = False
    d._robot_xy = (-.155, 1.092)
    d.position = lambda: cfg['shelter'][:2] if d.move else d.dispatch.target[:2]
    d.health = lambda: dict(ready=True, active=True, undock=True)
    d.stopped = lambda: True
    d._nav = Mock()
    d._nav.send_goal_async.side_effect = [done(Goal(True)), done(Goal()), done(Goal())]
    d.undock = Mock()
    d.undock.send_goal_async.return_value = done(Obj(accepted=True, get_result_async=lambda:
        done(Obj(status=GoalStatus.STATUS_SUCCEEDED, result=Obj(is_docked=False)))))
    home._core.on_localized()
    home._nav = Mock()
    home._dock = Mock()
    home._nav.send_goal_async.return_value = done(Goal())
    home._dock.send_goal_async.return_value = done(Goal())

    def wait(condition):
        """ROS 콜백을 처리하며 지정한 상태가 기한 안에 오는지 확인한다."""
        end = monotonic() + 4
        while not condition():
            executor.spin_once(timeout_sec=.01)
            d.tick()
            assert monotonic() < end, (d.state, d.out)

    try:
        wait(lambda: d.command.get_subscription_count() >= (2 if d.front else 1))
        d.leave()
        d.tick()
        d.start()
        d.deploy()
        wait(lambda: any(x['status'] == 'ARRIVED' for x in d.out))
        assert d.state == 'WARN'
        if d.front:
            apply(d, 'PERSON', None)
            wait(lambda: d.guided and sounds and moves)
            if interrupt:
                receipt = drain_stop(executor, d, 'COMM_LOSS')
                wait(lambda: any('STOP' in m.data for m in moves))
                assert receipt['ok'] and not d.movement_allowed()
                print('유도 중 정지', receipt)
                return
            from drive import stamp
            d.evade(dict(type='evade_signal', event_id=d.event, robot_id='R2',
                         timestamp=stamp(), ttc_sec=2.4))
            wait(lambda: len(moves) >= 2 and any(x['mission'] == 'EVADE'
                                               and x['status'] == 'ACCEPTED' for x in d.out))
        else:
            wait(lambda: sounds)
            assert d.risk_signal()['event_id'] == d.event
            wait(lambda: len(sounds) >= 2)
            assert [len(m.notes) for m in sounds[:2]] == [2, 16]
        apply(d, 'CONFIRM', None)
        apply(d, 'HANDOVER', None)
        d.home()
        wait(lambda: d.state == 'DOCK')
        assert home._dock.send_goal_async.call_count == 1
        assert home._nav.send_goal_async.call_count == 1
        assert d.front or d.warning.timer is None
        receipt = drain_stop(executor, d, 'OPERATOR_MANUAL_STOP')
        print(role, receipt)
        assert receipt['ok'] and receipt['elapsed_s'] < .5
    finally:
        executor.shutdown()
        for node in executor.get_nodes():
            node.destroy_node()
        rclpy.try_shutdown()


def test_two_terminals():
    """두 TCP 실행 루프에서 승인·사고·위험·순차 복귀와 단절 시 종료를 검사한다."""
    import io
    import time
    from session import run, synchronize
    from drive import stamp

    class Station:
        """터미널 순서 시험에서 하드웨어 결과만 즉시 돌려준다."""

        def __init__(self, role):
            """출발 대기 상태로 시작한다."""
            self.role = role
            self.event = "PAIR-test"
            self.goals = {"R1": {}, "R2": {}}
            self.front = role == 'R1'
            self.state = 'PRECHECK'
            self.out = []
            self.stopped = lambda: True
            self.known = self.confirmed = False

        def movement_allowed(self):
            """터미널 시험에서는 구동 권한을 요청하지 않는다."""
            return False

        def health(self):
            """로봇 위치를 서로 떨어진 고정점으로 대체한다."""
            return dict(state=self.state, xy=[0., 2. if self.front else 0.], ready=True,
                        active=True, stopped=True, docked=self.state == 'DOCK',
                        guided=self.known, failed=False)

        def tick(self):
            """모의 이동은 대기할 필요가 없다."""

        def start(self, payload):
            """순찰 시작을 기록한다."""
            self.state = 'PATROL'

        def deploy(self, payload):
            """모의 배치를 마친다."""
            self.state = 'WARN'

        def risk_signal(self):
            """R2에서 PC1으로 전달할 시험 위험을 만든다."""
            self.state = 'EVAC'
            return dict(timestamp=stamp(), event_id='PAIR-test')

        def evade(self, msg):
            """중계 성공 시 R1 상태를 바꾼다."""
            self.state = 'EVAC'

        def home(self, payload):
            """승인받은 로봇만 도킹한다."""
            self.state = 'DOCK'

    server = socket.socket()
    server.bind(('127.0.0.1', 0))
    server.listen()
    a = socket.create_connection(server.getsockname())
    b, _ = server.accept()
    server.close()
    r1, r2 = Station('R1'), Station('R2')
    ex, guard = Mock(), Mock()
    ex.spin_once.side_effect = lambda timeout_sec: time.sleep(timeout_sec)
    guard.poll.return_value = None
    streams = [os.pipe(), os.pipe()]

    def worker(sock, d, fd):
        """각 PC의 실제 통신 루프가 정지 사유를 남기고 종료하는지 확인한다."""
        with closing(sock), os.fdopen(fd) as terminal:
            link = Link(sock, d.role, b'test', 'same')
            synchronize(link, guard)
            try:
                run(d, ex, link, guard, io.StringIO(), terminal)
            except (RuntimeError, OSError) as err:
                return str(err)

    def press(cmd, i=0):
        """실제 터미널처럼 한 줄씩 입력하고 다음 상태 전송을 기다린다."""
        for job in jobs:
            if job.done():
                pytest.fail(str(job.result()))
        os.write(streams[i][1], (cmd + '\n').encode())
        time.sleep(.22)

    with ThreadPoolExecutor(2) as pool:
        jobs = [pool.submit(worker, sock, d, pipe[0])
                for sock, d, pipe in zip((a, b), (r1, r2), streams)]
        try:
            press('ARM', 1)
            for cmd in ('ARM', 'PATROL1', 'PATROL2', 'INCIDENT', 'PERSON', 'RISK'):
                press(cmd)
            assert r1.state == r2.state == 'EVAC'
            for cmd in ('CONFIRM', 'HANDOVER', 'RETURN2', 'RETURN1'):
                press(cmd)
            assert r1.state == r2.state == 'DOCK'
            press('STOP', 1)
            assert '정지 요청' in jobs[1].result(timeout=2)
            assert jobs[0].result(timeout=2)
        finally:
            for _, fd in streams:
                os.close(fd)


def test_receiver():
    """기록기·혼합 타입·다른 로봇·미지원 타입은 구동기로 인정하지 않는다."""
    from guard import receiver

    def entry(name, kind):
        """ROS 그래프의 구독자 한 개를 대체한다."""
        return Obj(node_namespace='/probe', node_name=name, topic_type='geometry_msgs/msg/'+kind)
    motor = entry('base', 'Twist')
    assert not receiver([], '/probe/base')
    assert not receiver([motor], '/other/base')
    assert not receiver([motor, entry('old', 'TwistStamped')], '/probe/base')
    assert not receiver([entry('recorder', 'Twist')], '/probe/recorder')
    assert not receiver([entry('base', 'Pose')], '/probe/base')


@pytest.mark.parametrize('stamped', [False, True])
def test_guard_timeout(stamped):
    """격리된 ROS에서 수신기별 변환과 미승인 차단, 단절 후 정지 유지를 확인한다."""
    import select
    import subprocess
    import sys
    from geometry_msgs.msg import Twist, TwistStamped
    from nav_msgs.msg import Odometry
    from link import HERE
    if os.getenv('POINT_ISOLATED') != '1' or socket.if_nameindex() != [(1, 'lo')]:
        pytest.skip('격리 실행기 필요')
    rclpy.init()
    node = rclpy.create_node('collision_monitor', namespace='probe')
    motor = rclpy.create_node('base', namespace='probe')
    speeds = []
    motor.create_subscription(TwistStamped if stamped else Twist, 'cmd_vel',
                              lambda msg: speeds.append((msg.twist if stamped else msg).linear.x), 10)
    pub = node.create_publisher(Odometry, 'odom', 10)
    nav = node.create_publisher(TwistStamped, 'pair_nav_vel', 1)
    guard = subprocess.Popen([sys.executable, str(HERE/'guard.py'), 'probe', '/probe/base'],
                             stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)

    def step():
        """모의 라이다 이후의 속도와 현재 시각의 odom을 발행한다."""
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = .05
        nav.publish(msg)
        pub.publish(Odometry(header=msg.header))
        rclpy.spin_once(motor, timeout_sec=.015)

    try:
        deadline = monotonic() + 8
        while not select.select([guard.stdout], [], [], 0)[0]:
            step()
            assert monotonic() < deadline
        assert guard.stdout.readline() == b'READY\n'
        guard.stdin.write(b'+.')
        for _ in range(5):
            step()
        assert not speeds
        guard.stdin.write(b'M')
        start = monotonic()
        while not speeds and monotonic() - start < .25:
            step()
        assert speeds and speeds[-1] == .05
        while speeds[-3:] != [0., 0., 0.] and monotonic() - start < 1:
            step()
        assert speeds[-3:] == [0., 0., 0.]
        print('정지기', stamped, '단절 후 0속도 3회(초)', monotonic()-start)
        for _ in range(4):
            step()
        assert speeds[-4:] == [0.]*4
    finally:
        guard.terminate()
        status = guard.wait(timeout=5)
        node.destroy_node()
        motor.destroy_node()
        rclpy.try_shutdown()
        assert status == 0
