"""
===============================================================================
[파일 역할]    return_dock_node를 Gazebo와 실제 Nav2에 연결한 복귀·도킹 통합 테스트
[소속 파트]    robot (시험 전용)
[핵심 로직]    시뮬레이터·Nav2·노드 실행 -> 사고 지점으로 이동 -> 관제 명령 발행
               -> 시뮬레이터 실제 위치(ground_truth)로 정지·복귀 여부 판정
[입출력 계약]  - Input : /amr/mission_ack, /robot3/ground_truth
               - Output: /amr/ws_command, /initialpose, /dock(시험용 서버)
[의존성/참고]  test/gazebo/run.sh로 실행 (그냥 pytest를 돌리면 건너뜀) / S-06·S-07
               ※ 도킹은 위치만 확인하는 시험용 서버. 충전 접점 결합은 검증하지 않음
===============================================================================
"""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from irobot_create_msgs.action import Dock
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
import yaml

SIM = os.environ.get('AMR_GAZEBO_DIR')
pytestmark = pytest.mark.skipif(not SIM, reason='test/gazebo/run.sh로 실행')

HERE = Path(__file__).resolve().parent
EVT = 'EVT-1'
# 시뮬레이터 좌표 [x, y, yaw]. 실제 로봇 좌표가 아니다. 충전독 본체 중심은 (3.866, 0.205).
START = (3.635, 0.205, 0.0)
DOCK_FRONT = (3.20, 0.205, 0.0)
SITE = (0.0, 1.0, 0.0)
BARRIER_X = 2.4  # 트랙 폭 전체를 막는 벽. 사고 지점과 충전독 사이에 놓는다


def to_map(pose):
    """시뮬레이터 좌표를 SLAM 지도 좌표로 바꾼다 (시뮬레이터가 제공한 정합값 사용)."""
    fit = yaml.safe_load((Path(SIM) / 'validation/fit.yaml').read_text())
    (cx, cy), turn = fit['track_center_in_map_m'], fit['yaw_rad']
    x, y, yaw = pose
    return (cx + math.cos(turn) * x - math.sin(turn) * y,
            cy + math.sin(turn) * x + math.cos(turn) * y, yaw + turn)


def set_pose(target, pose):
    """[x, y, yaw]를 ROS Pose에 채운다."""
    target.position.x, target.position.y = pose[:2]
    target.orientation.z, target.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)


def gap(a, b):
    return math.dist(a[:2], b[:2])


def wait(condition, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def stop_process(process):
    """이 테스트가 띄운 프로세스 그룹만 종료한다."""
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
        if process.poll() is None:
            os.killpg(process.pid, sig)
            try:
                process.wait(15.0)
            except subprocess.TimeoutExpired:
                continue
    assert process.poll() is not None


class World(Node):
    """관제 브릿지와 도킹 서버를 대신하고 로봇의 실제 위치를 기록하는 노드."""

    def __init__(self):
        super().__init__('gazebo_test_world')
        self.pose, self.track, self.acks, self.docks = None, [], [], []
        self.command = self.create_publisher(String, '/amr/ws_command', 10)
        self.initial = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(String, '/amr/mission_ack', self._on_ack, 10)
        self.create_subscription(
            Odometry, '/robot3/ground_truth', self._on_truth, qos_profile_sensor_data)
        self.localized = False
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._on_amcl, 10)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.dock_server = ActionServer(self, Dock, '/dock', self._dock)

    def _on_amcl(self, _):
        self.localized = True

    def _on_ack(self, msg):
        data = json.loads(msg.data)
        self.acks.append((data['mission'], data['status'], data['detail']))

    def _on_truth(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, 2 * math.atan2(q.z, q.w))
        self.track.append((time.monotonic(), self.pose))

    def _dock(self, handle):
        """로봇이 실제로 충전독 앞에 충전독을 향해 서 있을 때만 도킹 성공으로 답한다."""
        turn = abs(math.remainder(self.pose[2] - DOCK_FRONT[2], math.tau))
        docked = gap(self.pose, DOCK_FRONT) <= 0.25 and turn <= 0.35
        self.docks.append((docked, gap(self.pose, DOCK_FRONT), turn))
        handle.succeed()
        return Dock.Result(is_docked=docked)

    def send(self, **data):
        self.command.publish(String(data=json.dumps(data)))

    def moved_during(self, seconds):
        """주어진 시간 동안 시작 위치에서 가장 멀어진 거리(m)."""
        origin, begin = self.pose, time.monotonic()
        time.sleep(seconds)
        samples = [p for t, p in list(self.track) if t >= begin]
        assert samples, '시뮬레이터 위치가 수신되지 않습니다.'
        return max(gap(origin, p) for p in samples)

    def seconds_until_moving(self, since, distance=0.03):
        """since 이후 distance만큼 움직일 때까지 걸린 시간. 움직이지 않으면 None."""
        samples = [(t, p) for t, p in list(self.track) if t >= since]
        return next((t - since for t, p in samples if gap(samples[0][1], p) > distance), None)

    def drive_to(self, pose):
        """시험 준비용 이동. 시험 대상 노드를 거치지 않고 Nav2에 직접 요청한다."""
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        set_pose(goal.pose.pose, to_map(pose))
        sent = self.nav.send_goal_async(goal)
        assert wait(sent.done, 10.0) and sent.result().accepted
        result = sent.result().get_result_async()
        assert wait(result.done, 120.0), '사고 지점 이동 시간 초과'
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert gap(self.pose, pose) < 0.30, f'이동 오차가 큼: {self.pose}'


@pytest.fixture(scope='module')
def world():
    """시뮬레이터와 Nav2를 한 번만 띄우고 위치 추정을 시작한다."""
    assert os.environ.get('ROS_DOMAIN_ID') == '81', 'run.sh로 실행해야 합니다.'
    mode = 'manual' if os.environ.get('AMR_GAZEBO_GUI') else 'headless'
    processes = [subprocess.Popen(['bash', f'{SIM}/start.sh', mode], start_new_session=True)]
    rclpy.init()
    fake = World()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(fake)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    try:
        assert wait(lambda: fake.pose, 60.0), '시뮬레이터가 시작되지 않았습니다.'
        processes.append(subprocess.Popen(
            ['ros2', 'launch', str(HERE / 'nav2_sim.launch.py'),
             f'map:={SIM}/maps/AMR_Map.yaml'], start_new_session=True))
        assert gap(fake.pose, START) < 0.05

        def localized():
            # AMCL이 켜지기 전에 보낸 초기 위치는 버려지므로 받을 때까지 다시 보낸다.
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            set_pose(msg.pose.pose, to_map(START))
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.02
            msg.pose.covariance[35] = 0.01
            fake.initial.publish(msg)
            time.sleep(1.0)
            return fake.localized
        assert wait(localized, 60.0), 'AMCL이 시작되지 않았습니다.'
        assert wait(fake.nav.server_is_ready, 60.0)
        time.sleep(5.0)  # Nav2 활성화와 첫 costmap 갱신을 기다린다
        yield fake
    finally:
        for process in reversed(processes):
            stop_process(process)
        executor.shutdown()
        thread.join(timeout=5.0)
        rclpy.try_shutdown()


@pytest.fixture
def at_site(world):
    """로봇을 사고 지점에 세우고, 배치 명령까지 받은 새 노드를 준비한다."""
    world.drive_to(SITE)
    world.acks.clear()
    world.docks.clear()
    pose = ', '.join(f'{v:.4f}' for v in to_map(DOCK_FRONT))
    node = subprocess.Popen(
        [sys.executable, '-m', 'amr_navigation.return_dock_node', '--ros-args',
         '-p', 'robot_id:=R1', '-p', f'dock_approach_pose:=[{pose}]',
         '-p', 'use_sim_time:=true'], start_new_session=True)
    try:
        assert wait(world.command.get_subscription_count, 15.0)
        # 노드가 /amcl_pose를 받기 전에 승인하면 위치를 몰라 거절하므로 충분히 기다린다.
        time.sleep(8.0)
        world.send(type='dispatch_emergency', event_id=EVT, target_robot='R1')
        yield world
    finally:
        stop_process(node)
        wait(lambda: not world.command.get_subscription_count(), 10.0)


def approve(world):
    world.send(type='return_dock', event_id=EVT, operator_id='op_01')
    return time.monotonic()


def assert_docked(world):
    """보고와 실제 위치가 모두 도킹 완료인지 확인한다."""
    assert wait(lambda: world.acks and world.acks[-1][1] in ('ARRIVED', 'FAILED'), 130.0)
    print('\n결과', world.acks, '도킹 시도(성공, 위치오차 m, 방향오차 rad)', world.docks)
    assert world.acks[-1] == ('RETURN_DOCK', 'ARRIVED', 'docked')
    assert world.docks[-1][0] and gap(world.pose, DOCK_FRONT) <= 0.25


def test_waits_for_approval_then_returns_and_docks(at_site):
    assert at_site.moved_during(5.0) < 0.02  # 승인 전에는 움직이지 않는다
    sent = approve(at_site)
    assert wait(lambda: at_site.seconds_until_moving(sent) is not None, 5.0)
    print(f'\n승인 -> 출발(3cm 이동) {at_site.seconds_until_moving(sent):.2f}초')
    assert_docked(at_site)
    print(f'승인 -> 도킹 보고 {time.monotonic() - sent:.1f}초')
    assert at_site.acks[0] == ('RETURN_DOCK', 'ACCEPTED', 'returning')
    assert at_site.moved_during(5.0) < 0.02  # 순찰을 자동으로 다시 시작하지 않는다


def test_wrong_event_does_not_move_robot(at_site):
    at_site.send(type='return_dock', event_id='EVT-OTHER', operator_id='op_01')
    assert at_site.moved_during(5.0) < 0.02
    assert at_site.acks == [('RETURN_DOCK', 'FAILED', 'event_mismatch')]


def test_safe_hold_stops_robot_until_new_approval(at_site):
    approve(at_site)
    assert wait(lambda: gap(at_site.pose, SITE) > 1.0, 40.0), '복귀 주행을 시작하지 않음'
    at_site.send(type='safe_hold', reason='OPERATOR_MANUAL_STOP')
    held = time.monotonic()
    time.sleep(1.0)
    # 계약 기준: SAFE_HOLD 정지 1.0초 이내. 그 뒤로는 움직이면 안 된다.
    assert at_site.moved_during(3.0) < 0.02
    samples = [(t, p) for t, p in list(at_site.track) if t >= held]
    stopped = next(t - held for t, p in samples if gap(p, samples[-1][1]) < 0.01)
    print(f'\n긴급 정지 -> 정지 {stopped:.2f}초, 밀린 거리 '
          f'{gap(samples[0][1], samples[-1][1]):.3f} m')
    assert at_site.acks[-1] == ('RETURN_DOCK', 'FAILED', 'safe_hold')
    at_site.send(type='recover_safe_hold')
    assert at_site.moved_during(3.0) < 0.02  # 복구만으로는 출발하지 않는다
    at_site.acks.clear()  # 앞의 safe_hold 실패 보고를 새 승인의 결과로 읽지 않게 한다
    approve(at_site)
    assert_docked(at_site)


def gz_call(service, request, kind):
    """이 시험의 Gazebo 월드에 물체를 추가하거나 지운다."""
    out = subprocess.run(
        ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', kind,
         '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request],
        capture_output=True, text=True, check=True).stdout
    assert 'true' in out, out


WORLD = 'amr_track'
BOX = ('<geometry><box><size>0.10 3.0 0.5</size></box></geometry>')
BARRIER = (f'<sdf version="1.9"><model name="barrier"><static>true</static><link name="l">'
           f'<collision name="c">{BOX}</collision><visual name="v">{BOX}</visual>'
           f'</link></model></sdf>')


def test_blocked_return_fails_without_hitting_barrier(at_site):
    gz_call('create', f"sdf: '{BARRIER}' pose: {{position: {{x: {BARRIER_X} z: 0.25}}}}",
            'gz.msgs.EntityFactory')
    try:
        sent = approve(at_site)
        # 늦어도 승인 2분 뒤에는 관제가 문제를 알아야 한다 (통신 여유 3초).
        assert wait(lambda: at_site.acks and at_site.acks[-1][1] == 'FAILED', 123.0)
        print(f'\n경로 막힘 -> 실패 보고 {time.monotonic() - sent:.1f}초, {at_site.acks[-1][2]}')
        # Nav2가 먼저 두 번 포기하면 return_blocked, 우회로를 찾다 2분이 지나면 return_timeout
        assert at_site.acks[-1][2] in ('return_blocked', 'return_timeout')
        assert at_site.docks == []
        time.sleep(1.0)
        assert at_site.moved_during(3.0) < 0.02
        # 벽 앞면에서 로봇 반지름(약 0.17m)보다 가까워지면 접촉한 것이다.
        closest = max(p[0] for t, p in list(at_site.track) if t >= sent)
        print(f'벽과 가장 가까울 때 로봇 중심까지 {BARRIER_X - 0.05 - closest:.2f} m')
        assert closest < BARRIER_X - 0.05 - 0.18
    finally:
        gz_call('remove', 'name: "barrier" type: MODEL', 'gz.msgs.Entity')
