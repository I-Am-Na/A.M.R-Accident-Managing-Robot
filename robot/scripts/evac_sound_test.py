#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    R1 대피 유도 소리(evac_evade_node)를 실제 로봇 부저로 확인하는 시험 도구.
               관제(PC 3)·배치 주행·Vision 대신 가짜 메시지를 보내고 결과를 기록한다.
[소속 파트]    robot (시험 전용)
[핵심 로직]    1) /amr/ws_command를 듣는 다른 노드(복귀·주행)가 있으면 중단
               -> 2) evac_evade_node를 /<로봇> 이름공간으로 실행
               -> 3) 배치 완료 -> 인원 확인(현재 시각) -> 유도음
               -> 4) evade_command -> 사이렌 (대피 계속) -> 5) 가짜 안전지대 도착 -> 인원 확인
               -> 6) return_dock으로 소리 종료
[입출력 계약]  - Output: /amr/mission_ack(DISPATCH_EMERGENCY ARRIVED), /amr/ws_command(evade_command,
                         return_dock), /robot1/vision/evac_assessment(person_count JSON),
                         /amr/evac_move_result(주행 노드 대신 보내는 도착 보고)
               - Input : /<로봇>/cmd_audio(울린 소리), /amr/evac_move, /amr/mission_ack(EVADE)
               ※ /amr/* 는 evac_evade_node와 같은 PC 1 내부 토픽 (계약서 외, 팀 합의 필요)
[의존성/참고]  rclpy, irobot_create_msgs, amr_navigation.evac_evade_node, 계약서 3.1(person_count)
               실행: python3 robot/scripts/evac_sound_test.py robot3
                     [--scenario normal|missing|unsafe] [--check-sec 초]
               로봇 없이 확인: --local (이 PC 안에서만 통신, 부저는 울리지 않음)
===============================================================================
"""

import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

PACKAGE = Path(__file__).resolve().parents[1] / 'ros2_ws' / 'src' / 'amr_navigation'
EVENT_ID = 'EVT-SOUNDTEST-001'  # 실제 사건과 섞이지 않도록 시험 전용 번호를 쓴다.
# evac_evade_node가 쓰는 음 높이(Hz). 소리 종류를 구분해 기록하는 데만 쓴다.
GUIDE_HZ, SIREN_HZ = 440, 988


def isolate():
    """
    --local: 실제 로봇과 분리한다. test/conftest.py와 같은 방식이다.

    Discovery Server에 붙어 있으면 도메인 번호가 달라도 로봇과 연결되므로 설정을 지운다.
    """
    for name in ('ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT', 'ROS_STATIC_PEERS',
                 'FASTDDS_DEFAULT_PROFILES_FILE', 'FASTRTPS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(name, None)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'


def parse_args():
    parser = argparse.ArgumentParser(description='R1 대피 유도 소리 시험')
    parser.add_argument('robot', help='로봇 이름공간 (예: robot3)')
    parser.add_argument('--scenario', default='normal',
                        choices=('normal', 'missing', 'unsafe'),
                        help='normal: 유도음->사이렌(대피 계속)->도착->전원 확인 / missing: 도착 후 '
                             '한 명 적게 보임(확인 시간 뒤 person_missing) / unsafe: 유도 중 경로 위험'
                             '(소리 중단)')
    parser.add_argument('--guide-sec', type=float, default=6.0, help='유도음을 듣는 시간(초)')
    parser.add_argument('--siren-sec', type=float, default=6.0, help='사이렌을 듣는 시간(초)')
    parser.add_argument('--people', type=int, default=2, help='가짜 인원수 (1~5)')
    parser.add_argument('--check-sec', type=float, default=5.0,
                        help='노드의 도착 후 인원 확인 시간(arrival_check_sec). 시험을 짧게 하려고 5초')
    parser.add_argument('--local', action='store_true', help='로봇 없이 이 PC 안에서만 시험')
    return parser.parse_args()


ARGS = parse_args()
if ARGS.local:
    isolate()
elif os.environ.get('ROS_DISCOVERY_SERVER'):
    # Discovery Server 환경에서는 일반 노드가 다른 노드 목록을 못 본다. 1) 안전 검사를 위해 필요하다.
    os.environ['ROS_SUPER_CLIENT'] = 'True'

# 환경 변수를 정한 뒤에 ROS를 불러와야 위 설정이 적용된다.
from irobot_create_msgs.msg import AudioNoteVector  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from std_msgs.msg import String  # noqa: E402


def now_iso():
    """계약서 person_count의 timestamp 형식: 시간대 오프셋이 있는 ISO-8601 (밀리초)."""
    return datetime.now().astimezone().isoformat(timespec='milliseconds')


class SoundTest(Node):
    """가짜 관제·Vision 역할을 하고, evac_evade_node가 낸 결과를 기록한다."""

    def __init__(self, robot):
        super().__init__('evac_sound_test')
        self.robot = robot
        self.command = self.create_publisher(String, '/amr/ws_command', 10)
        self.ack = self.create_publisher(String, '/amr/mission_ack', 10)
        self.vision = self.create_publisher(String, '/robot1/vision/evac_assessment', 10)
        # 주행 노드가 아직 없어 도착 보고를 대신 보낸다.
        self.result = self.create_publisher(String, '/amr/evac_move_result', 10)
        self.log = []  # (경과 초, 내용)
        self.start = time.time()
        self.create_subscription(AudioNoteVector, f'/{robot}/cmd_audio', self.on_audio, 10)
        self.create_subscription(String, '/amr/evac_move', self.on_move, 10)
        self.create_subscription(String, '/amr/mission_ack', self.on_ack, 10)

    # --- 기록 ---

    def note(self, text):
        line = (time.time() - self.start, text)
        self.log.append(line)
        print(f'[{line[0]:5.1f}s] {text}', flush=True)

    def on_audio(self, msg):
        first = msg.notes[0].frequency if msg.notes else 0
        kind = {GUIDE_HZ: '유도음', SIREN_HZ: '사이렌'}.get(first, f'{first}Hz')
        self.note(f'소리  {kind} ({len(msg.notes)}음)')

    def on_move(self, msg):
        self.note(f'이동  {json.loads(msg.data).get("action")}')

    def on_ack(self, msg):
        data = json.loads(msg.data)
        if data.get('mission') == 'EVADE':  # 내가 보낸 DISPATCH_EMERGENCY는 빼고 노드의 보고만 기록
            self.note(f'보고  EVADE {data.get("status")} ({data.get("detail")})')

    # --- 보내기 ---

    def send(self, publisher, data):
        publisher.publish(String(data=json.dumps(data)))

    def deployed(self):
        """patrol_and_deploy_node가 보낼 R1 배치 완료 보고를 흉내 낸다. 이것으로 WARN에 들어간다."""
        self.note('보냄  배치 완료 (DISPATCH_EMERGENCY ARRIVED)')
        self.send(self.ack, {'type': 'mission_ack', 'event_id': EVENT_ID, 'robot_id': 'R1',
                             'mission': 'DISPATCH_EMERGENCY', 'status': 'ARRIVED',
                             'timestamp': now_iso(), 'detail': 'sound_test'})

    def assessment(self, people, safe):
        """Vision 결과. 노드가 0.5초 넘은 결과를 거절하므로 매번 현재 시각을 넣는다."""
        self.send(self.vision, {'type': 'person_count', 'event_id': EVENT_ID, 'robot_id': 'R1',
                                'timestamp': now_iso(), 'person_count': people,
                                'is_unknown': False, 'evac_path_safe': safe,
                                'evac_guidance_issued': safe, 'confidence': 0.9})

    def arrived(self):
        """주행 노드가 보낼 안전지대 도착 보고(사람 쪽으로 돌아선 뒤)를 흉내 낸다."""
        self.note('보냄  안전지대 도착 (evac_move_result ARRIVED)')
        self.send(self.result, {'type': 'evac_move_result', 'event_id': EVENT_ID, 'robot_id': 'R1',
                                'status': 'ARRIVED', 'detail': 'sound_test',
                                'timestamp': now_iso()})

    def command_json(self, data):
        self.note(f'보냄  {data["type"]}')
        self.send(self.command, data)

    def spin_for(self, seconds, people=None, safe=True):
        """지정한 초 동안 돌며, people이 있으면 0.2초마다 Vision 결과를 보낸다 (Vision 주기 흉내)."""
        end, next_at = time.time() + seconds, 0.0
        while time.time() < end and rclpy.ok():
            if people is not None and time.time() >= next_at:
                self.assessment(people, safe)
                next_at = time.time() + 0.2
            rclpy.spin_once(self, timeout_sec=0.05)

    def other_listeners(self):
        """
        Evac_evade_node 외에 /amr/ws_command를 듣는 노드 목록.

        복귀 노드가 시험 끝의 return_dock을 받으면 실제 로봇이 움직일 수 있어 미리 찾는다.
        """
        return sorted({f'{i.node_namespace}/{i.node_name}'.replace('//', '/')
                       for i in self.get_subscriptions_info_by_topic('/amr/ws_command')
                       if i.node_name != 'evac_evade_node'})

    def node_ready(self):
        return any(i.node_name == 'evac_evade_node'
                   for i in self.get_subscriptions_info_by_topic('/amr/ws_command'))


def run(test, scenario):
    """시나리오를 순서대로 보낸다. 각 단계에서 기대하는 결과를 먼저 출력해 비교하기 쉽게 한다."""
    people = ARGS.people
    test.deployed()
    test.spin_for(1.0)
    print(f'--- 1) 인원 {people}명, 경로 안전 -> 기대: 유도음(느림) 반복, 이동 START', flush=True)
    test.spin_for(ARGS.guide_sec, people=people, safe=True)

    if scenario == 'unsafe':
        print('--- 2) 경로 위험 -> 기대: 소리 멈춤, 이동 STOP', flush=True)
        test.spin_for(ARGS.guide_sec, people=people, safe=False)
    else:
        print('--- 2) 위험 신호 -> 기대: 즉시 사이렌(빠름), EVADE ACCEPTED(siren_on_evacuating)',
              flush=True)
        test.command_json({'type': 'evade_command', 'event_id': EVENT_ID, 'timestamp': now_iso(),
                           'ttc_sec': 2.4, 'action': 'VERIFY_PERSON_AND_EVADE'})
        # 이동 중 전방 카메라는 뒤따르는 사람을 못 봐 '경로 위험'처럼 나올 수 있다. 그래도 멈추면 안 된다.
        print('--- 3) 대피 이동 중 Vision 미확인 -> 기대: STOP 없음, 사이렌 유지', flush=True)
        test.spin_for(ARGS.siren_sec, people=people, safe=False)
        test.arrived()
        test.spin_for(0.3)
        if scenario == 'normal':
            print(f'--- 4) 도착 후 {people}명 확인 -> 기대: EVADE ARRIVED(all_present), 사이렌 유지',
                  flush=True)
            test.spin_for(2.0, people=people, safe=True)
        else:
            print(f'--- 4) 도착 후 {people - 1}명만 보임 -> 기대: {ARGS.check_sec:.0f}초 뒤 '
                  'EVADE ARRIVED(person_missing), 사이렌 유지', flush=True)
            test.spin_for(ARGS.check_sec + 1.0, people=people - 1, safe=True)

    print('--- 5) 종료 승인 -> 기대: 소리 멈춤', flush=True)
    test.command_json({'type': 'return_dock', 'event_id': EVENT_ID, 'operator_id': 'sound_test',
                       'timestamp': now_iso()})
    test.spin_for(3.0)


def main():
    rclpy.init()
    test = SoundTest(ARGS.robot)
    node = None
    try:
        # 노드 목록이 퍼질 때까지 잠시 기다린 뒤 검사한다.
        test.spin_for(3.0)
        others = test.other_listeners()
        if others:
            # 시험 끝의 return_dock을 복귀 노드가 받으면 실제 로봇이 주행한다. 그래서 시작하지 않는다.
            print(f'중단: /amr/ws_command를 듣는 다른 노드가 있습니다: {others}\n'
                  '복귀·주행 노드를 끈 뒤 다시 실행하세요.', file=sys.stderr)
            return 1
        if test.node_ready():
            print('중단: evac_evade_node가 이미 실행 중입니다. 끄고 다시 실행하세요.', file=sys.stderr)
            return 1

        # 빌드하지 않은 저장소에서도 실행되도록 패키지 폴더를 PYTHONPATH에 넣는다.
        env = dict(os.environ, PYTHONPATH=f'{PACKAGE}:{os.environ.get("PYTHONPATH", "")}')
        node = subprocess.Popen(
            [sys.executable, '-m', 'amr_navigation.evac_evade_node',
             '--ros-args', '-r', f'__ns:=/{ARGS.robot}',
             '-p', f'arrival_check_sec:={ARGS.check_sec}'], env=env)
        deadline = time.time() + 15
        while not test.node_ready():
            if node.poll() is not None or time.time() > deadline:
                print('중단: evac_evade_node를 시작하지 못했습니다.', file=sys.stderr)
                return 1
            test.spin_for(0.5)
        test.spin_for(1.0)
        test.start = time.time()
        where = '이 PC 안에서만 (부저 없음)' if ARGS.local else f'/{ARGS.robot}/cmd_audio'
        print(f'=== 시나리오 {ARGS.scenario} 시작, 소리 출력: {where}', flush=True)
        run(test, ARGS.scenario)

        sounds = [t for _, t in test.log if t.startswith('소리')]
        print('=== 요약: 유도음 {}회, 사이렌 {}회, 이동 {}, 보고 {}'.format(
            sum('유도음' in s for s in sounds), sum('사이렌' in s for s in sounds),
            [t.split()[-1] for _, t in test.log if t.startswith('이동')],
            [t[4:] for _, t in test.log if t.startswith('보고')]), flush=True)
        return 0
    except KeyboardInterrupt:
        return 130
    finally:
        if node and node.poll() is None:
            # evac_evade_node는 Ctrl+C(SIGINT)만 정상 종료로 처리한다. SIGTERM이면 오류를 남긴다.
            node.send_signal(signal.SIGINT)
            try:
                node.wait(timeout=5)
            except subprocess.TimeoutExpired:
                node.kill()
        test.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
