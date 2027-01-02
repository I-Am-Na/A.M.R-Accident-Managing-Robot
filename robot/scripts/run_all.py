#!/usr/bin/env python3
"""
===============================================================================
[파일 역할]    갓길 주행에 필요한 프로그램을 순서대로 한꺼번에 켜고, 한꺼번에 끈다.
[소속 파트]    robot
[핵심 로직]    1) 환경/중복 실행 검사 -> 2) (sim) Gazebo, (real) PC 탐색 서버
               -> 3) 정지 도구 -> 4) (real) 도킹 중이면 자동으로 도크에서 나옴(정지하면 r까지 대기) -> 센서 확인
               -> 5) 위치 추정 + RViz(실기는 시작 위치 자동 지정) -> 6) 갓길 주행(준비 안 되면 재시작) + 카메라
               -> 7) 종료 시 정지 먼저
[입출력 계약]  - Input : sim | real, 키보드 Enter(정지), p(순찰 후 도킹), r(정지 해제),
                         Ctrl+C(전체 종료)
                         robot/maps/AMR_Map.yaml(실기 위치 추정용 SLAM 지도)
               - Output: 자식 프로그램 실행. 출력 기록은 ~/.ros/amr_run/<시각>/
                         이 파일은 토픽을 발행하지 않는다(정지는 stop_robot.py가 담당)
[의존성/참고]  stop_robot.py, undock.py, view_red_line.py, set_initial_pose.py,
               amr_navigation, amr_gazebo
               실행: python3 robot/scripts/run_all.py sim   (또는 real)
                     가상 로봇을 바꾸려면 sim --robot robot11
                     두 대를 간격 2m로 함께 순찰시키려면 sim --pair
                     모서리를 멈추지 않고 곡선으로 돌게 하려면 --curve(한 대만)
                     여러 바퀴를 돌고 도킹하게 하려면 --laps 3(한 대만)
                     robot/models/road_seg가 있으면 갓길 인식 모델도 쓴다(끄려면 --no-seg)
===============================================================================
"""

import argparse
import os
from pathlib import Path
import select
import shlex
import signal
import subprocess
import sys
import time

ROBOT_DIR = Path(__file__).resolve().parents[1]
SCRIPTS = ROBOT_DIR / 'scripts'
GAZEBO = ROBOT_DIR / 'ros2_ws/src/amr_gazebo'
SETUP = ROBOT_DIR / 'ros2_ws/install/setup.bash'
SEMANTIC_MAP = ROBOT_DIR / 'maps/semantic_map.json'
SLAM_MAP = ROBOT_DIR / 'maps/AMR_Map.yaml'
# 빨간 선을 색으로 못 찾을 때 쓰는 모델. Git에 없으므로 없는 PC에서는 쓰지 않는다.
SEG_MODEL = ROBOT_DIR / 'models/road_seg'
FASTDDS_REAL = ROBOT_DIR / 'ros2_ws/src/amr_navigation/config/fastdds_real.xml'
FASTDDS_PAIR = ROBOT_DIR / 'ros2_ws/src/amr_navigation/config/fastdds_sim_pair.xml'
# PC 안의 탐색 서버 주소. 로봇의 탐색 서버만 쓰면 PC 프로그램끼리도 무선을 거쳐 서로를 찾아,
# 6개만 켜도 25초 안에 못 찾았다(실기 측정). Nav2는 15개쯤이라 준비가 끝나지 않는다.
LOCAL_DISCOVERY = ('127.0.0.1', '11899')
# 창을 닫아도 주행 안전에 영향이 없는 프로그램. 나머지가 죽으면 전체를 끈다.
OPTIONAL = ('RViz', '카메라')
# 보통 5초 안에 준비된다. 실제 로봇의 무선 지연을 고려해 여유를 둔 값이다.
START_TIMEOUT = 40.0
START_ATTEMPTS = 5
# 정지 도구가 정지 확인을 거둬들일 때 내는 문구(stop_robot.py와 같아야 한다).
STOP_LOST = ('다시 움직입니다', '정지를 확인할 수 없습니다')
# 기록에 이 문구들이 모두 나와야 준비된 것으로 본다. (한 줄에 함께 있어야 하는 단어 묶음)
LOCALIZATION_READY = [('lifecycle_manager_localization', 'Managed nodes are active')]
NAV_READY = [('lifecycle_manager_navigation', 'Managed nodes are active'),
             ('patrol_and_deploy_node', '갓길 구간을 받았습니다')]
# Nav2 서버의 응답이 유실됐다는 기록. 이 뒤로는 기다려도 활성화되지 않는다.
RESPONSE_LOST = [('failed to send response', 'change_state')]


def say(text, end='\n'):
    """화면에 출력한다. 터미널 창이 닫혀 출력이 실패해도 종료 절차가 끊기지 않게 무시한다."""
    try:
        print(text, end=end, flush=True)
    except OSError:
        pass


class Runner:
    """자식 프로그램을 관리한다. 필수 프로그램이 죽으면 SystemExit으로 전체를 끝낸다."""

    def __init__(self, mode, log_dir, sim_robot='robot3', pair=False, seg=True,
                 curve=False, laps=0):
        """
        mode: 'sim' 또는 'real'. log_dir: 출력 기록 폴더. sim_robot: 움직일 가상 로봇.

        pair: 가상 로봇 두 대를 함께 순찰시킨다. 이때 RViz와 카메라 창은 뒤 로봇(R2)의 것이다.
        curve: 모서리에서 멈춰 도는 대신 곡선으로 돈다.
        laps: 도킹하기 전에 도는 바퀴 수. 0이면 지도 파일의 값.
        seg: 모델 폴더가 있으면 갓길 인식 모델을 보조로 쓴다.
        """
        self.sim = mode == 'sim'
        self.pair = pair
        self.curve = curve
        self.laps = laps
        self.seg_model = SEG_MODEL if seg and SEG_MODEL.is_dir() else ''
        self.robot = 'robot11' if pair or not self.sim else sim_robot
        # 정지, 순찰 요청, 준비 확인은 이 목록 전체에 한다.
        self.robots = ['robot11', 'robot3'] if pair else [self.robot]
        self.log_dir = log_dir
        self.programs = {}
        self.nav_ready = False
        self.patrol_call = None
        self.undock_call = None
        self.closing = False
        self.log_offset = 0
        self.stop_ready = False
        self.stop_requested = False
        self.stop_confirmed = False
        self._stdin_open = True

    def spawn(self, command, super_client=False, **kwargs):
        """
        ROS 환경을 적용한 bash에서 명령을 실행하고 Popen을 반환한다.

        새 세션으로 띄우는 이유: Ctrl+C가 자식에게 바로 가면 정지 도구가 Nav2보다
        먼저 꺼질 수 있다. 종료 순서는 shutdown()이 정한다.
        super_client: 전체 노드 목록이 필요한 명령(ros2 node list)만 True.
        """
        setup = [f'source {shlex.quote(str(SETUP))}']
        if self.sim:
            # 가상 로봇 명령이 실제 네트워크로 나가지 않게 격리됐는지 매번 확인한다.
            setup = [f'source {shlex.quote(str(GAZEBO / "sim_env.sh"))}', *setup,
                     '[ "$ROS_DOMAIN_ID" = 81 ]', '[ -z "$ROS_DISCOVERY_SERVER" ]']
            if self.pair:
                # 두 대면 프로그램이 많아 기본 설정으로는 정지·순찰 요청이 닿지 않을 수 있다.
                profile = shlex.quote(str(FASTDDS_PAIR))
                setup.append(f'export FASTRTPS_DEFAULT_PROFILES_FILE={profile}')
        else:
            # 첫 자리(0번)에 PC 서버를 더한다. 로봇 쪽은 원래 설정된 서버로 계속 찾는다.
            servers = os.environ.get('ROS_DISCOVERY_SERVER', '').split(';')
            if len(servers) > 1 and not servers[0]:
                servers[0] = ':'.join(LOCAL_DISCOVERY)
                setup.append(f'export ROS_DISCOVERY_SERVER={shlex.quote(";".join(servers))}')
            # True면 프로그램마다 전체 목록을 무선으로 받아 로봇 데이터가 막힌다.
            setup.append(f'export ROS_SUPER_CLIENT={super_client}')
            # 기본 수신 버퍼로는 로봇의 영상이 넘쳐 초당 2장만 남는다.
            setup.append(f'export FASTRTPS_DEFAULT_PROFILES_FILE={shlex.quote(str(FASTDDS_REAL))}')
        script = ' && '.join([*setup, 'exec ' + shlex.join(map(str, command))])
        return subprocess.Popen(['bash', '-c', script], start_new_session=True, **kwargs)

    def start(self, name, *command):
        """프로그램을 켠다. 출력은 화면에 섞이지 않게 파일에 남긴다."""
        say(f'[시작] {name}')
        with self.log_path(name).open('wb') as log:
            self.programs[name] = self.spawn(
                command, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT)

    def start_until_ready(self, name, ready, *command):
        """
        프로그램을 켜고 준비될 때까지 기다린다. 준비되지 않으면 껐다가 다시 켠다.

        Nav2는 켜지는 순간 서비스 응답이 유실되면 끝없이 멈춰 있는 경우가 있다
        (예: 금지구역 서버가 활성화되지 않음). 다시 켜는 것 외에는 복구되지 않는다.
        """
        for attempt in range(1, START_ATTEMPTS + 1):
            self.start(name, *command)
            deadline = time.monotonic() + START_TIMEOUT
            while time.monotonic() < deadline:
                self.pump()
                if self.log_has(name, ready):
                    return
                if self.log_has(name, RESPONSE_LOST):
                    break
            say(f'[알림] {name}이(가) 준비되지 않았습니다. ({attempt}/{START_ATTEMPTS})')
            self.terminate(name)
        raise SystemExit(f'[오류] {name}을(를) 켜지 못했습니다. 기록: {self.log_path(name)}')

    def start_stop_tool(self):
        """정지 도구를 켜고 로봇과 연결될 때까지 기다린다(연결 실패 시 스스로 종료함)."""
        self.stop_ready = self.stop_requested = self.stop_confirmed = False
        self.programs['정지 도구'] = self.spawn(
            ['python3', '-u', SCRIPTS / 'stop_robot.py', *self.robots],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        while not self.stop_ready:
            self.pump()

    def log_path(self, name):
        """프로그램 이름에 해당하는 기록 파일 경로."""
        return self.log_dir / f'{name.replace(" ", "_")}.log'

    def request_stop(self):
        """정지 도구에 Enter를 전달한다. 도구가 아직 없으면 아무것도 하지 않는다."""
        tool = self.programs.get('정지 도구')
        if tool and tool.poll() is None and not self.stop_requested:
            self.stop_requested = True
            try:
                os.write(tool.stdin.fileno(), b'\n')
            except BrokenPipeError:
                # 방금 꺼진 경우다. 여기서 죽지 않아야 나머지 종료 절차가 이어진다.
                say('[주의] 정지 도구가 꺼져 정지 명령을 보내지 못했습니다. 로봇을 직접 멈추세요.')
            # 정지 직전에 누른 순찰·언도킹 요청이 뒤늦게 도착해 출발시키는 일을 막는다. 이미
            # 시작된 언도킹은 정지 도구가 취소한다.
            self.kill_calls()

    def kill_calls(self):
        """로봇을 움직이게 하는 요청(순찰, 언도킹)을 보내는 중이면 끊는다."""
        for call in (self.patrol_call, self.undock_call):
            if call:
                kill_group(call, signal.SIGKILL)

    def request_patrol(self):
        """순찰을 요청한다. 결과는 주행 노드의 기록으로 화면에 나온다."""
        # 정지를 푸는 동안에는 새 정지 도구가 아직 연결 전이라, 출발하면 멈출 수 없다.
        if not (self.nav_ready and self.stop_ready):
            say('아직 준비 중입니다. 준비 완료가 나온 뒤에 누르세요.')
        elif self.stop_requested:
            say('정지 중입니다. r + Enter로 정지를 푼 뒤에 누르세요.')
        elif self.patrol_call is None or self.patrol_call.poll() is not None:
            # 두 대면 뒤 로봇부터 부른다. 앞 로봇이 나아갈 때까지 스스로 기다리므로 안전하다.
            # 뒤 로봇이 거부하면 앞 로봇 혼자 출발하지 않게 성공했을 때만 이어서 부른다.
            start = ' && '.join(
                'timeout 10 ros2 service call '
                f'/{robot}/patrol_and_deploy_node/start_patrol '
                'std_srvs/srv/Trigger 2>/dev/null | grep -q success=True' for robot in self.robots)
            if not self.sim:
                # 한 바퀴를 돌면 도킹하므로, 다시 순찰하려면 도크에서 먼저 나와야 한다.
                undock = shlex.join(['python3', '-u', str(SCRIPTS / 'undock.py'), self.robot])
                start = f'{undock} && {start}'
            self.patrol_call = self.spawn(['bash', '-c', start], stdin=subprocess.DEVNULL)

    def show_nav_log(self):
        """주행 노드가 새로 남긴 기록(도착, 거부, 순찰 상태)만 골라 화면에 보여준다."""
        with self.log_path('갓길 주행').open('rb') as log:
            log.seek(self.log_offset)
            data = log.read()
        # 아직 다 쓰이지 않은 마지막 줄은 다음 번에 읽는다.
        data = data[:data.rfind(b'\n') + 1]
        self.log_offset += len(data)
        for line in data.decode(errors='replace').splitlines():
            if 'patrol_and_deploy_node]: ' in line:
                name = next((robot for robot in self.robots if f'[{robot}.' in line), '')
                label = f'[{name}] ' if self.pair else '[주행] '
                say(label + line.split('patrol_and_deploy_node]: ', 1)[1])
            elif 'line_tracker_node' in line and 'process has died' in line:
                say('[알림] 카메라 위치 보정이 꺼졌습니다. 직선에서 선과의 거리를 맞추지 않습니다.')
            elif 'line_tracker_node]: ' in line and '[WARN]' in line:
                # 보정 기록은 1초마다 나올 수 있어, 보정을 못 하는 이유만 보여준다.
                say('[카메라 보정] ' + line.split('line_tracker_node]: ', 1)[1])

    def pump(self, timeout=0.1):
        """키 입력과 정지 도구 출력을 처리하고, 필수 프로그램이 살아 있는지 확인한다."""
        tool = self.programs.get('정지 도구')
        sources = [sys.stdin] if self._stdin_open else []
        if tool:
            sources.append(tool.stdout)
        ready = select.select(sources, [], [], timeout)[0]
        # 키 입력을 가장 먼저 처리해 정지가 늦어지지 않게 한다.
        if sys.stdin in ready:
            try:
                data = os.read(sys.stdin.fileno(), 1024)
            except OSError:  # 터미널 창이 닫힌 경우
                data = b''
            if not data:
                self._stdin_open = False
            elif self.closing:
                pass  # 종료 중에 r이나 p로 정지가 풀리거나 다시 출발하면 안 된다.
            elif data.strip() == b'r' and self.stop_requested:
                self.terminate('정지 도구')
                self.start_stop_tool()
                say('정지를 풀었습니다.' + (
                    ' 새 목표를 찍거나 p를 누르면 다시 움직입니다.' if self.nav_ready else ''))
                return
            elif data.strip() == b'p':
                self.request_patrol()
            else:
                self.request_stop()
        if tool and tool.stdout in ready:
            text = os.read(tool.stdout.fileno(), 4096).decode(errors='replace')
            say(text, end='')
            self.stop_ready |= '준비됨' in text
            # 한 번에 여러 줄이 올 수 있어 마지막에 나온 쪽을 최신 상태로 본다.
            stopped, lost = text.rfind('멈춤 확인'), max(map(text.rfind, STOP_LOST))
            if stopped != lost:
                self.stop_confirmed = stopped > lost
        if self.nav_ready:
            self.show_nav_log()
        for name, program in list(self.programs.items()):
            if program.poll() is None:
                continue
            del self.programs[name]
            if name not in OPTIONAL:
                hint = '' if name == '정지 도구' else f' 기록: {self.log_path(name)}'
                raise SystemExit(f'[오류] {name}이(가) 꺼져서 전체를 종료합니다.{hint}')
            say(f'[알림] {name} 창이 닫혔습니다. 나머지는 계속 실행합니다.')

    def wait_topic(self, topic, msg_type, timeout, durability='volatile'):
        """토픽이 한 번 올 때까지 기다린다. 받으면 True, 시간이 지나면 False."""
        probe = self.spawn(
            ['ros2', 'topic', 'echo', '--once', '--no-daemon', '--qos-reliability', 'best_effort',
             '--qos-durability', durability, f'/{self.robot}/{topic}', msg_type],
            stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.monotonic() + timeout
        try:
            while probe.poll() is None and time.monotonic() < deadline:
                self.pump()
            return probe.poll() == 0
        finally:
            kill_group(probe, signal.SIGKILL)

    def undock(self):
        """
        도킹 중이면 도크에서 나온다(실기 전용). 이미 나와 있으면 움직이지 않는다.

        도중에 정지하면 시작을 끝내지 않고 기다린다. 다른 때의 정지와 똑같이 r + Enter로 풀면
        3초 예고부터 다시 한다. 정지가 아닌 이유로 실패하면 SystemExit으로 끝낸다.
        """
        while True:
            self.undock_call = self.spawn(
                ['python3', '-u', SCRIPTS / 'undock.py', self.robot], stdin=subprocess.DEVNULL)
            try:
                while self.undock_call.poll() is None and not self.stop_requested:
                    self.pump()
            finally:
                kill_group(self.undock_call, signal.SIGKILL)
            code, self.undock_call = self.undock_call.wait(), None
            if not self.stop_requested:
                break
            say('도크에서 나오는 것을 멈췄습니다. r + Enter = 이어서 시작 | Ctrl+C = 전체 종료')
            while self.stop_requested:
                self.pump()
        if code != 0:
            raise SystemExit('도크에서 나오지 못해 끝냅니다. 로봇 상태를 확인하고 다시 실행하세요.')

    def set_initial_pose(self):
        """라이다로 현재 위치를 찾아 지정한다. 확신할 수 없으면 사람이 RViz로 지정하게 한다."""
        say('라이다로 현재 위치를 찾는 중')
        finder = self.spawn(['python3', SCRIPTS / 'set_initial_pose.py', self.robot, SLAM_MAP],
                            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True)
        try:
            while finder.poll() is None:
                self.pump()
        finally:
            kill_group(finder, signal.SIGKILL)
        lines = finder.stdout.read().strip().splitlines()
        say(lines[-1] if lines else '자동 위치 찾기 실패')
        if finder.returncode == 0:
            say('RViz에서 로봇이 실제 자리에 있는지 확인하세요. 다르면 2D Pose Estimate로 고치면 됩니다.')
            return
        say("RViz의 '2D Pose Estimate'로 로봇의 현재 위치와 방향을 지정하세요.")
        while not self.wait_topic('amcl_pose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                                  30, 'transient_local'):
            # 라이다가 꺼지면 위치를 지정해도 AMCL이 응답하지 않아, 이유 없이 멈춘 것처럼 보인다.
            if not self.wait_topic('scan', 'sensor_msgs/msg/LaserScan', 10):
                raise SystemExit('라이다가 도중에 끊겼습니다. 로봇에서 turtlebot4 서비스를 재시작하세요.')
            say('아직 위치가 지정되지 않았습니다. 계속 기다립니다.')

    def check_duplicates(self):
        """이미 켜진 Nav2가 있으면 거부한다. 둘이면 한쪽의 목표가 취소되지 않을 수 있다."""
        probe = self.spawn(['ros2', 'node', 'list', '--no-daemon', '--spin-time', '3'],
                           super_client=True, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                           stderr=subprocess.DEVNULL, text=True)
        try:
            nodes = probe.communicate(timeout=20)[0].split()
        except subprocess.TimeoutExpired:
            raise SystemExit('ROS 노드 목록을 읽지 못했습니다. 네트워크를 확인하세요.')
        finally:
            kill_group(probe, signal.SIGKILL)
        if probe.returncode != 0:
            raise SystemExit('ROS 환경을 적용하지 못했습니다. 빌드와 ROS 설치를 확인하세요.')
        found = [n for n in nodes for robot in self.robots
                 if n in (f'/{robot}/amcl', f'/{robot}/controller_server')]
        if found:
            raise SystemExit(f'이미 실행 중입니다: {", ".join(found)}. 먼저 끄고 다시 실행하세요.')

    def run(self, headless, camera):
        """정해진 순서로 모두 켠 뒤 종료 요청이 올 때까지 감시한다."""
        if not self.sim:
            host, port = LOCAL_DISCOVERY
            self.start('탐색 서버', 'fast-discovery-server', '-i', '0', '-l', host, '-p', port)
        self.check_duplicates()
        if self.sim:
            self.start('Gazebo', 'bash', GAZEBO / 'start.sh', 'headless' if headless else 'manual')
        else:
            # 도크에서 나오는 것도 움직이는 것이므로, 멈출 수 있게 정지 도구를 먼저 켠다.
            self.start_stop_tool()
            self.undock()
        say('라이다 기다리는 중')
        # 도킹 중에는 라이다가 꺼져 있으므로, 연결과 도킹 여부를 한 번에 걸러낸다.
        if not self.wait_topic('scan', 'sensor_msgs/msg/LaserScan', 60 if self.sim else 20):
            raise SystemExit('라이다 값이 오지 않습니다. 로봇 전원, 네트워크, 도킹 여부를 확인하세요.')
        # 주행 프로그램보다 먼저 켜서, 멈출 수 없는 상태로 움직이는 일을 막는다.
        if self.sim:
            self.start_stop_tool()

        clock = f'use_sim_time:={str(self.sim).lower()}'
        rviz = ('RViz', 'ros2', 'launch', 'turtlebot4_viz', 'view_navigation.launch.py',
                f'namespace:={self.robot}', clock)
        if self.sim:
            self.start(*rviz)
            nav = (('sim_pair.launch.py',) if self.pair else
                   ('sim_shoulder.launch.py', f'robot:={self.robot}'))
        else:
            self.start_until_ready(
                '위치 추정', LOCALIZATION_READY, 'ros2', 'launch', 'turtlebot4_navigation',
                'localization.launch.py', f'namespace:={self.robot}', f'map:={SLAM_MAP}')
            self.start(*rviz)
            self.set_initial_pose()
            nav = ('shoulder_keepout.launch.py', f'namespace:={self.robot}')
        ready = [(f'[{robot}.{name}', text) for robot in self.robots for name, text in NAV_READY]
        # 빈 값('seg_model:=')을 넘기면 launch가 오류로 켜지지 않는다.
        seg = (f'seg_model:={self.seg_model}',) if self.seg_model else ()
        self.start_until_ready('갓길 주행', ready, 'ros2', 'launch', 'amr_navigation', *nav,
                               f'semantic_map:={SEMANTIC_MAP}', *seg,
                               f'curve_corners:={str(self.curve).lower()}',
                               *([f'patrol_laps:={self.laps}'] if self.laps else []))
        if camera:
            topic = ['--topic', 'rgbd_camera/image'] if self.sim else []
            self.start('카메라', 'python3', SCRIPTS / 'view_red_line.py', self.robot, *topic)
        self.nav_ready = True
        say('\n준비 완료. ' + ('두 대가 간격 2m로 순찰합니다. 앞 = robot3(R1), 뒤 = robot11(R2)\n'
                           if self.pair else
                           "RViz의 'Publish Point'로 갓길 안을 클릭하면 이동합니다.\n") +
            '  p + Enter = 갓길 한 바퀴 순찰 후 도킹(도킹 중이면 자동으로 나와서 출발)\n'
            '  Enter = 정지 | 정지 후 r + Enter = 정지 해제 | Ctrl+C = 전체 종료\n')
        while True:
            self.pump()

    def log_has(self, name, ready):
        """기록에 ready의 단어 묶음이 모두 나왔으면 True."""
        lines = self.log_path(name).read_text(errors='replace').splitlines()
        return all(any(all(word in line for word in words) for line in lines) for words in ready)

    def terminate(self, name):
        """프로그램 하나를 끈다. 정상 종료(SIGINT)가 안 되면 점점 강하게 끈다."""
        program = self.programs.pop(name, None)
        if program is None:
            return
        for sig, wait in ((signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 3)):
            kill_group(program, sig)
            try:
                program.wait(wait)
                break
            except subprocess.TimeoutExpired:
                continue
        # 먼저 끝난 부모가 남긴 자식 노드까지 정리한다.
        kill_group(program, signal.SIGKILL)

    def shutdown(self):
        """정지 -> 주행 프로그램 종료 -> 정지 도구 종료 순서로 끝낸다."""
        # 정지를 보내기 전에 켜야, 아래에서 기다리는 동안 눌린 r이나 p가 무시된다.
        self.closing = True
        say('\n정지 후 종료하는 중')
        try:
            self.kill_calls()
            if self.stop_ready:
                self.request_stop()
                deadline = time.monotonic() + 2
                while True:
                    # 이미 정지 중이었어도 한 번은 읽어, 그사이 다시 움직였는지 확인한다.
                    try:
                        self.pump()
                    except SystemExit as error:
                        say(error)
                    if self.stop_confirmed or time.monotonic() >= deadline:
                        break
                if not self.stop_confirmed:
                    say('[주의] 정지를 확인하지 못했습니다. 로봇을 직접 확인하세요.')
        finally:
            # 정지 과정에서 어떤 오류가 나도 주행 프로그램이 혼자 남아 돌면 안 된다.
            # 정지 도구는 Nav2가 완전히 꺼질 때까지 속도 0을 보내야 하므로 뒤로 미룬다.
            last = [n for n in ('정지 도구', 'Gazebo', '탐색 서버') if n in self.programs]
            for name in [n for n in reversed(self.programs) if n not in last] + last:
                self.terminate(name)
            say('모두 종료했습니다.')


def kill_group(program, sig):
    """프로그램이 만든 세션 전체에 신호를 보낸다. 이미 없으면 무시한다."""
    try:
        os.killpg(program.pid, sig)
    except ProcessLookupError:
        pass


def main():
    """인자와 환경을 검사하고 실행한다. 어떤 이유로 끝나도 shutdown()을 거친다."""
    parser = argparse.ArgumentParser(description='갓길 주행 한꺼번에 실행')
    parser.add_argument('mode', choices=['sim', 'real'], help='sim = Gazebo, real = 실제 AMR 2')
    parser.add_argument('--robot', choices=['robot3', 'robot11'], default='robot3',
                        help='sim에서 움직일 가상 로봇(기본 robot3). real은 항상 robot11')
    parser.add_argument('--pair', action='store_true',
                        help='sim에서 두 대를 간격 2m로 함께 순찰시킨다')
    parser.add_argument('--headless', action='store_true', help='sim에서 Gazebo 3D 창을 끈다')
    parser.add_argument('--no-camera', action='store_true', help='카메라 창을 띄우지 않는다')
    parser.add_argument('--no-seg', action='store_true', help='갓길 인식 모델을 쓰지 않는다')
    parser.add_argument('--curve', action='store_true',
                        help='모서리에서 멈춰 도는 대신 곡선으로 돈다(시험 중)')
    parser.add_argument('--laps', type=int, default=0,
                        help='도킹하기 전에 도는 바퀴 수(기본은 semantic_map.json의 값)')
    args = parser.parse_args()
    if args.laps < 0 or (args.laps and args.pair):
        sys.exit('--laps는 1 이상이어야 하고, --pair와 함께 쓸 수 없습니다.')
    if args.pair and args.mode == 'real':
        # 두 PC의 ROS 도메인이 달라(계약서 1.1) 서로의 위치를 직접 받을 수 없다.
        sys.exit('--pair는 아직 sim에서만 됩니다. 실기는 PC 3가 상대 위치를 전달해 줘야 합니다.')
    if args.pair and args.curve:
        # 간격을 맞추느라 모서리 도중에 서면 곡선을 다시 시작하다 벽에 막혀, 멈춰 도는 것보다
        # 느렸다(Gazebo 한 바퀴 127초 -> 144초, 실패 3번).
        sys.exit('--curve는 아직 한 대 순찰에서만 됩니다. --pair와 함께 쓸 수 없습니다.')
    if not SETUP.exists():
        sys.exit('빌드가 필요합니다: cd robot/ros2_ws && colcon build')
    # R2의 도메인은 4로 고정(계약서). 시뮬레이션 터미널에서 real을 켜는 실수를 막는다.
    if args.mode == 'real' and os.environ.get('ROS_DOMAIN_ID') != '4':
        sys.exit('real은 ROS_DOMAIN_ID=4인 평소 터미널에서 실행하세요.')

    log_dir = Path.home() / '.ros/amr_run' / time.strftime('%Y%m%d_%H%M%S')
    log_dir.mkdir(parents=True)
    say(f'출력 기록: {log_dir}')

    def interrupt(*_):
        raise KeyboardInterrupt

    # 터미널 창을 닫아도(SIGHUP) 로봇을 세우고 끝낸다.
    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGHUP, interrupt)
    runner = Runner(args.mode, log_dir, args.robot, args.pair, not args.no_seg, args.curve,
                    args.laps)
    try:
        runner.run(args.headless, not args.no_camera)
    except KeyboardInterrupt:
        pass
    finally:
        # 종료 중 Ctrl+C를 또 눌러도 정리가 중간에 끊기지 않게 한다.
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            signal.signal(sig, signal.SIG_IGN)
        runner.shutdown()


if __name__ == '__main__':
    main()
